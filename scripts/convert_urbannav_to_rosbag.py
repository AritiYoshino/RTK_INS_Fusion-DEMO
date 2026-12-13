#!/usr/bin/env python3
"""Convert UrbanNav Tokyo GNSS/IMU/reference files into ROS 2 bags.

The raw RINEX observations and navigation records are preserved in std_msgs/String
JSON messages so the bag retains code, carrier-phase, Doppler, signal-strength,
LLI/SSI, and broadcast-ephemeris values without a project-specific message type.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import heapq
import json
import math
from pathlib import Path
from typing import Iterator

import rosbag2_py
import rclpy
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import String

GPS_EPOCH = dt.datetime(1980, 1, 6)
GPS_WEEK_SECONDS = 604800.0
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def gps_seconds(week: int, tow: float) -> float:
    return week * GPS_WEEK_SECONDS + tow


def stamp(message, seconds: float) -> int:
    nanoseconds = round(seconds * 1_000_000_000)
    message.header.stamp.sec = nanoseconds // 1_000_000_000
    message.header.stamp.nanosec = nanoseconds % 1_000_000_000
    return nanoseconds


def stamp_ns(seconds: float) -> int:
    return round(seconds * 1_000_000_000)


def csv_rows(path: Path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream, skipinitialspace=True)
        for row in reader:
            yield {key.strip(): value.strip() for key, value in row.items() if key}


def read_gps_time(row: dict[str, str]) -> float:
    return gps_seconds(int(row["GPS Week"]), float(row["GPS TOW (s)"]))


def rinex_header(path: Path):
    obs_types: dict[str, list[str]] = {}
    with path.open(encoding="ascii", errors="replace") as stream:
        for line in stream:
            label = line[60:80].strip() if len(line) >= 60 else ""
            if label == "SYS / # / OBS TYPES":
                system = line[0]
                count = int(line[3:6])
                values = line[7:60].split()
                while len(values) < count:
                    continuation = next(stream)
                    values.extend(continuation[7:60].split())
                obs_types[system] = values[:count]
            if label == "END OF HEADER":
                return obs_types
    raise ValueError(f"RINEX header has no END OF HEADER: {path}")


def rinex_epochs(path: Path, obs_types: dict[str, list[str]]):
    with path.open(encoding="ascii", errors="replace") as stream:
        for line in stream:
            if not line.startswith(">"):
                continue
            fields = line[1:].split()
            year, month, day, hour, minute = map(int, fields[:5])
            second = float(fields[5])
            flag, satellite_count = int(fields[6]), int(fields[7])
            epoch = dt.datetime(year, month, day, hour, minute) + dt.timedelta(seconds=second)
            epoch_gps = (epoch - GPS_EPOCH).total_seconds()
            satellites = []
            for _ in range(satellite_count):
                first = stream.readline()
                if not first:
                    raise ValueError(f"Unexpected EOF in epoch of {path}")
                if len(first) < 3 or first[0] not in "GRECJSI":
                    continue
                sv = first[:3].strip()
                types = obs_types.get(sv[0], [])
                raw = first[3:].rstrip("\r\n")
                # RINEX 3 satellite records wrap after four 16-character fields.
                while len(raw) < len(types) * 16:
                    continuation = stream.readline()
                    if not continuation:
                        break
                    raw += continuation[3:].rstrip("\r\n")
                measurements = {}
                for index, obs_type in enumerate(types):
                    field = raw[index * 16:(index + 1) * 16].ljust(16)
                    value_text = field[:14].strip()
                    measurements[obs_type] = {
                        "value": float(value_text.replace("D", "E")) if value_text else None,
                        "lli": field[14].strip() or None,
                        "ssi": field[15].strip() or None,
                    }
                satellites.append({"sv": sv, "observations": measurements})
            yield epoch_gps, {"gps_time": epoch_gps, "flag": flag, "satellites": satellites}


def rinex_first_time(path: Path) -> float:
    with path.open(encoding="ascii", errors="replace") as stream:
        for line in stream:
            if line.startswith(">"):
                fields = line[1:].split()
                year, month, day, hour, minute = map(int, fields[:5])
                epoch = dt.datetime(year, month, day, hour, minute) + dt.timedelta(seconds=float(fields[5]))
                return (epoch - GPS_EPOCH).total_seconds()
    raise ValueError(f"No observation epochs found in {path}")


def rinex_nav_records(path: Path):
    with path.open(encoding="ascii", errors="replace") as stream:
        for line in stream:
            if "END OF HEADER" in line[60:80]:
                break
        while True:
            first = stream.readline()
            if not first:
                break
            if not first.strip():
                continue
            record = [first.rstrip("\r\n")]
            continuation_count = 3 if first[0] in "RS" else 7
            for _ in range(continuation_count):
                line = stream.readline()
                if not line:
                    break
                record.append(line.rstrip("\r\n"))
            yield {"satellite": first[:3].strip(), "rinex_record": record}


def ecef(latitude_deg: float, longitude_deg: float, height: float):
    lat, lon = math.radians(latitude_deg), math.radians(longitude_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    radius = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return (
        (radius + height) * cos_lat * math.cos(lon),
        (radius + height) * cos_lat * math.sin(lon),
        (radius * (1.0 - WGS84_E2) + height) * sin_lat,
    )


def ecef_to_enu(lat0_deg, lon0_deg, origin_ecef, lat_deg, lon_deg, height):
    x, y, z = ecef(lat_deg, lon_deg, height)
    dx, dy, dz = (x - origin_ecef[0], y - origin_ecef[1], z - origin_ecef[2])
    lat0, lon0 = math.radians(lat0_deg), math.radians(lon0_deg)
    slat, clat, slon, clon = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    east = -slon * dx + clon * dy
    north = -slat * clon * dx - slat * slon * dy + clat * dz
    up = clat * clon * dx + clat * slon * dy + slat * dz
    return east, north, up


def quaternion_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def first_csv_time(path: Path) -> float:
    return read_gps_time(next(csv_rows(path)))


def imu_messages(path: Path, t0: float):
    for row in csv_rows(path):
        time = read_gps_time(row)
        message = Imu()
        stamp(message, time - t0)
        # UrbanNav CSV axes are FRD; sensor_msgs/Imu follows ROS FLU.
        # Convert here so consumers can treat this topic as standard ROS IMU data.
        message.header.frame_id = "imu_link"
        message.linear_acceleration.x = float(row["Acceleration X (m/s^2)"])
        message.linear_acceleration.y = -float(row["Acceleration Y (m/s^2)"])
        message.linear_acceleration.z = -float(row["Acceleration Z (m/s^2)"])
        message.angular_velocity.x = float(row["Angular rate X (rad/s)"])
        message.angular_velocity.y = -float(row["Angular rate Y (rad/s)"])
        message.angular_velocity.z = -float(row["Angular rate Z (rad/s)"])
        message.orientation_covariance[0] = -1.0
        yield time - t0, "/imu/data_raw", message


def truth_messages(path: Path, t0: float, origin):
    lat0, lon0, origin_xyz = origin
    for row in csv_rows(path):
        time = read_gps_time(row)
        message = Odometry()
        stamp(message, time - t0)
        message.header.frame_id = "map"
        message.child_frame_id = "base_link_truth"
        lat, lon, height = (float(row[name]) for name in (
            "Latitude (deg)", "Longitude (deg)", "Ellipsoid Height (m)"))
        east, north, up = ecef_to_enu(lat0, lon0, origin_xyz, lat, lon, height)
        message.pose.pose.position.x = east
        message.pose.pose.position.y = north
        message.pose.pose.position.z = up
        roll = math.radians(float(row["Roll (deg)"]))
        pitch = -math.radians(float(row["Pitch (deg)"]))
        heading = math.radians(float(row["Heading (deg)"]))
        q = quaternion_from_rpy(roll, pitch, math.pi / 2.0 - heading)
        (message.pose.pose.orientation.x, message.pose.pose.orientation.y,
         message.pose.pose.orientation.z, message.pose.pose.orientation.w) = q
        yield time - t0, "/ins/truth", message


def raw_observation_messages(path: Path, t0: float):
    obs_types = rinex_header(path)
    label = "ublox" if "ublox" in path.name else "trimble"
    for time, epoch in rinex_epochs(path, obs_types):
        epoch["bag_time"] = time - t0  # Same time base as the IMU header, even after a seek.
        message = String()
        message.data = json.dumps(epoch, separators=(",", ":"), allow_nan=False)
        yield time - t0, f"/gnss/raw_observations/{label}", message


def write_bag(run_dir: Path, output_dir: Path):
    imu_path = run_dir / "imu.csv"
    truth_path = run_dir / "reference.csv"
    obs_paths = [run_dir / "rover_ublox.obs", run_dir / "rover_trimble.obs"]
    base_obs_path = run_dir / "base_trimble.obs"
    nav_path = run_dir / "base.nav"
    required = [imu_path, truth_path, base_obs_path, nav_path, *obs_paths]
    missing = [path for path in required if not path.is_file()]
    if missing:
        raise FileNotFoundError("Missing UrbanNav inputs: " + ", ".join(map(str, missing)))

    week = int(next(csv_rows(imu_path))["GPS Week"])
    first_times = [
        first_csv_time(imu_path), first_csv_time(truth_path),
        rinex_first_time(obs_paths[0]), rinex_first_time(obs_paths[1]),
        rinex_first_time(base_obs_path),
    ]
    t0 = min(first_times)
    first_truth = next(csv_rows(truth_path))
    origin_lat = float(first_truth["Latitude (deg)"])
    origin_lon = float(first_truth["Longitude (deg)"])
    origin = (origin_lat, origin_lon, ecef(
        origin_lat, origin_lon, float(first_truth["Ellipsoid Height (m)" ])))

    output_dir.parent.mkdir(parents=True, exist_ok=True)
    if output_dir.exists():
        raise FileExistsError(f"Output already exists: {output_dir}")
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(output_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topic_types = (
        ("/imu/data_raw", "sensor_msgs/msg/Imu"),
        ("/ins/truth", "nav_msgs/msg/Odometry"),
        ("/gnss/raw_observations/ublox", "std_msgs/msg/String"),
        ("/gnss/raw_observations/trimble", "std_msgs/msg/String"),
        ("/gnss/base_observations/trimble", "std_msgs/msg/String"),
        ("/gnss/broadcast_ephemeris", "std_msgs/msg/String"),
    )
    for index, (topic, type_name) in enumerate(topic_types, 1):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=index, name=topic, type=type_name, serialization_format="cdr"))

    # Load broadcast records at bag start so a receiver can build its satellite
    # state cache before consuming the rover observation stream.
    for record in rinex_nav_records(nav_path):
        message = String()
        message.data = json.dumps({"gps_week": week, **record}, separators=(",", ":"))
        writer.write("/gnss/broadcast_ephemeris", serialize_message(message), stamp_ns(0.0))

    streams = [imu_messages(imu_path, t0), truth_messages(truth_path, t0, origin)]
    streams.extend(raw_observation_messages(path, t0) for path in obs_paths)
    streams.append(raw_observation_messages(base_obs_path, t0))
    # Separate the base station topic from the rover receiver topic.
    base_stream = streams.pop()
    def base_messages():
        for time, _, message in base_stream:
            yield time, "/gnss/base_observations/trimble", message
    streams.append(base_messages())

    count = 0
    for relative_time, topic, message in heapq.merge(*streams, key=lambda item: item[0]):
        if relative_time < -1e-6:
            raise ValueError(f"Message precedes bag origin by {-relative_time:.6f} s")
        writer.write(topic, serialize_message(message), stamp_ns(max(0.0, relative_time)))
        count += 1
        if count % 100_000 == 0:
            print(f"{run_dir.name}: wrote {count:,} messages", flush=True)
    print(f"{run_dir.name}: wrote {count:,} sensor messages to {output_dir}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_dir", type=Path, help="Extracted Tokyo_Data directory")
    parser.add_argument("--output", type=Path, default=Path("data/UrbanNav Dataset"))
    parser.add_argument("--runs", nargs="+", default=["Odaiba", "Shinjuku"])
    args = parser.parse_args()

    rclpy.init()
    try:
        for run in args.runs:
            write_bag(args.input_dir / run, args.output / f"{run.lower()}_flu")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
