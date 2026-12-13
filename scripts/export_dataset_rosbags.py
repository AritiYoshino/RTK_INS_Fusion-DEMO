#!/usr/bin/env python3
"""Export the four GINS dataset variants to ROS 2 SQLite bags.

Each bag contains /imu/data_raw, /gnss/fix, and /ins/truth. Header and bag
record timestamps are relative to the earliest sample in that bag, preserving
all source time offsets without pretending GPS seconds-of-week are Unix time.
"""

from __future__ import annotations

import argparse
import heapq
import math
from pathlib import Path
from typing import Iterator

import rosbag2_py
import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

ROOT = Path(__file__).resolve().parents[1]
GNSS_PATH = ROOT / "data/GNSS RTK/GNSS_RTK.pos"
DATASETS = {
    "adis16460": ("data/ADIS16460/ADIS16460/ADIS16460.txt", "data/ADIS16460/ADIS16460/truth.nav"),
    "adis16465": ("data/ADIS16465/ADIS16465/ADIS16465.txt", "data/ADIS16465/ADIS16465/truth.nav"),
    "icm20602": ("data/ICM20602/ICM20602/ICM20602.txt", "data/ICM20602/ICM20602/truth.nav"),
    "i300": ("data/i300/i300/i300.txt", "data/i300/i300/truth.nav"),
}
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def rows(path: Path, columns: int) -> Iterator[list[float]]:
    with path.open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            values = [float(value) for value in line.split()]
            if len(values) != columns:
                raise ValueError(f"{path}:{line_number}: expected {columns} columns, got {len(values)}")
            yield values


def first_time(path: Path, columns: int, time_column: int = 0) -> float:
    return next(rows(path, columns))[time_column]


def stamp(message, seconds: float) -> int:
    nanoseconds = round(seconds * 1_000_000_000)
    message.header.stamp.sec = nanoseconds // 1_000_000_000
    message.header.stamp.nanosec = nanoseconds % 1_000_000_000
    return nanoseconds


def ecef(latitude_deg: float, longitude_deg: float, height: float):
    lat, lon = math.radians(latitude_deg), math.radians(longitude_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    radius = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return (
        (radius + height) * cos_lat * math.cos(lon),
        (radius + height) * cos_lat * math.sin(lon),
        (radius * (1.0 - WGS84_E2) + height) * sin_lat,
    )


def ned_position(lat: float, lon: float, height: float, origin):
    lat0, lon0 = math.radians(origin[0]), math.radians(origin[1])
    x, y, z = ecef(lat, lon, height)
    dx, dy, dz = x - origin[2][0], y - origin[2][1], z - origin[2][2]
    slat, clat, slon, clon = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    north = -slat * clon * dx - slat * slon * dy + clat * dz
    east = -slon * dx + clon * dy
    down = -clat * clon * dx - clat * slon * dy - slat * dz
    return north, east, down


def matmul(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(3)) for c in range(3)] for r in range(3)]


def mat_to_quaternion(m) -> Quaternion:
    # Stable rotation-matrix to ROS (x, y, z, w) conversion.
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        x, y, z, w = ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s,
                      (m[1][0] - m[0][1]) / s, 0.25 * s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        x, y, z, w = (0.25 * s, (m[0][1] + m[1][0]) / s,
                      (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        x, y, z, w = ((m[0][1] + m[1][0]) / s, 0.25 * s,
                      (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        x, y, z, w = ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s,
                      0.25 * s, (m[1][0] - m[0][1]) / s)
    q = Quaternion()
    q.x, q.y, q.z, q.w = x, y, z, w
    return q


def rotation_ned_frd(roll_deg, pitch_deg, yaw_deg):
    roll, pitch, yaw = map(math.radians, (roll_deg, pitch_deg, yaw_deg))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def truth_orientation(roll_deg, pitch_deg, yaw_deg):
    rz_ry_rx = rotation_ned_frd(roll_deg, pitch_deg, yaw_deg)
    ned_to_enu = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    frd_to_flu = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]
    return mat_to_quaternion(matmul(matmul(ned_to_enu, rz_ry_rx), frd_to_flu))


def make_imu_messages(path: Path, t0: float):
    previous_time = None
    for row in rows(path, 7):
        time, *values = row
        if previous_time is None:
            previous_time = time
            continue
        dt = time - previous_time
        if dt <= 0.0:
            raise ValueError(f"IMU timestamps must increase in {path}")
        msg = Imu()
        stamp(msg, time - t0)
        msg.header.frame_id = "imu_link"
        msg.angular_velocity.x = values[0] / dt
        msg.angular_velocity.y = -values[1] / dt
        msg.angular_velocity.z = -values[2] / dt
        msg.linear_acceleration.x = values[3] / dt
        msg.linear_acceleration.y = -values[4] / dt
        msg.linear_acceleration.z = -values[5] / dt
        msg.orientation_covariance[0] = -1.0
        yield time - t0, "/imu/data_raw", msg
        previous_time = time


def make_gnss_messages(path: Path, t0: float):
    for row in rows(path, 7):
        time, lat, lon, height, sig_lat, sig_lon, sig_height = row
        msg = NavSatFix()
        stamp(msg, time - t0)
        msg.header.frame_id = "gnss_link"
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude, msg.longitude, msg.altitude = lat, lon, height
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        msg.position_covariance[0] = sig_lon * sig_lon
        msg.position_covariance[4] = sig_lat * sig_lat
        msg.position_covariance[8] = sig_height * sig_height
        yield time - t0, "/gnss/fix", msg


def make_truth_messages(path: Path, origin, t0: float):
    for row in rows(path, 11):
        time, lat, lon, height, vn, ve, vd, roll, pitch, yaw = row[1:]
        north, east, down = ned_position(lat, lon, height, origin)
        msg = Odometry()
        stamp(msg, time - t0)
        msg.header.frame_id = "map"
        msg.child_frame_id = "base_link_truth"
        msg.pose.pose.position.x = east
        msg.pose.pose.position.y = north
        msg.pose.pose.position.z = -down
        msg.pose.pose.orientation = truth_orientation(roll, pitch, yaw)
        # Odometry.twist is in base_link_truth, not map.
        rotation = rotation_ned_frd(roll, pitch, yaw)
        forward, right, down_rate = (vn * x + ve * y + vd * z for x, y, z in zip(*rotation))
        msg.twist.twist.linear.x = forward
        msg.twist.twist.linear.y = -right
        msg.twist.twist.linear.z = -down_rate
        yield time - t0, "/ins/truth", msg


def export_one(name: str, imu_rel: str, truth_rel: str, output_root: Path):
    imu_path, truth_path = ROOT / imu_rel, ROOT / truth_rel
    gnss_path = GNSS_PATH
    t0 = min(first_time(imu_path, 7), first_time(gnss_path, 7), first_time(truth_path, 11, 1))

    origin_row = min(rows(gnss_path, 7), key=lambda row: abs(row[0] - first_time(imu_path, 7)))
    origin = (origin_row[1], origin_row[2], ecef(origin_row[1], origin_row[2], origin_row[3]))

    bag_path = output_root / name
    if bag_path.exists():
        raise FileExistsError(f"Output already exists: {bag_path}; remove it before regenerating")
    bag_path.parent.mkdir(parents=True, exist_ok=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    topics = (
        ("/imu/data_raw", "sensor_msgs/msg/Imu"),
        ("/gnss/fix", "sensor_msgs/msg/NavSatFix"),
        ("/ins/truth", "nav_msgs/msg/Odometry"),
    )
    for topic, type_name in topics:
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=len(topics), name=topic, type=type_name, serialization_format="cdr"))

    streams = (
        make_imu_messages(imu_path, t0),
        make_gnss_messages(gnss_path, t0),
        make_truth_messages(truth_path, origin, t0),
    )
    count = 0
    try:
        for relative_time, topic, message in heapq.merge(*streams, key=lambda item: item[0]):
            timestamp_ns = round(relative_time * 1_000_000_000)
            writer.write(topic, serialize_message(message), timestamp_ns)
            count += 1
            if count % 250_000 == 0:
                print(f"{name}: wrote {count:,} messages", flush=True)
    finally:
        del writer
    print(f"Created {bag_path} ({count:,} messages)", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "output/rosbags")
    args = parser.parse_args()
    rclpy.init()
    try:
        for name, (imu_rel, truth_rel) in DATASETS.items():
            export_one(name, imu_rel, truth_rel, args.output.resolve())
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
