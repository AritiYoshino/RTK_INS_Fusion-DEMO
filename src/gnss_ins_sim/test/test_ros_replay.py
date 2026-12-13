"""Small end-to-end regression: real ROS executable, no desktop or external data."""
import csv
import math
import os
from pathlib import Path
import subprocess


def test_ordered_file_replay(tmp_path):
    imu = tmp_path / 'imu.txt'
    gnss = tmp_path / 'fix.pos'
    output = tmp_path / 'result.csv'
    truth = tmp_path / 'empty.nav'
    truth.touch()
    imu.write_text(''.join(f'{t} 0 0 0 0 0 -0.980665\n' for t in ('0', '0.1', '0.2', '0.3')))
    gnss.write_text('0.05 30 10 1 1 1 1\n0.15 30 10 1 1 1 1\n')
    binary = Path(os.environ['REPLAY_EXECUTABLE'])
    command = [str(binary), '--ros-args', '-p', f'imu_file:={imu}', '-p', f'gnss_file:={gnss}',
               '-p', f'truth_file:={truth}', '-p', f'output_csv:={output}',
               '-p', 'shutdown_on_completion:=true', '-p', 'playback_rate:=0.0',
               '-p', 'initial_attitude_from_truth:=false', '-p', 'lever_arm_x:=0.0',
               '-p', 'lever_arm_y:=0.0', '-p', 'lever_arm_z:=0.0']
    env = dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='OFF', ROS_LOG_DIR=str(tmp_path))
    subprocess.run(command, check=True, timeout=15, env=env)
    with output.open() as stream:
        rows = list(csv.DictReader(stream))
    assert [float(row['gps_time_sow']) for row in rows] == [0.1, 0.2, 0.3]
    for row in rows:
        assert math.isclose(float(row['estimate_lat_deg']), 30.0, abs_tol=1e-8)
        assert math.isclose(float(row['estimate_height_m']), 1.0, abs_tol=1e-6)
