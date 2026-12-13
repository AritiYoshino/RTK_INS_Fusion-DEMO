"""Exercise the installed launch entry point and topic node with no rosbag or RViz."""
import os
from pathlib import Path
import signal
import subprocess
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import String
import yaml


ROOT = Path(__file__).resolve().parents[3]


def test_launch_reorders_and_drains_on_idle(tmp_path, monkeypatch):
    for key, value in {'ROS_DOMAIN_ID': str(10 + os.getpid() % 90),
                       'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                       'ROS_LOG_DIR': str(tmp_path)}.items():
        monkeypatch.setenv(key, value)
    prefix = f'/test_{os.getpid()}'
    overlay = tmp_path / 'profile.yaml'
    overlay.write_text(yaml.safe_dump({
        'extends': str(ROOT / 'config/awesome_config.yaml'),
        'sensor_index': 0, 'fusion_method': 'EKF', 'gnss_fusion_enabled': True,
        'gnss_fusion_rate_hz': 0.0,
        'sensors': {0: {'imu_topic': prefix + '/imu', 'gnss_topic': prefix + '/fix'}},
        'fusion': {'imu_topic': prefix + '/unused', 'reorder_window_s': 0.25,
                   'update_topic': prefix + '/corrections', 'odometry_topic': prefix + '/odom',
                   'fused_fix_topic': prefix + '/fused', 'path_topic': prefix + '/path'},
    }))
    printed = subprocess.check_output([ROOT / 'scripts/start_bag_fusion.sh', overlay, '--print-config'],
                                      env=dict(os.environ, ROS_SETUP='/unused'), timeout=5)
    params = yaml.safe_load(printed)['parameters']
    assert params['imu_topic'] == prefix + '/imu'

    rclpy.init(args=[])
    node = rclpy.create_node('fusion_test_probe')
    command = ['ros2', 'launch', 'gnss_ins_sim', 'bag_fusion.launch.py',
               f'config_file:={overlay}', 'rviz:=false']
    proc = subprocess.Popen(command, start_new_session=True)

    def wait_for(condition):
        deadline = time.monotonic() + 15
        while not condition():
            assert proc.poll() is None, 'fusion launch terminated early'
            assert time.monotonic() < deadline, 'timeout waiting for topic discovery or output'
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        imu = node.create_publisher(Imu, params['imu_topic'], 10)
        fixes = node.create_publisher(NavSatFix, params['gnss_topic'], 10)
        odom, events = [], []
        poses = node.create_subscription(Odometry, params['odometry_topic'], odom.append, 10)
        updates = node.create_subscription(String, params['update_topic'], events.append, 10)
        wait_for(lambda: imu.get_subscription_count() and fixes.get_subscription_count()
                 and poses.get_publisher_count() and updates.get_publisher_count())

        # Wait for a full round trip to the launched node before sending a short
        # best-effort stream, and check its effective parameters against the CLI.
        client = AsyncParameterClient(node, '/gnss_ins_fusion')
        assert client.wait_for_services(timeout_sec=5)
        response = client.get_parameters(['imu_topic', 'reorder_window_s', 'fusion_method'])
        wait_for(response.done)
        topic, window, method = response.result().values
        assert topic.string_value == params['imu_topic']
        assert window.double_value == params['reorder_window_s']
        assert method.integer_value == params['fusion_method']

        # Both streams arrive out of order. No /clock is published, and all
        # samples fit inside the reorder window, so only the idle timer drains it.
        for ns in (200000000, 0, 100000000):
            sample = Imu()
            sample.header.stamp.sec = 10
            sample.header.stamp.nanosec = ns
            sample.linear_acceleration.z = 9.80665
            imu.publish(sample)
        for ns, status in [(50000000, NavSatStatus.STATUS_FIX), (20000000, NavSatStatus.STATUS_UNKNOWN),
                           (10000000, NavSatStatus.STATUS_NO_FIX), (0, NavSatStatus.STATUS_FIX)]:
            fix = NavSatFix(latitude=30.0, longitude=10.0, altitude=1.0)
            fix.status.status = status
            fix.header.stamp.sec = 10
            fix.header.stamp.nanosec = ns
            fixes.publish(fix)
        wait_for(lambda: len(odom) >= 3 and events)
        assert [m.header.stamp.nanosec for m in odom] == [0, 100000000, 200000000]
        assert len(events) == 1 and 't=10.050s' in events[0].data
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
