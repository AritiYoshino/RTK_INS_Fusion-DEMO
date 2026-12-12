from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    default_data_dir = os.environ.get('GNSS_INS_DATA_DIR', str(Path.cwd() / 'data'))
    arguments = [
        DeclareLaunchArgument('data_dir', default_value=default_data_dir),
        DeclareLaunchArgument('imu_file', default_value=''),
        DeclareLaunchArgument('gnss_file', default_value=''),
        DeclareLaunchArgument('truth_file', default_value=''),
        DeclareLaunchArgument('output_csv', default_value=str(Path.cwd() / 'output' / 'gnss_ins.csv')),
        DeclareLaunchArgument('playback_rate', default_value='20.0'),
        DeclareLaunchArgument('start_offset_sec', default_value='0.0'),
        DeclareLaunchArgument('duration_sec', default_value='0.0'),
        DeclareLaunchArgument('shutdown_on_completion', default_value='false'),
        DeclareLaunchArgument('initial_attitude_from_truth', default_value='true'),
        DeclareLaunchArgument('initial_roll_deg', default_value='0.0'),
        DeclareLaunchArgument('initial_pitch_deg', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('lever_arm_x', default_value='0.045'),
        DeclareLaunchArgument('lever_arm_y', default_value='0.46'),
        DeclareLaunchArgument('lever_arm_z', default_value='-0.238'),
        DeclareLaunchArgument('path_publish_stride', default_value='200'),
    ]
    parameter_names = (
        'data_dir', 'imu_file', 'gnss_file', 'truth_file', 'output_csv',
        'playback_rate', 'start_offset_sec', 'duration_sec',
        'shutdown_on_completion', 'initial_attitude_from_truth',
        'initial_roll_deg', 'initial_pitch_deg', 'initial_yaw_deg',
        'lever_arm_x', 'lever_arm_y', 'lever_arm_z', 'path_publish_stride',
    )
    parameters = {name: LaunchConfiguration(name) for name in parameter_names}
    config_path = Path(get_package_share_directory('gnss_ins_sim')) / 'config' / 'start_bag_fusion.yaml'
    with config_path.open(encoding='utf-8') as config_stream:
        config = yaml.safe_load(config_stream)
    parameters['fusion_method'] = int(config.get('fusion_method', 0))
    node = Node(
        package='gnss_ins_sim',
        executable='gnss_ins_replay',
        name='gnss_ins_replay',
        output='screen',
        parameters=[parameters],
    )
    return LaunchDescription(arguments + [node])
