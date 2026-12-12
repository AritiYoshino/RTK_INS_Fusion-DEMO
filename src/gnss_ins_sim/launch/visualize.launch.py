from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os
from pathlib import Path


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
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('gnss_ins_sim'), 'config', 'gnss_ins_sim.rviz'
            ]),
        ),
    ]

    replay_parameter_names = (
        'data_dir', 'imu_file', 'gnss_file', 'truth_file', 'output_csv',
        'playback_rate', 'start_offset_sec', 'duration_sec',
        'shutdown_on_completion', 'initial_attitude_from_truth',
        'initial_roll_deg', 'initial_pitch_deg', 'initial_yaw_deg',
        'lever_arm_x', 'lever_arm_y', 'lever_arm_z', 'path_publish_stride',
    )
    replay = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('gnss_ins_sim'), 'launch', 'replay.launch.py'
        ])),
        launch_arguments={
            name: LaunchConfiguration(name) for name in replay_parameter_names
        }.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        output='screen',
    )
    return LaunchDescription(arguments + [rviz, replay])
