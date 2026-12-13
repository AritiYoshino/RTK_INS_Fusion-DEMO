"""File replay launch arguments, with or without the optional RViz node."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .loader import resolve_config


def replay_description(*, visualize=False):
    directory = Path(get_package_share_directory('gnss_ins_sim')) / 'config'
    profile = resolve_config(directory / 'awesome_config.yaml').parameters
    defaults = {
        'data_dir': os.environ.get('GNSS_INS_DATA_DIR', str(Path.cwd() / 'data')),
        'imu_file': '', 'gnss_file': '', 'truth_file': '',
        'output_csv': str(Path.cwd() / 'output' / 'gnss_ins.csv'),
        'playback_rate': 20.0, 'start_offset_sec': 0.0, 'duration_sec': 0.0,
        'shutdown_on_completion': False, 'initial_attitude_from_truth': True,
        'path_publish_stride': profile.get('path_publish_stride', 200),
        'path_max_points': profile.get('path_max_points', 20000),
    }
    for key in ('lever_arm_x', 'lever_arm_y', 'lever_arm_z', 'initial_roll_deg',
                'initial_pitch_deg', 'initial_yaw_deg'):
        defaults[key] = profile[key]
    actions = []
    parameters = {}
    for name, default in defaults.items():
        value = str(default).lower() if isinstance(default, bool) else str(default)
        actions.append(DeclareLaunchArgument(name, default_value=value))
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=type(default))
    for key in ('fusion_method', 'accel_noise_density', 'gyro_noise_density',
                'accel_bias_random_walk', 'gyro_bias_random_walk', 'gnss_fusion_enabled',
                'gnss_fusion_rate_hz', 'imu_topic', 'gnss_topic', 'odometry_topic'):
        if key in profile:
            parameters[key] = profile[key]
    parameters['estimate_path_topic'] = profile['path_topic']
    if visualize:
        actions.append(DeclareLaunchArgument('rviz_config', default_value=str(directory / 'gnss_ins_sim.rviz')))
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            remappings=[('/ins/path', profile['path_topic']), ('/ins/odometry', profile['odometry_topic'])],
        ))
    actions.append(Node(package='gnss_ins_sim', executable='gnss_ins_replay',
                        name='gnss_ins_replay', output='screen', parameters=[parameters]))
    return LaunchDescription(actions)
