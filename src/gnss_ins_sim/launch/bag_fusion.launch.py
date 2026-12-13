from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import yaml


def generate_launch_description():
    config_path = Path(get_package_share_directory('gnss_ins_sim')) / 'config' / 'start_bag_fusion.yaml'
    with config_path.open(encoding='utf-8') as config_stream:
        config = yaml.safe_load(config_stream)
    sensor = config['sensors'][config.get('sensor_index', 0)]
    fusion_config = config.get('fusion', {})

    arguments = [
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([
                FindPackageShare('gnss_ins_sim'), 'config', 'bag_fusion.rviz'
            ]),
        ),
        DeclareLaunchArgument('lever_arm_x', default_value=str(sensor['lever_arm'][0])),
        DeclareLaunchArgument('lever_arm_y', default_value=str(sensor['lever_arm'][1])),
        DeclareLaunchArgument('lever_arm_z', default_value=str(sensor['lever_arm'][2])),
        DeclareLaunchArgument('initial_roll_deg', default_value=str(sensor['initial_rpy_deg'][0])),
        DeclareLaunchArgument('initial_pitch_deg', default_value=str(sensor['initial_rpy_deg'][1])),
        DeclareLaunchArgument('initial_yaw_deg', default_value=str(sensor['initial_rpy_deg'][2])),
        DeclareLaunchArgument('path_publish_stride', default_value=str(fusion_config.get('path_publish_stride', 100))),
        DeclareLaunchArgument('path_point_stride', default_value=str(fusion_config.get('path_point_stride', 10))),
        DeclareLaunchArgument('fusion_method', default_value=str(config.get('fusion_method', 0))),
        DeclareLaunchArgument('gnss_fusion_enabled', default_value=str(config.get('gnss_fusion_enabled', True)).lower()),
        DeclareLaunchArgument('gnss_fusion_rate_hz', default_value=str(config.get('gnss_fusion_rate_hz', 1.0))),
        DeclareLaunchArgument('accel_noise_density', default_value=str(fusion_config.get('accel_noise_density', 0.02))),
        DeclareLaunchArgument('gyro_noise_density', default_value=str(fusion_config.get('gyro_noise_density', 0.002))),
        DeclareLaunchArgument('accel_bias_random_walk', default_value=str(fusion_config.get('accel_bias_random_walk', 0.0002))),
        DeclareLaunchArgument('gyro_bias_random_walk', default_value=str(fusion_config.get('gyro_bias_random_walk', 0.00002))),
        DeclareLaunchArgument('imu_topic', default_value=str(fusion_config.get('imu_topic', '/imu/data_raw'))),
        DeclareLaunchArgument('gnss_topic', default_value=str(fusion_config.get('gnss_topic', '/gnss/fix'))),
        DeclareLaunchArgument('odometry_topic', default_value=str(fusion_config.get('odometry_topic', '/ins/odometry'))),
        DeclareLaunchArgument('fused_fix_topic', default_value=str(fusion_config.get('fused_fix_topic', '/ins/fix'))),
        DeclareLaunchArgument('path_topic', default_value=str(fusion_config.get('path_topic', '/ins/path'))),
    ]
    fusion = Node(
        package='gnss_ins_sim',
        executable='gnss_ins_fusion',
        name='gnss_ins_fusion',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'lever_arm_x': LaunchConfiguration('lever_arm_x'),
            'lever_arm_y': LaunchConfiguration('lever_arm_y'),
            'lever_arm_z': LaunchConfiguration('lever_arm_z'),
            'initial_roll_deg': LaunchConfiguration('initial_roll_deg'),
            'initial_pitch_deg': LaunchConfiguration('initial_pitch_deg'),
            'initial_yaw_deg': LaunchConfiguration('initial_yaw_deg'),
            'path_publish_stride': LaunchConfiguration('path_publish_stride'),
            'path_point_stride': LaunchConfiguration('path_point_stride'),
            'fusion_method': LaunchConfiguration('fusion_method'),
            'gnss_fusion_enabled': LaunchConfiguration('gnss_fusion_enabled'),
            'gnss_fusion_rate_hz': LaunchConfiguration('gnss_fusion_rate_hz'),
            'accel_noise_density': LaunchConfiguration('accel_noise_density'),
            'gyro_noise_density': LaunchConfiguration('gyro_noise_density'),
            'accel_bias_random_walk': LaunchConfiguration('accel_bias_random_walk'),
            'gyro_bias_random_walk': LaunchConfiguration('gyro_bias_random_walk'),
            'imu_topic': LaunchConfiguration('imu_topic'),
            'gnss_topic': LaunchConfiguration('gnss_topic'),
            'odometry_topic': LaunchConfiguration('odometry_topic'),
            'fused_fix_topic': LaunchConfiguration('fused_fix_topic'),
            'path_topic': LaunchConfiguration('path_topic'),
        }],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('/ins/path', LaunchConfiguration('path_topic')),
            ('/ins/odometry', LaunchConfiguration('odometry_topic')),
        ],
        output='screen',
    )
    return LaunchDescription(arguments + [fusion, rviz])
