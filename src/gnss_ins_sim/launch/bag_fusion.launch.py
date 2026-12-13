from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from gnss_ins_config.loader import resolve_config


def config_dir():
    return Path(get_package_share_directory('gnss_ins_sim')) / 'config'


def setup_nodes(context):
    profile = Path(LaunchConfiguration('config_file').perform(context)).expanduser()
    run = resolve_config(profile if profile.is_absolute() else config_dir() / profile)
    parameters = dict(run.parameters, use_sim_time=True)
    if parameters['coupling_mode'] == 'tight':
        bag_path = LaunchConfiguration('bag_path', default='').perform(context)
        parameters['bag_path'] = bag_path or (str(run.bag) if run.bag.is_dir() else '')
    fusion = Node(
        package='gnss_ins_sim', executable='gnss_ins_fusion', name='gnss_ins_fusion',
        output='screen', parameters=[parameters],
    )
    truth_path = Node(
        package='gnss_ins_sim', executable='gnss_ins_truth_path', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'path_max_points': parameters.get('path_max_points', 20000)}],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        remappings=[('/ins/path', parameters['path_topic']),
                    ('/ins/odometry', parameters['odometry_topic'])],
    )
    return [fusion, truth_path, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value='awesome_config.yaml',
                              description='Installed YAML profile/selector or absolute path'),
        DeclareLaunchArgument('bag_path', default_value='',
                              description='Override the UrbanNav bag used to preload navigation data'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('rviz_config', default_value=str(config_dir() / 'bag_fusion.rviz')),
        OpaqueFunction(function=setup_nodes),
    ])
