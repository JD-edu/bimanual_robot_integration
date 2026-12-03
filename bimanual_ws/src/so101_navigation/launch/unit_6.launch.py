"""Run saved-map navigation plus bounded recovery and waypoint following."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('so101_navigation'))
    params = str(share / 'config' / 'nav2_params.yaml')
    bt_xml = str(share / 'behavior_trees' / 'unit_6_recovery.xml')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('arm_control', default_value='false'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'unit_3_map.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'navigation.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'start_sim': LaunchConfiguration('start_sim'),
                'arm_control': LaunchConfiguration('arm_control'),
                'map': LaunchConfiguration('map'),
                'bt_xml': bt_xml,
            }.items(),
        ),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen',
             parameters=[params, {'use_sim_time': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_waypoints', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['waypoint_follower']}]),
    ])
