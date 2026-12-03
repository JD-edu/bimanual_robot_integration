"""Gazebo + Cartographer 2D mapping. Save the map with map_saver_cli."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('so101_gazebo'))
    cart_share = Path(get_package_share_directory('so101_cartographer'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Show RViz with the map and laser scan'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'unit_2.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        ),
        Node(package='cartographer_ros', executable='cartographer_node',
             name='cartographer_node', output='screen',
             arguments=['-configuration_directory', str(cart_share / 'config'),
                        '-configuration_basename', 'so101_2d.lua'],
             parameters=[{'use_sim_time': True}]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='occupancy_grid_node', output='screen',
             parameters=[{'use_sim_time': True}],
             arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', str(cart_share / 'rviz' / 'mapping.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
