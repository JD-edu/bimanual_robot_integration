"""Run Cartographer 2D with the existing MuJoCo bridge."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('so101_navigation'))
    rviz = LaunchConfiguration('rviz')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start RViz with map and scan displays'),
        Node(package='cartographer_ros', executable='cartographer_node',
             name='cartographer', output='screen',
             arguments=['-configuration_directory', str(share / 'config'),
                        '-configuration_basename', 'so101_2d.lua'],
             remappings=[('scan', '/scan'), ('odom', '/odom')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid', output='screen',
             parameters=[{'resolution': 0.05, 'publish_period_sec': 1.0}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
             arguments=['-d', str(share / 'rviz' / 'mapping.rviz')], output='screen'),
    ])
