"""Run one Gazebo, Nav2, arm control, RGBD camera, and perception stack."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensors = Path(get_package_share_directory('so101_sensors'))
    navigation = Path(get_package_share_directory('so101_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('spawn_target', default_value='true'),
        DeclareLaunchArgument('map', default_value=str(navigation / 'maps' / 'unit_3_map.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sensors / 'launch' / 'unit_8_sim.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'spawn_target': LaunchConfiguration('spawn_target')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(navigation / 'launch' / 'unit_6.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'map': LaunchConfiguration('map'),
                'start_sim': 'false',
            }.items()),
        Node(package='so101_perception', executable='detect_red_target',
             name='red_target_detector', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
