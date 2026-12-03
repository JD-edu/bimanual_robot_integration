"""Start one Unit 8 Gazebo instance and red target detection."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensors = Path(get_package_share_directory('so101_sensors'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sensors / 'launch' / 'unit_8_sim.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items()),
        Node(package='so101_perception', executable='detect_red_target',
             name='red_target_detector', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
