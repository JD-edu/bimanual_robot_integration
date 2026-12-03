"""Start one Gazebo instance, Nav2, and the arm trajectory controllers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    navigation_share = Path(get_package_share_directory('so101_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'map', default_value=str(navigation_share / 'maps' / 'unit_3_map.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(navigation_share / 'launch' / 'unit_6.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'map': LaunchConfiguration('map'),
                'arm_control': 'true',
            }.items(),
        ),
    ])
