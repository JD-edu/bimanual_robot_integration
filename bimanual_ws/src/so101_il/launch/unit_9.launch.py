"""Start the Unit 8 camera, perception, and arm controllers for IL work."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    perception = Path(get_package_share_directory('so101_perception'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(perception / 'launch' / 'unit_8.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items()),
    ])
