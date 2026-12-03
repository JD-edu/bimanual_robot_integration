"""Start the Unit 1 world with wheel command and state bridges."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('so101_gazebo'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'unit_1.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'publish_fake_joint_states': 'false',
            }.items(),
        ),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='drive_bridge', output='screen',
             parameters=[{'config_file': str(gazebo_share / 'config' / 'drive_bridge.yaml')}]),
    ])
