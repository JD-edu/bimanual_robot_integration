"""Bridge the Gazebo RGBD sensor to ROS; the robot is spawned separately."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('so101_sensors')) / 'config' / 'rgbd_bridge.yaml'
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='rgbd_bridge', output='screen',
             parameters=[{'config_file': str(config), 'use_sim_time': True}]),
    ])
