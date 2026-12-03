"""Start the teaching world, spawn the robot, and expose its ROS description."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description_share = Path(get_package_share_directory('so101_description'))
    gazebo_share = Path(get_package_share_directory('so101_gazebo'))
    ros_gz_share = Path(get_package_share_directory('ros_gz_sim'))
    urdf = description_share / 'urdf' / 'mobile_so101.urdf'
    world = gazebo_share / 'worlds' / 'unit_1.sdf'
    clock_config = gazebo_share / 'config' / 'clock_bridge.yaml'
    gz_launch = str(ros_gz_share / 'launch' / 'gz_sim.launch.py')
    gui = LaunchConfiguration('gui')
    publish_fake_joint_states = LaunchConfiguration('publish_fake_joint_states')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show Gazebo window; use gui:=false on a headless computer'),
        DeclareLaunchArgument('publish_fake_joint_states', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                 launch_arguments={'gz_args': f'-r {world}'}.items(),
                                 condition=IfCondition(gui)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                 launch_arguments={'gz_args': f'-r -s {world}'}.items(),
                                 condition=UnlessCondition(gui)),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='clock_bridge', output='screen',
             parameters=[{'config_file': str(clock_config)}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': urdf.read_text(encoding='utf-8'),
                          'use_sim_time': True}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(publish_fake_joint_states)),
        Node(package='ros_gz_sim', executable='create', name='spawn_mobile_so101',
             output='screen', parameters=[{'world': 'unit_1', 'file': str(urdf),
                                           'name': 'mobile_so101', 'z': 0.05}]),
    ])
