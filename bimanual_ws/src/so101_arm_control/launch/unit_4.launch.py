"""Start one Gazebo instance with SO101 arm trajectory controllers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from so101_arm_control.model import controlled_urdf


def generate_launch_description():
    description_share = Path(get_package_share_directory('so101_description'))
    gazebo_share = Path(get_package_share_directory('so101_gazebo'))
    arm_share = Path(get_package_share_directory('so101_arm_control'))
    ros_gz_share = Path(get_package_share_directory('ros_gz_sim'))
    urdf = controlled_urdf(
        (description_share / 'urdf' / 'mobile_so101.urdf').read_text(encoding='utf-8'),
        str(arm_share / 'config' / 'controllers.yaml'),
    )
    world = gazebo_share / 'worlds' / 'unit_1.sdf'
    gz_launch = str(ros_gz_share / 'launch' / 'gz_sim.launch.py')
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show Gazebo GUI; false for a headless run'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': f'-r {world}'}.items(),
            condition=IfCondition(gui)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': f'-r -s {world}'}.items(),
            condition=UnlessCondition(gui)),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='clock_bridge', output='screen',
             parameters=[{'config_file': str(gazebo_share / 'config' / 'clock_bridge.yaml')}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='drive_bridge', output='screen',
             parameters=[{'config_file': str(gazebo_share / 'config' / 'drive_bridge.yaml')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', name='spawn_mobile_so101',
             output='screen', arguments=[
                 '-world', 'unit_1', '-string', urdf,
                 '-name', 'mobile_so101', '-z', '0.05',
             ]),
        Node(package='controller_manager', executable='spawner',
             name='spawn_arm_controller', output='screen',
             arguments=['arm_controller', '--controller-manager', '/controller_manager']),
        Node(package='controller_manager', executable='spawner',
             name='spawn_gripper_controller', output='screen',
             arguments=['gripper_controller', '--controller-manager', '/controller_manager']),
    ])
