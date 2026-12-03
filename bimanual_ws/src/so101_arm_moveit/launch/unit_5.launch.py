"""Start Unit 4 Gazebo controllers plus MoveIt planning and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from so101_arm_control.model import controlled_urdf


def generate_launch_description():
    moveit_share = Path(get_package_share_directory('so101_arm_moveit'))
    arm_share = Path(get_package_share_directory('so101_arm_control'))
    description_share = Path(get_package_share_directory('so101_description'))
    base_urdf = description_share / 'urdf' / 'mobile_so101.urdf'
    robot_description = controlled_urdf(
        base_urdf.read_text(encoding='utf-8'),
        str(arm_share / 'config' / 'controllers.yaml'),
    )
    config = (
        MoveItConfigsBuilder('so101_mobile', package_name='so101_arm_moveit')
        .robot_description(file_path=str(base_urdf))
        .robot_description_semantic(file_path='config/mobile_so101.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(default_planning_pipeline='ompl', pipelines=['ompl'])
        .trajectory_execution(file_path='config/moveit_controllers.yaml',
                              moveit_manage_controllers=False)
        .planning_scene_monitor(publish_robot_description=True,
                                publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    # Both MoveIt and robot_state_publisher must describe the exact same robot.
    config.robot_description = {'robot_description': robot_description}
    common = [config.to_dict(), {'use_sim_time': True}]
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(arm_share / 'launch' / 'unit_4.launch.py')),
            launch_arguments={'gui': gui}.items(),
        ),
        Node(package='moveit_ros_move_group', executable='move_group',
             name='move_group', output='screen',
             parameters=common + [{'allow_trajectory_execution': True,
                                   'publish_monitored_planning_scene': True}]),
        TimerAction(period=4.0, actions=[
            Node(package='so101_arm_moveit', executable='add_world_obstacles',
                 name='add_world_obstacles', output='screen'),
        ]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', str(moveit_share / 'config' / 'moveit.rviz')],
             parameters=common, condition=IfCondition(rviz)),
    ])
