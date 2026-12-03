"""Send a known reachable joint target, then solve IK and execute its pose."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from so101_arm_control.model import controlled_urdf


def generate_launch_description():
    description_share = Path(get_package_share_directory('so101_description'))
    arm_share = Path(get_package_share_directory('so101_arm_control'))
    base_urdf = description_share / 'urdf' / 'mobile_so101.urdf'
    config = (
        MoveItConfigsBuilder('so101_mobile', package_name='so101_arm_moveit')
        .robot_description(file_path=str(base_urdf))
        .robot_description_semantic(file_path='config/mobile_so101.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .planning_pipelines(default_planning_pipeline='ompl', pipelines=['ompl'])
        .to_moveit_configs()
    )
    config.robot_description = {
        'robot_description': controlled_urdf(
            base_urdf.read_text(encoding='utf-8'),
            str(arm_share / 'config' / 'controllers.yaml'),
        )
    }
    return LaunchDescription([
        Node(package='so101_arm_moveit', executable='plan_and_execute',
             name='so101_plan_and_execute', output='screen',
             parameters=[config.to_dict(), {'use_sim_time': True}]),
    ])
