"""Send named joint poses through FollowJointTrajectory actions."""

import argparse
import sys

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

from .model import ARM_JOINTS, GRIPPER_JOINT


ARM_POSES = {
    'home': (0.0, 0.0, 0.0, 0.0, 0.0),
    'ready': (0.0, -0.35, 0.70, -0.35, 0.0),
}
# Teaching values; verify jaw direction and useful opening on the physical arm.
GRIPPER_POSES = {'open': 1.20, 'close': 0.0}


class PoseClient(Node):
    def __init__(self):
        super().__init__('so101_pose_client')
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    '/gripper_controller/follow_joint_trajectory')

    def send(self, name: str) -> None:
        if name in ARM_POSES:
            client = self.arm
            joints = ARM_JOINTS
            positions = ARM_POSES[name]
            seconds = 2.0
        else:
            client = self.gripper
            joints = (GRIPPER_JOINT,)
            positions = (GRIPPER_POSES[name],)
            seconds = 1.0
        if not client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(f'{name}: trajectory action server unavailable')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start.sec = int(seconds)
        point.time_from_start.nanosec = int((seconds % 1) * 1e9)
        goal.trajectory.points = [point]
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or not future.result().accepted:
            raise RuntimeError(f'{name}: trajectory goal rejected or timed out')
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=seconds + 15.0)
        if not result_future.done():
            raise RuntimeError(f'{name}: trajectory result timed out')
        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f'{name}: trajectory failed: status={result.status}, '
                               f'error={result.result.error_code} '
                               f'{result.result.error_string}')
        self.get_logger().info(f'{name}: succeeded')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pose', choices=(*ARM_POSES, *GRIPPER_POSES, 'demo'))
    args = parser.parse_args()
    rclpy.init()
    node = PoseClient()
    try:
        sequence = ('home', 'ready', 'open', 'close', 'home') if args.pose == 'demo' else (args.pose,)
        for pose in sequence:
            node.send(pose)
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.get_logger().error(str(exc))
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
