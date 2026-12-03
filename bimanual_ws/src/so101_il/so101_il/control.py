"""Send validated six-joint targets through the existing ROS 2 Control actions."""

import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

from .schema import JOINTS, validate_target


class JointActionRunner(Node):
    def __init__(self, name):
        super().__init__(name)
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    '/gripper_controller/follow_joint_trajectory')
        self.active_handle = None

    def _wait(self, future, timeout, label):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'{label} timed out')
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            raise RuntimeError(f'ROS stopped during {label}')
        if future.exception() is not None:
            raise RuntimeError(f'{label}: {future.exception()}')
        return future.result()

    def _send(self, client, names, positions, duration, label):
        if not client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(f'{label} action server unavailable')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(names)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start.sec = duration
        goal.trajectory.points = [point]
        handle = self._wait(client.send_goal_async(goal), 10.0, f'{label} acceptance')
        if not handle.accepted:
            raise RuntimeError(f'{label} goal rejected')
        self.active_handle = handle
        result = self._wait(handle.get_result_async(), duration + 15.0, f'{label} result')
        self.active_handle = None
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f'{label} failed: status={result.status}, '
                               f'error={result.result.error_code} {result.result.error_string}')

    def send_target(self, values):
        target = validate_target(values)
        self._send(self.arm, JOINTS[:5], target[:5], 2, 'arm')
        self._send(self.gripper, JOINTS[5:], target[5:], 1, 'gripper')

    def cancel(self):
        if self.active_handle is not None:
            try:
                self._wait(self.active_handle.cancel_goal_async(), 5.0, 'goal cancellation')
            except RuntimeError as error:
                self.get_logger().warning(str(error))
            self.active_handle = None


def make_command(values):
    from sensor_msgs.msg import JointState
    command = JointState()
    command.name = list(JOINTS)
    command.position = list(np.asarray(values, dtype=float))
    return command
