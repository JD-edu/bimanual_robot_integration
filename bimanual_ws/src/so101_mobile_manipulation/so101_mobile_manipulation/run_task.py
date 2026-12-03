"""Move to a map pose, confirm the base stopped, and run a joint-space arm demo."""

import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
from so101_arm_control.model import ARM_JOINTS, GRIPPER_JOINT
from so101_arm_control.poses import ARM_POSES, GRIPPER_POSES
from trajectory_msgs.msg import JointTrajectoryPoint


class MobileManipulationTask(Node):
    def __init__(self, sim_time: bool):
        super().__init__('so101_mobile_manipulation_task')
        self.set_parameters([Parameter('use_sim_time', value=sim_time)])
        self.navigation = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    '/gripper_controller/follow_joint_trajectory')
        self.stop_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.last_odom_time = None
        self.linear_speed = float('inf')
        self.angular_speed = float('inf')
        self.active_goal = None
        self.active_result = None

    def _odom_callback(self, message):
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        self.linear_speed = math.hypot(linear.x, linear.y)
        self.angular_speed = abs(angular.z)
        self.last_odom_time = time.monotonic()

    def _wait_future(self, future, timeout: float, label: str):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'{label} timed out after {timeout:g} s')
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            raise RuntimeError(f'ROS stopped during {label}')
        exception = future.exception()
        if exception is not None:
            raise RuntimeError(f'{label}: {exception}') from exception
        return future.result()

    def _send_goal(self, client, goal, label: str):
        if not client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(f'{label} action server unavailable')
        handle = self._wait_future(client.send_goal_async(goal), 10.0, f'{label} acceptance')
        if not handle.accepted:
            raise RuntimeError(f'{label} goal rejected')
        self.active_goal = handle
        self.active_result = handle.get_result_async()

    def _finish_goal(self, timeout: float, label: str):
        response = self._wait_future(self.active_result, timeout, f'{label} result')
        self.active_goal = None
        self.active_result = None
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{label} failed with status {response.status}')
        return response.result

    def cancel_active_goal(self):
        if self.active_goal is None:
            return
        try:
            self._wait_future(self.active_goal.cancel_goal_async(), 5.0, 'goal cancellation')
            if self.active_result is not None and not self.active_result.done():
                self._wait_future(self.active_result, 5.0, 'canceled goal result')
        except RuntimeError as error:
            self.get_logger().warning(str(error))
        finally:
            self.active_goal = None
            self.active_result = None

    def stop_base(self):
        self.stop_publisher.publish(Twist())

    def navigate(self, x: float, y: float, yaw: float, timeout: float):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f'Navigating to map pose ({x:.2f}, {y:.2f}, {yaw:.2f})')
        self._send_goal(self.navigation, goal, 'navigation')
        result = self._finish_goal(timeout, 'navigation')
        if result.error_code != 0:
            raise RuntimeError(f'navigation error {result.error_code}: {result.error_msg}')
        self.stop_base()
        self.get_logger().info('Navigation succeeded')

    def wait_for_stopped_base(self, timeout: float = 10.0):
        self.get_logger().info('Checking base odometry before arm operation')
        deadline = time.monotonic() + timeout
        stable_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            fresh = self.last_odom_time is not None and now - self.last_odom_time < 0.5
            stopped = fresh and self.linear_speed < 0.03 and self.angular_speed < 0.05
            if stopped:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 0.5:
                    self.get_logger().info('Base stopped')
                    return
            else:
                stable_since = None
        raise RuntimeError('Base did not remain stopped with fresh /odom for 0.5 s')

    def move_joint_pose(self, name: str):
        if name in ARM_POSES:
            client, joints, positions, seconds = self.arm, ARM_JOINTS, ARM_POSES[name], 2
        else:
            client = self.gripper
            joints, positions, seconds = (GRIPPER_JOINT,), (GRIPPER_POSES[name],), 1
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joints)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start.sec = seconds
        goal.trajectory.points = [point]
        self.get_logger().info(f'Moving {name}')
        self._send_goal(client, goal, name)
        result = self._finish_goal(seconds + 15.0, name)
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'{name} trajectory error {result.error_code}: {result.error_string}')
        self.get_logger().info(f'{name} succeeded')

    def run(self, x: float, y: float, yaw: float, timeout: float):
        self.move_joint_pose('home')
        self.navigate(x, y, yaw, timeout)
        self.wait_for_stopped_base()
        for pose in ('ready', 'open', 'close', 'home'):
            self.move_joint_pose(pose)
        self.get_logger().info('Mobile manipulation task completed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--x', type=float, default=0.6, help='Target x in map frame (m)')
    parser.add_argument('--y', type=float, default=0.0, help='Target y in map frame (m)')
    parser.add_argument('--yaw', type=float, default=0.0, help='Target heading (rad)')
    parser.add_argument('--timeout', type=float, default=120.0,
                        help='Maximum navigation wall time (s)')
    parser.add_argument('--sim-time', action='store_true',
                        help='Use Gazebo /clock; omit for real hardware')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if not all(math.isfinite(v) for v in (args.x, args.y, args.yaw, args.timeout)):
        parser.error('x, y, yaw, and timeout must be finite')
    if args.timeout <= 0:
        parser.error('--timeout must be positive')
    rclpy.init()
    node = MobileManipulationTask(args.sim_time)
    status = 0
    try:
        node.run(args.x, args.y, args.yaw, args.timeout)
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(f'Task stopped: {error}')
        node.cancel_active_goal()
        status = 1
    finally:
        node.stop_base()
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(status)


if __name__ == '__main__':
    main()
