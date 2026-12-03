"""Run navigation, visual gating, learned arm motion, and return-to-start."""

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from so101_il.control import JointActionRunner
from so101_il.demo import scripted_targets
from so101_il.observations import ObservationCache
from so101_il.schema import ordered_positions
from so101_il.train import ExemplarPolicy


class IntegratedScenario(JointActionRunner):
    def __init__(self):
        super().__init__('so101_unit_10_scenario')
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cache = ObservationCache(self)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_time = None
        self.linear_speed = float('inf')
        self.angular_speed = float('inf')
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)

    def _on_odom(self, message):
        linear = message.twist.twist.linear
        self.linear_speed = math.hypot(linear.x, linear.y)
        self.angular_speed = abs(message.twist.twist.angular.z)
        self.odom_time = time.monotonic()

    def check_single_clock(self):
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            count = self.count_publishers('/clock')
            if count == 1:
                self.get_logger().info('One /clock publisher detected')
                return
            if count > 1:
                raise RuntimeError(f'Expected one /clock publisher, found {count}')
        raise RuntimeError('No /clock publisher found')

    def navigate(self, x, y, yaw, timeout, label):
        if not self.nav.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('/navigate_to_pose action server unavailable')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f'{label}: navigating to ({x:.2f}, {y:.2f}, {yaw:.2f})')
        handle = self._wait(self.nav.send_goal_async(goal), 10.0, f'{label} acceptance')
        if not handle.accepted:
            raise RuntimeError(f'{label} goal rejected')
        self.active_handle = handle
        response = self._wait(handle.get_result_async(), timeout, f'{label} result')
        self.active_handle = None
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f'{label} failed: status={response.status}, '
                               f'error={response.result.error_code} '
                               f'{response.result.error_msg}')
        self.stop_pub.publish(Twist())
        self.wait_for_stopped_base()
        self.get_logger().info(f'{label}: succeeded and base stopped')

    def wait_for_stopped_base(self):
        deadline = time.monotonic() + 10.0
        stable_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            fresh = self.odom_time is not None and now - self.odom_time < 0.5
            stopped = fresh and self.linear_speed < 0.03 and self.angular_speed < 0.05
            if stopped:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= 0.5:
                    return
            else:
                stable_since = None
        raise RuntimeError('Base failed the odometry stop check')

    def wait_for_target(self):
        deadline = time.monotonic() + 10.0
        last_point_receipt = None
        consecutive = 0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                observation = self.cache.snapshot()['observation']
            except ValueError:
                consecutive = 0
                continue
            point_receipt = self.cache.messages['point'][1]
            if point_receipt == last_point_receipt:
                continue
            last_point_receipt = point_receipt
            xyz = observation[6:]
            if not 0.1 < np.linalg.norm(xyz) < 2.0:
                consecutive = 0
                continue
            consecutive += 1
            if consecutive >= 3:
                self.get_logger().info(f'Target stable in arm_base_link: {xyz.round(3)} m')
                return
        raise RuntimeError('No three consecutive fresh target detections')

    def verify_home(self):
        goal = np.asarray(scripted_targets()[-1], dtype=np.float64)
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                if time.monotonic() - self.cache.messages['joints'][1] > 0.5:
                    continue
                actual = ordered_positions(self.cache.messages['joints'][0])
            except (KeyError, ValueError):
                continue
            if np.max(np.abs(actual - goal)) < 0.15:
                self.get_logger().info('Arm and gripper returned to home')
                return
        raise RuntimeError('Final joint state is not home within 0.15 rad')

    def run(self, x, y, yaw, timeout, policy, scripted, prepare):
        self.check_single_clock()
        self.get_logger().info('Stowing arm before base movement')
        self.send_target(scripted_targets()[0])
        self.navigate(x, y, yaw, timeout, 'approach')
        self.wait_for_target()
        if prepare:
            self.get_logger().info('Preparation complete; record demonstrations at this pose')
            return
        steps = policy.steps if policy else len(scripted_targets())
        for step in range(steps):
            self.wait_for_target()
            observation = self.cache.snapshot()['observation']
            target = (policy.predict(observation, step) if policy
                      else scripted_targets()[step])
            self.get_logger().info(f'{"learned" if policy else "scripted"} step '
                                   f'{step + 1}/{steps}')
            self.send_target(target)
        self.verify_home()
        self.navigate(0.0, 0.0, 0.0, timeout, 'return')
        self.get_logger().info('Unit 10 integrated scenario completed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--model', type=Path, help='Trained Unit 9 policy file')
    group.add_argument('--scripted', action='store_true', help='Connection test, not learning')
    group.add_argument('--prepare', action='store_true',
                       help='Move to the work pose for collecting new demonstrations')
    parser.add_argument('--x', type=float, default=0.6)
    parser.add_argument('--y', type=float, default=0.0)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--nav-timeout', type=float, default=120.0)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if not all(math.isfinite(v) for v in (args.x, args.y, args.yaw, args.nav_timeout)):
        parser.error('Goal and timeout must be finite')
    if args.nav_timeout <= 0:
        parser.error('--nav-timeout must be positive')
    try:
        policy = ExemplarPolicy(args.model) if args.model else None
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))
    rclpy.init()
    node = IntegratedScenario()
    status = 0
    try:
        node.run(args.x, args.y, args.yaw, args.nav_timeout,
                 policy, args.scripted, args.prepare)
    except (RuntimeError, ValueError, KeyboardInterrupt) as error:
        node.get_logger().error(f'Scenario stopped: {error}')
        node.cancel()
        status = 1
    finally:
        node.stop_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(status)


if __name__ == '__main__':
    main()
