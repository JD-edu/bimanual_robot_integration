"""Run an ordered map-frame route through Nav2 FollowWaypoints."""

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.utilities import remove_ros_args
import yaml


def load_route(path: Path):
    """Validate a short, map-frame route before it can move the robot."""
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('frame_id') != 'map':
        raise ValueError('route frame_id must be map')
    waypoints = data.get('waypoints')
    if not isinstance(waypoints, list) or not 1 <= len(waypoints) <= 32:
        raise ValueError('route needs 1 to 32 waypoints')
    parsed = []
    for index, waypoint in enumerate(waypoints):
        if not isinstance(waypoint, dict) or set(waypoint) != {'x', 'y', 'yaw'}:
            raise ValueError(f'waypoint {index} needs x, y, yaw')
        values = []
        for key in ('x', 'y', 'yaw'):
            value = waypoint[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'waypoint {index} {key} must be finite')
            values.append(float(value))
        parsed.append(tuple(values))
    return parsed


class RouteClient(Node):
    def __init__(self):
        super().__init__('so101_route_client')
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.client = ActionClient(self, FollowWaypoints, '/follow_waypoints')
        self.stop_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_handle = None
        self.result_future = None
        self.current_waypoint = None

    def _feedback(self, message):
        index = message.feedback.current_waypoint
        if index != self.current_waypoint:
            self.current_waypoint = index
            self.get_logger().info(f'Heading to waypoint {index + 1}')

    def _cancel(self):
        if self.goal_handle is None:
            return
        future = self.goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if self.result_future is not None and not self.result_future.done():
            rclpy.spin_until_future_complete(self, self.result_future, timeout_sec=5.0)

    def stop(self):
        self.stop_publisher.publish(Twist())

    def follow(self, route, timeout: float):
        if not self.client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('/follow_waypoints action server is unavailable')
        goal = FollowWaypoints.Goal()
        goal.number_of_loops = 0
        goal.goal_index = 0
        for x, y, yaw in route:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal.poses.append(pose)
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.done() or not future.result().accepted:
            raise RuntimeError('FollowWaypoints goal was rejected or timed out')
        self.goal_handle = future.result()
        result_future = self.goal_handle.get_result_async()
        self.result_future = result_future
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not result_future.done():
            if time.monotonic() >= deadline:
                self._cancel()
                raise RuntimeError(f'Route exceeded {timeout:.0f} s and was canceled')
            rclpy.spin_once(self, timeout_sec=0.2)
        if not result_future.done():
            raise RuntimeError('ROS shutdown before route completion')
        response = result_future.result()
        missed = response.result.missed_waypoints
        if missed:
            details = ', '.join(f'{item.index + 1} (error {item.error_code})' for item in missed)
            raise RuntimeError(f'Missed waypoints: {details}')
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f'Route failed: status={response.status}, '
                               f'error={response.result.error_code} '
                               f'{response.result.error_msg}')
        self.get_logger().info(f'Completed {len(route)} waypoints')


def main():
    default_route = Path(get_package_share_directory('so101_navigation')) / 'config' / 'unit_6_route.yaml'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', type=Path, default=default_route)
    parser.add_argument('--timeout', type=float, default=240.0,
                        help='Wall-clock seconds allowed for the whole route')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be a positive finite number')
    try:
        route = load_route(args.route)
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    rclpy.init()
    node = RouteClient()
    status = 0
    try:
        node.follow(route, args.timeout)
    except KeyboardInterrupt:
        node.get_logger().warning('Route interrupted; canceling navigation')
        node._cancel()
        status = 1
    except RuntimeError as error:
        node.get_logger().error(str(error))
        status = 1
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(status)


if __name__ == '__main__':
    main()
