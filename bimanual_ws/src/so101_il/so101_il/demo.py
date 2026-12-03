"""Execute and label a five-step teaching demonstration."""

import argparse
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from so101_arm_control.poses import ARM_POSES, GRIPPER_POSES

from .control import JointActionRunner, make_command
from .observations import ObservationCache


def scripted_targets():
    home = (*ARM_POSES['home'], GRIPPER_POSES['close'])
    ready = (*ARM_POSES['ready'], GRIPPER_POSES['close'])
    opened = (*ARM_POSES['ready'], GRIPPER_POSES['open'])
    return [home, ready, opened, ready, home]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=30.0,
                        help='Wait for recorder and observations (wall seconds)')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if not 0 < args.timeout <= 300:
        parser.error('--timeout must be in (0, 300]')
    rclpy.init()
    node = JointActionRunner('so101_il_demonstrator')
    cache = ObservationCache(node)
    publisher = node.create_publisher(JointState, '/il/demo_command', 10)
    status = 0
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                cache.snapshot(include_images=True)
            except ValueError:
                continue
            if publisher.get_subscription_count() > 0:
                break
        else:
            raise RuntimeError('Recorder or fresh RGBD observation unavailable')
        for index, target in enumerate(scripted_targets()):
            cache.snapshot(include_images=True)
            command = make_command(target)
            command.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(command)
            node.get_logger().info(f'Demonstration step {index + 1}/5')
            time.sleep(0.3)
            node.send_target(target)
        node.get_logger().info('Demonstration complete')
    except (RuntimeError, ValueError, KeyboardInterrupt) as error:
        node.get_logger().error(str(error))
        node.cancel()
        status = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(status)


if __name__ == '__main__':
    main()
