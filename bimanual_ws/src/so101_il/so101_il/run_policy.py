"""Execute a trained exemplar policy or an explicit scripted connection test."""

import argparse
import sys
import time
from pathlib import Path

import rclpy
from rclpy.utilities import remove_ros_args

from .control import JointActionRunner
from .demo import scripted_targets
from .observations import ObservationCache
from .train import ExemplarPolicy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--model', type=Path, help='Trained policy .npz')
    group.add_argument('--scripted', action='store_true',
                       help='Connection test only; no learned model')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    try:
        policy = ExemplarPolicy(args.model) if args.model else None
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))
    rclpy.init()
    node = JointActionRunner('so101_il_policy_runner')
    cache = ObservationCache(node)
    status = 0
    try:
        steps = policy.steps if policy else len(scripted_targets())
        for step in range(steps):
            deadline = time.monotonic() + 10.0
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                try:
                    observation = cache.snapshot()['observation']
                    break
                except ValueError:
                    pass
            else:
                raise RuntimeError('Fresh joint state and detected target unavailable')
            target = (policy.predict(observation, step) if policy
                      else scripted_targets()[step])
            node.get_logger().info(f'Executing {"learned" if policy else "scripted"} step '
                                   f'{step + 1}/{steps}')
            node.send_target(target)
        node.get_logger().info('Policy rollout complete')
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
