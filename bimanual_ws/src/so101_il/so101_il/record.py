"""Record synchronized RGBD observations and demonstrated joint targets."""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from .observations import ObservationCache
from .schema import JOINTS, SCHEMA_VERSION, ordered_positions, validate_target


class DemoRecorder(Node):
    def __init__(self):
        super().__init__('so101_il_recorder')
        self.cache = ObservationCache(self)
        self.samples = []
        self.create_subscription(JointState, '/il/demo_command', self._on_command, 10)

    def _on_command(self, message):
        try:
            target = validate_target(ordered_positions(message))
            sample = self.cache.snapshot(include_images=True)
        except (ValueError, RuntimeError) as error:
            self.get_logger().warning(f'Skipped demonstration command: {error}')
            return
        sample['target'] = target
        sample['step'] = len(self.samples)
        self.samples.append(sample)
        self.get_logger().info(f'Recorded step {len(self.samples)}')

    def save(self, path: Path):
        if not self.samples:
            raise ValueError('No valid demonstration samples were recorded')
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            path, schema_version=np.array(SCHEMA_VERSION),
            joints=np.array(JOINTS),
            observation=np.stack([s['observation'] for s in self.samples]),
            target=np.stack([s['target'] for s in self.samples]),
            step=np.array([s['step'] for s in self.samples], dtype=np.int32),
            color=np.stack([s['color'] for s in self.samples]),
            depth=np.stack([s['depth'] for s in self.samples]),
            stamp_ns=np.array([s['stamp_ns'] for s in self.samples], dtype=np.int64),
        )
        self.get_logger().info(f'Saved {len(self.samples)} samples to {path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--steps', type=int, default=5)
    parser.add_argument('--timeout', type=float, default=120.0)
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    if args.steps < 1 or args.steps > 100 or not np.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('steps must be 1..100 and timeout must be positive')
    if args.output.exists():
        parser.error(f'Output already exists: {args.output}')
    rclpy.init()
    node = DemoRecorder()
    deadline = time.monotonic() + args.timeout
    status = 0
    try:
        while rclpy.ok() and len(node.samples) < args.steps and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if len(node.samples) != args.steps:
            raise RuntimeError(f'Expected {args.steps} steps, received {len(node.samples)}')
        node.save(args.output)
    except (RuntimeError, ValueError, KeyboardInterrupt) as error:
        node.get_logger().error(str(error))
        status = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(status)


if __name__ == '__main__':
    main()
