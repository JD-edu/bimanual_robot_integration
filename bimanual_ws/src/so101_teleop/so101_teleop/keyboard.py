"""Interactive keyboard control. A key selects a motion until the next key."""

import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


MOTIONS = {
    'w': (1, 0), 'x': (-1, 0),
    'a': (0, 1), 'd': (0, -1),
    'q': (1, 1), 'e': (1, -1),
    'z': (-1, -1), 'c': (-1, 1),
    's': (0, 0), ' ': (0, 0),
}


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('so101_keyboard')
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 0.8)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

    def publish_motion(self, linear, angular):
        msg = Twist()
        msg.linear.x = linear * self.get_parameter('linear_speed').value
        msg.angular.z = angular * self.get_parameter('angular_speed').value
        self.publisher.publish(msg)


def main():
    if not sys.stdin.isatty():
        raise SystemExit('keyboard teleop needs an interactive terminal')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = KeyboardTeleop()
    deadline = time.monotonic() + 3.0
    while node.count_subscribers('/cmd_vel') == 0 and time.monotonic() < deadline:
        time.sleep(0.1)
    if node.count_subscribers('/cmd_vel') == 0:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(
            'No /cmd_vel bridge found. Stop unit_1.launch.py and start '
            'ros2 launch so101_gazebo unit_2.launch.py in another terminal.'
        )
    old_settings = termios.tcgetattr(sys.stdin)
    motion = (0, 0)
    print('w/x forward/back, a/d turn, q/e/z/c diagonal, s/space stop, p quit', flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1).lower()
                if key == 'p':
                    break
                if key in MOTIONS:
                    motion = MOTIONS[key]
                    print(f'linear={motion[0]}, angular={motion[1]}', flush=True)
            node.publish_motion(*motion)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.publish_motion(0, 0)
            time.sleep(0.05)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
