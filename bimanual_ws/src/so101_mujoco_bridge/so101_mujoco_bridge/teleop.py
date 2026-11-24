"""Terminal WASD teleop for the SO101 mobile base."""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

LINEAR_SPEED = 0.15  # m/s
ANGULAR_SPEED = 0.8  # rad/s
PUBLISH_PERIOD = 0.1


def main():
    if not sys.stdin.isatty():
        raise SystemExit('키보드 터미널에서 실행하세요. stdin이 TTY가 아닙니다.')
    rclpy.init()
    node = Node('so101_wasd_teleop')
    publisher = node.create_publisher(Twist, '/cmd_vel', 10)
    old_settings = termios.tcgetattr(sys.stdin)
    command = Twist()
    print('W 전진 | S 후진 | A 좌회전 | D 우회전 | Space 정지 | Q 종료', flush=True)
    print('마지막 방향으로 계속 이동합니다. 멈추려면 Space를 누르세요.', flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], PUBLISH_PERIOD)
            if ready:
                key = sys.stdin.read(1).lower()
                if key == 'q' or key == '\x03':
                    break
                mapping = {'w': (LINEAR_SPEED, 0.0), 's': (-LINEAR_SPEED, 0.0),
                           'a': (0.0, ANGULAR_SPEED), 'd': (0.0, -ANGULAR_SPEED),
                           ' ': (0.0, 0.0)}
                if key in mapping:
                    command.linear.x, command.angular.z = mapping[key]
                    label = '정지' if key == ' ' else key.upper()
                    print(f'\r명령: {label}  v={command.linear.x:+.2f} m/s  ω={command.angular.z:+.2f} rad/s   ',
                          end='', flush=True)
            publisher.publish(command)
    finally:
        publisher.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print('\n정지', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
