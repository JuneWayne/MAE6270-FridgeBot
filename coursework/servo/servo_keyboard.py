"""Publish servo commands immediately on WASD keypresses."""

import os
import select
import sys
import termios
import tty

if __package__:
    from .servo_commands import MAX_ANGLE, MIN_ANGLE, STEP_DEGREES, target_for_key
else:
    from servo_commands import MAX_ANGLE, MIN_ANGLE, STEP_DEGREES, target_for_key

import rclpy
from rclpy.node import Node

from std_msgs.msg import String


def main(args=None):
    """Read single keys and restore terminal settings when exiting."""
    if not sys.stdin.isatty():
        print('Run servo_keyboard in an interactive Ubuntu terminal.')
        raise SystemExit(2)
    fd = sys.stdin.fileno()
    original_settings = termios.tcgetattr(fd)
    rclpy.init(args=args)
    node = Node('servo_keyboard')
    publisher = node.create_publisher(String, '/servo_command', 1)
    targets = {'U': 90, 'L': 90}
    print(f'W/S: up/down; A/D: left/right. {STEP_DEGREES} degrees per keypress.')
    print(f'No Enter needed. Command limits: {MIN_ANGLE}–{MAX_ANGLE} degrees.')
    print('X releases holding force (not power-off); Q exits this node only.')
    print('Targets start at 90, NOT measured positions. First key may cause a jump.')
    print('No movement command is sent automatically.', flush=True)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if not select.select([fd], [], [], 0.05)[0]:
                continue
            key = os.read(fd, 1).decode('ascii', errors='ignore').lower()
            if key in ('q', '\x04'):
                break
            target = target_for_key(key, targets)
            if key != 'x' and target is None:
                continue
            if publisher.get_subscription_count() == 0:
                print('No subscriber yet. Start servo_serial, then retry.', flush=True)
                continue
            if key == 'x':
                command = 'X'
            else:
                axis, angle = target
                if angle == targets[axis]:
                    print(f'{axis} is at its configured limit ({angle} degrees).', flush=True)
                    continue
                command = f'{axis} {angle}'
            publisher.publish(String(data=command))
            if target is not None:
                targets[target[0]] = target[1]
            print(f'Published: {command}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original_settings)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
