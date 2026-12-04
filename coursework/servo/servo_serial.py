"""Forward /servo_command strings to the existing Week 4 Arduino firmware.

Week 4 Arduino protocol: U <0..180>, L <0..180>, or X.
Arduino firmware must already implement this protocol at 115200 baud.
No startup movement command is sent. Angles are targets, not feedback.
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial


# Support both ros2 run py_pubsub ... and python3 servo_serial.py.
if __package__:
    from .servo_commands import normalize_command
else:
    from servo_commands import normalize_command


class ServoSerial(Node):
    def __init__(self):
        super().__init__('servo_serial')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.port = self.get_parameter('port').value
        self.connection = None
        self.replies = bytearray()

    def connect(self):
        self.connection = serial.Serial(
            self.port, 115200, timeout=0, write_timeout=1, exclusive=True)
        time.sleep(2)  # Opening the port normally resets an Arduino Uno.
        self.create_subscription(String, '/servo_command', self.send, 1)
        self.create_timer(0.1, self.read_replies)
        self.get_logger().info(f'Ready on {self.port}; waiting for commands.')

    def send(self, message):
        try:
            command = normalize_command(message.data)
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        data = (command + '\n').encode('ascii')
        if self.connection.write(data) != len(data):
            raise serial.SerialException('Incomplete serial write')
        self.get_logger().info(f'Sent: {command}')

    def read_replies(self):
        # Keep partial lines until the Arduino sends their ending newline.
        self.replies.extend(self.connection.read(
            min(self.connection.in_waiting, 1024)))
        while b'\n' in self.replies:
            line, _, rest = self.replies.partition(b'\n')
            self.replies = bytearray(rest)
            reply = line.decode('ascii', errors='replace').strip()
            if reply:
                self.get_logger().info(f'Arduino: {reply}')
        if len(self.replies) > 4096:
            self.replies.clear()
            self.get_logger().warning('Discarded oversized Arduino reply.')


def main(args=None):
    rclpy.init(args=args)
    node = ServoSerial()
    try:
        node.connect()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as error:
        node.get_logger().error(f'Serial failed: {error}')
        raise SystemExit(1)
    finally:
        if node.connection is not None:
            node.connection.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
