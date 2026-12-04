import math
import os
import pty
import select
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

# Allow this test file to run directly from the repository
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
import serial

from fridgebot.drive.motor_interface import MotorInterface
from fridgebot.drive.motor_settings import MotorSettings
from fridgebot.drive.motion_command import MotionCommand
from fridgebot.drive.week8_velocity_send import JoystickTeleopNode


# Test real serial bytes through a private terminal instead of motor hardware
class MotorInterfaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Keep the test topic separate from every live robot command topic
        rclpy.init(args=[
            '--ros-args', '--params-file',
            str(Path(__file__).resolve().parents[1] / 'config/week8_joystick.yaml'),
            '-r', '/cmd_vel:=/test_motor_interface/cmd_vel',
            '-r', '/joy:=/test_motor_interface/joy',
        ])

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.master, self.slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, self.slave)
        os.set_blocking(self.master, False)
        self.serial_buffer = bytearray()
        self.node = MotorInterface()
        self.addCleanup(self.node.destroy_node)
        self.addCleanup(self.node.close)
        port = os.ttyname(self.slave)
        self.node.set_parameters([Parameter('port', value=port)])
        # A simulated serial port has no Uno reset delay
        with patch('fridgebot.drive.motor_interface.time.sleep'):
            self.node.connect()
        self.assertEqual(self.read_line(), b'M 0 0\n')

    def read_line(self, timeout=1.0):
        deadline = time.monotonic() + timeout
        while True:
            if b'\n' in self.serial_buffer:
                line, _, remaining = self.serial_buffer.partition(b'\n')
                self.serial_buffer = bytearray(remaining)
                return bytes(line) + b'\n'
            remaining_time = deadline - time.monotonic()
            if remaining_time <= 0.0:
                return None
            readable, _, _ = select.select([self.master], [], [], remaining_time)
            if not readable:
                return None
            self.serial_buffer.extend(os.read(self.master, 4096))

    def command(self, linear, angular):
        message = Twist()
        message.linear.x = linear
        message.angular.z = angular
        return message

    def test_motion_and_motor_interface_use_six_inch_wheels(self):
        motion = MotionCommand()
        self.addCleanup(motion.destroy_node)
        self.assertAlmostEqual(self.node.wheel_radius, 0.0762)
        self.assertAlmostEqual(motion.wheel_radius, self.node.wheel_radius)
        self.assertAlmostEqual(motion.wheel_separation, self.node.wheel_separation)
        self.assertAlmostEqual(motion.speed, 0.07979645340118073)
        self.assertAlmostEqual(1.0 / motion.speed, 12.531885282826407)
        self.assertEqual(self.node.wheel_rpm_limit, 13.5)

    def test_straight_forward_and_reverse_use_six_inch_diameter(self):
        self.node.receive_command(self.command(0.025, 0.0))
        self.assertEqual(self.read_line(), b'M 8 7\n')
        self.node.receive_command(self.command(-0.025, 0.0))
        self.assertEqual(self.read_line(), b'M -8 -7\n')

    def test_rotation_uses_opposite_drive_directions(self):
        self.node.receive_command(self.command(0.0, 0.11))
        self.assertEqual(self.read_line(), b'M -7 7\n')
        self.node.receive_command(self.command(0.0, -0.11))
        self.assertEqual(self.read_line(), b'M 7 -7\n')

    def test_combined_motion_preserves_ratio_at_thirteen_point_five_rpm_limit(self):
        self.node.receive_command(self.command(0.5, 0.22))
        self.assertEqual(self.read_line(), b'M 29 33\n')
        self.node.receive_command(self.command(-0.5, -0.22))
        self.assertEqual(self.read_line(), b'M -29 -33\n')

        self.node.receive_command(self.command(0.025, 0.11))
        self.assertEqual(self.read_line(), b'M 0 14\n')

    def test_large_request_stays_within_drive_limit(self):
        self.node.receive_command(self.command(1.0, 0.0))
        self.assertEqual(self.read_line(), b'M 33 31\n')

    def test_zero_request_is_forwarded_immediately(self):
        self.node.receive_command(self.command(0.025, 0.0))
        self.assertEqual(self.read_line(), b'M 8 7\n')
        self.node.receive_command(Twist())
        self.assertEqual(self.read_line(), b'M 0 0\n')

    def test_invalid_and_overflowing_input_cancels_previous_drive(self):
        requests = [
            (math.nan, 0.0), (math.inf, 0.0), (-math.inf, 0.0),
            (0.0, math.nan), (0.0, math.inf), (1e308, 1e308),
        ]
        for linear, angular in requests:
            with self.subTest(linear=linear, angular=angular):
                self.node.receive_command(self.command(0.025, 0.0))
                self.assertEqual(self.read_line(), b'M 8 7\n')
                self.node.receive_command(self.command(linear, angular))
                self.assertEqual(self.read_line(), b'M 0 0\n')
                self.assertIsNone(self.node.last_command)

    def test_timeout_removes_previous_drive(self):
        self.node.receive_command(self.command(0.025, 0.0))
        self.assertEqual(self.read_line(), b'M 8 7\n')
        self.node.last_command -= MotorSettings.COMMAND_TIMEOUT_SECONDS + 0.01
        self.node.update()
        self.assertEqual(self.read_line(), b'M 0 0\n')
        self.assertIsNone(self.node.last_command)

    def test_incomplete_serial_write_is_reported(self):
        with patch.object(self.node.connection, 'write', return_value=1):
            with self.assertRaisesRegex(serial.SerialException, 'Incomplete serial write'):
                self.node.receive_command(self.command(0.025, 0.0))

    def test_close_sends_zero_and_can_be_repeated(self):
        self.node.receive_command(self.command(0.025, 0.0))
        self.assertEqual(self.read_line(), b'M 8 7\n')
        self.node.close()
        self.assertEqual(self.read_line(), b'M 0 0\n')
        self.assertIsNone(self.node.connection)
        self.node.close()

    def test_partial_arduino_reply_is_retained(self):
        with patch.object(self.node, 'get_logger') as get_logger:
            os.write(self.master, b'REA')
            deadline = time.monotonic() + 1.0
            while self.node.connection.in_waiting < 3:
                self.assertLess(time.monotonic(), deadline)
                time.sleep(0.001)
            self.node.read_replies()
            self.assertEqual(self.node.replies, b'REA')
            os.write(self.master, b'DY\nOK\n')
            deadline = time.monotonic() + 1.0
            while self.node.connection.in_waiting < 6:
                self.assertLess(time.monotonic(), deadline)
                time.sleep(0.001)
            self.node.read_replies()
            get_logger.return_value.info.assert_called_once_with('Arduino: READY')
            self.assertEqual(self.node.replies, b'')

    def test_ros_twist_reaches_serial_and_stops_after_input_loss(self):
        probe = Node('motor_interface_test_probe')
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        executor.add_node(probe)
        publisher = probe.create_publisher(Twist, '/cmd_vel', 1)
        try:
            deadline = time.monotonic() + 4.0
            while publisher.get_subscription_count() < 1:
                self.assertLess(time.monotonic(), deadline, 'ROS discovery timed out')
                executor.spin_once(timeout_sec=0.02)
            publisher.publish(self.command(0.025, 0.0))
            deadline = time.monotonic() + 2.0
            while True:
                self.assertLess(time.monotonic(), deadline, 'No serial movement command')
                executor.spin_once(timeout_sec=0.02)
                if self.read_line(timeout=0.001) == b'M 8 7\n':
                    break
            received_at = self.node.last_command
            deadline = received_at + 1.5
            while True:
                self.assertLess(time.monotonic(), deadline, 'No serial timeout stop')
                executor.spin_once(timeout_sec=0.02)
                if self.read_line(timeout=0.001) == b'M 0 0\n':
                    break
            self.assertGreaterEqual(
                time.monotonic() - received_at, MotorSettings.COMMAND_TIMEOUT_SECONDS
            )
            self.assertIsNone(self.node.last_command)
        finally:
            executor.remove_node(self.node)
            executor.remove_node(probe)
            executor.shutdown()
            probe.destroy_node()

    def test_real_joystick_messages_reach_serial_and_stop_on_release(self):
        joystick = JoystickTeleopNode()
        probe = Node('joystick_test_probe')
        executor = SingleThreadedExecutor()
        for node in (self.node, joystick, probe):
            executor.add_node(node)
        publisher = probe.create_publisher(Joy, '/joy', 1)
        try:
            self.assertEqual(joystick.linear_axis, 0)
            self.assertEqual(joystick.angular_axis, 1)
            self.assertAlmostEqual(joystick.linear_scale, 0.07979645340118073)
            deadline = time.monotonic() + 4
            while publisher.get_subscription_count() < 1 or joystick.publisher.get_subscription_count() < 1:
                self.assertLess(time.monotonic(), deadline, 'Joystick discovery timed out')
                executor.spin_once(timeout_sec=0.01)

            for axes, expected in (
                ([1.0, 0.0], b'M 24 23\n'),
                ([-1.0, 0.0], b'M -24 -23\n'),
                ([0.0, 1.0], b'M -24 23\n'),
                ([0.0, 0.0], b'M 0 0\n'),
            ):
                message = Joy(axes=axes)
                deadline = time.monotonic() + 2
                while True:
                    self.assertLess(time.monotonic(), deadline, f'No serial output {expected!r}')
                    publisher.publish(message)
                    executor.spin_once(timeout_sec=0.01)
                    if self.read_line(timeout=0.001) == expected:
                        break
        finally:
            for node in (self.node, joystick, probe):
                executor.remove_node(node)
            executor.shutdown()
            joystick.destroy_node()
            probe.destroy_node()


if __name__ == '__main__':
    unittest.main(verbosity=2)
