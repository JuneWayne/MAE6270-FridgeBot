import math
import time

from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy


# This node changes gamepad input into robot speed commands on the base computer
# The robot interface must change those speeds into left and right motor commands
class JoystickTeleopNode(Node):
    def __init__(self):
        super().__init__('joystick_teleop')

        # These example axis numbers must match the arrays from your own gamepad
        # The scales are full-stick speed requests in m/s and rad/s, not motor drive values
        defaults = {
            'linear_axis': 1,
            'angular_axis': 0,
            'enable_button': 0,
            'linear_scale': 0.10,
            'angular_scale': 0.30,
            'joy_timeout': 0.25,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.linear_axis = self.get_parameter('linear_axis').value
        self.angular_axis = self.get_parameter('angular_axis').value
        self.enable_button = self.get_parameter('enable_button').value
        self.linear_scale = self.get_parameter('linear_scale').value
        self.angular_scale = self.get_parameter('angular_scale').value
        self.joy_timeout = self.get_parameter('joy_timeout').value

        # Reject invalid settings before this node can send a moving command
        if min(self.linear_axis, self.angular_axis, self.enable_button) < 0:
            raise ValueError('Axis and button numbers must be zero or greater')
        if not all(math.isfinite(value) and value != 0.0 for value in (
                self.linear_scale, self.angular_scale)):
            raise ValueError('Speed scales must be finite and nonzero')
        if not math.isfinite(self.joy_timeout) or self.joy_timeout <= 0.0:
            raise ValueError('joy_timeout must be finite and greater than zero')

        # A new Twist has zero in all six fields, so sideways motion stays zero
        self.target = Twist()
        self.last_joy = None
        self.invalid_reported = False
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 1)

        # Keep only the latest input and accept either common publisher reliability setting
        input_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            Joy, '/joy', self.receive_joy, input_qos
        )

        # Use a steady clock so a paused simulation clock cannot hold a moving command
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.update, clock=self.steady_clock)
        self.get_logger().info(
            'Reading /joy and sending /cmd_vel at 20 Hz; hold the enable button to move'
        )

    def receive_joy(self, message):
        # The array positions can change between gamepad models, so check them first
        if (len(message.axes) <= max(self.linear_axis, self.angular_axis)
                or len(message.buttons) <= self.enable_button):
            self.reject_input('The /joy arrays do not contain the selected axes or button')
            return

        linear = message.axes[self.linear_axis]
        angular = message.axes[self.angular_axis]
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.reject_input('The selected /joy axes must contain finite numbers')
            return

        self.invalid_reported = False
        self.last_joy = time.monotonic()

        # The operator must keep this button pressed and sticky_buttons must stay false
        # Send zero immediately on release instead of waiting for the next timer tick
        if message.buttons[self.enable_button] != 1:
            self.stop()
            return

        # Limit each normalized input to its full-stick range before applying the scale
        # A negative scale reverses an axis when the gamepad direction needs correction
        self.target.linear.x = max(-1.0, min(1.0, linear)) * self.linear_scale
        self.target.angular.z = max(-1.0, min(1.0, angular)) * self.angular_scale

    def reject_input(self, reason):
        # Invalid input cancels the previous command and produces one warning per fault
        self.last_joy = None
        self.stop()
        if not self.invalid_reported:
            self.get_logger().warning(reason)
        self.invalid_reported = True

    def update(self):
        # Do not keep sending a moving target after the driver stops sending input
        # The robot node still needs its own timeout if the Wi-Fi connection fails
        if (self.last_joy is None
                or time.monotonic() - self.last_joy >= self.joy_timeout):
            if self.target.linear.x != 0.0 or self.target.angular.z != 0.0:
                self.get_logger().warning('Joystick input timeout; speed commands are zero')
            self.target = Twist()
            self.last_joy = None
        self.publisher.publish(self.target)

    def stop(self):
        # This stops the speed request but does not confirm that the wheels have stopped
        self.target = Twist()
        self.publisher.publish(self.target)
