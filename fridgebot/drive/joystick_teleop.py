import rclpy
from rclpy.executors import ExternalShutdownException

from fridgebot.drive.joystick_teleop_node import JoystickTeleopNode


# Run this launcher on the base computer after the gamepad driver has started
def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = JoystickTeleopNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as error:
        print(f'Joystick settings error: {error}')
        exit_code = 1
    finally:
        if node is not None:
            # A final zero is useful, but the robot timeout must also stop lost commands
            if node.context.ok():
                node.stop()
            node.destroy_node()
        rclpy.try_shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
