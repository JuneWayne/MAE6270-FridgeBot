import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger


# The docking program stays a separate process, so a crash or Ctrl+C there cannot take Nav2 down
DOCK_SCRIPT = Path(__file__).resolve().parents[2] / 'coursework' / 'week11_hw' / 'camera_dock_v2.py'
CAMERA_PARAMETERS = '/camera/camera/set_parameters'
# The docking program keeps its unfinished moves here until it is back at the start pose
MOVES_FILE = Path.home() / '.fridgebot_dock_moves.json'


# This node joins waypoint navigation to docking: one service call docks at the board,
# backs out to the last waypoint, then asks waypoint_mission to drive the route home
class DockMission(Node):
    def __init__(self):
        super().__init__('dock_mission')
        self.declare_parameter('gap', 0.10)
        self.declare_parameter('pause', 3.0)
        self.declare_parameter('auto_return', True)
        self.process = None
        self.undoing = False
        self.auto_return_blocked = False
        self.stage = 'idle'
        self.stage_time = 0.0
        self.last_motion = -1e9
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/route/dock_status', latched)
        self.create_subscription(Twist, '/cmd_vel', self.watch_motion, 10)
        self.create_service(Trigger, '/route/dock_and_return', self.start)
        self.create_service(Trigger, '/route/dock_cancel', self.cancel)
        self.create_service(Trigger, '/route/dock_undo', self.undo)
        self.camera = self.create_client(SetParameters, CAMERA_PARAMETERS)
        self.route_return = self.create_client(Trigger, '/route/return')
        self.create_timer(0.1, self.update)
        self.report('Idle: call /route/dock_and_return at the last waypoint')

    def report(self, text):
        self.get_logger().info(text)
        self.status.publish(String(data=text))

    def watch_motion(self, msg):
        # Any non-zero command means Nav2, the joystick or docking is driving the robot
        if msg.linear.x != 0.0 or msg.angular.z != 0.0:
            self.last_motion = time.monotonic()

    def start(self, request, response):
        if self.stage != 'idle':
            response.message = f'Docking is already running ({self.stage})'
            return response
        if time.monotonic() - self.last_motion < 2.0:
            response.message = 'The robot is still moving: wait until the Nav2 goal finishes'
            return response
        if not DOCK_SCRIPT.exists():
            response.message = f'Docking program not found: {DOCK_SCRIPT}'
            return response
        if MOVES_FILE.exists():
            response.message = 'A stopped docking run is still recorded: call /route/dock_undo first'
            return response
        # Let auto white balance settle on this far view, then lock it, because a board that
        # fills the image at close range makes auto white balance wash the brown out
        self.set_white_balance(True)
        self.enter('white balance')
        response.success = True
        response.message = 'Docking started: watch /route/dock_status'
        return response

    def cancel(self, request, response):
        if self.process is None or self.process.poll() is not None:
            self.enter('idle')
            response.message = 'Nothing to cancel'
            return response
        # SIGINT lets the docking program send zero velocity before it exits
        self.process.send_signal(signal.SIGINT)
        self.auto_return_blocked = True
        response.success = True
        response.message = 'Docking cancelled; the robot stops where it is'
        return response

    def undo(self, request, response):
        if self.stage != 'idle':
            response.message = f'Docking is still running ({self.stage}): call /route/dock_cancel first'
            return response
        if not MOVES_FILE.exists():
            response.message = 'Nothing to undo: no docking moves are recorded'
            return response
        # The base PC has no shell on the robot, so this replaces running --undock by hand
        self.launch(['--undock'], 'Backing out: reversing the recorded docking moves')
        self.undoing = True
        response.success = True
        response.message = 'Back-out started: watch /route/dock_status'
        return response

    def enter(self, stage):
        self.stage = stage
        self.stage_time = time.monotonic()

    def set_white_balance(self, automatic):
        if not self.camera.service_is_ready():
            self.report('Camera parameters unavailable; white balance left as it is')
            return
        value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=automatic)
        request = SetParameters.Request(
            parameters=[Parameter(name='rgb_camera.enable_auto_white_balance', value=value)]
        )
        self.camera.call_async(request)

    def update(self):
        waited = time.monotonic() - self.stage_time
        if self.stage == 'white balance' and waited > 2.0:
            self.set_white_balance(False)
            self.enter('locking')
        elif self.stage == 'locking' and waited > 0.5:
            gap = float(self.get_parameter('gap').value)
            pause = float(self.get_parameter('pause').value)
            self.launch(['--drive', '--gap', f'{gap:.3f}', '--pause', f'{pause:.1f}'],
                        f'Docking: gap {gap:.2f} m, pause {pause:.0f} s')
        elif self.stage == 'docking' and self.process.poll() is not None:
            self.finish(self.process.returncode)

    def launch(self, arguments, description):
        command = [sys.executable, '-u', str(DOCK_SCRIPT), *arguments]
        self.auto_return_blocked = False
        self.undoing = False
        self.process = subprocess.Popen(
            command, cwd=DOCK_SCRIPT.parent, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, start_new_session=True
        )
        # Forward every docking line to the status topic as it is printed
        threading.Thread(target=self.forward, args=(self.process,), daemon=True).start()
        self.enter('docking')
        self.report(description)

    def forward(self, process):
        for line in process.stdout:
            line = line.strip()
            if line:
                self.report(line)

    def finish(self, code):
        self.enter('idle')
        if code != 0:
            self.report(f'Docking stopped (exit code {code}): the robot holds its position; '
                        'see the message above. Call /route/dock_undo to back out')
            return
        # After a failed run the operator decides on the return, so a back-out stops here
        if self.undoing:
            self.report('Backed out to the last waypoint; call /route/return to drive home')
            return
        if self.auto_return_blocked or not self.get_parameter('auto_return').value:
            self.report('Docked and backed out to the last waypoint; return not started')
            return
        if not self.route_return.service_is_ready():
            self.report('Docked and backed out, but /route/return is unavailable '
                        '(is waypoint_mission running?)')
            return
        self.report('Docked and backed out to the last waypoint; starting the route return')
        future = self.route_return.call_async(Trigger.Request())
        future.add_done_callback(self.returned)

    def returned(self, future):
        try:
            reply = future.result()
        except Exception as error:
            self.report(f'/route/return failed: {error}')
            return
        state = 'started' if reply.success else 'refused'
        self.report(f'Route return {state}: {reply.message}')

    def shutdown(self):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self.process.kill()


def main():
    rclpy.init()
    mission = DockMission()
    try:
        rclpy.spin(mission)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        mission.shutdown()
        mission.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
