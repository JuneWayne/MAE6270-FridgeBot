from copy import deepcopy
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose, PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .route_display import RouteDisplay

# Inside 0.5 m MPPI stops preferring forward motion (threshold_to_consider), so a return goal
# that close to the robot made it drive back and forth; such a waypoint is skipped
SKIP_RADIUS = 0.5


class WaypointMission(Node):
    def __init__(self):
        super().__init__('waypoint_mission')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.display = RouteDisplay(self)
        self.poses = []
        self.return_index = None
        self.busy = False
        self.at_destination = False
        self.robot = None
        self.status = 'Waiting for map'
        self.create_subscription(PoseStamped, '/route/waypoint', self.click, 10)
        self.create_service(Trigger, '/route/return', self.start_return)
        self.create_timer(0.2, self.sample)

    def sample(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        if (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds > 2_000_000_000:
            return
        robot = Pose()
        robot.position.x = tf.transform.translation.x
        robot.position.y = tf.transform.translation.y
        robot.orientation = tf.transform.rotation
        self.robot = robot
        if not self.poses:
            self.poses.append(robot)
            self.status = 'Ready'
            self.get_logger().info(f'Home recorded at ({robot.position.x:.3f}, {robot.position.y:.3f})')
        self.display.publish(self.poses, robot, self.return_index is not None, self.status)

    def click(self, msg):
        if self.busy or self.return_index is not None:
            self.get_logger().warning('Wait for the active leg or the return to finish')
            return
        if msg.header.frame_id != 'map' or not self.poses or not self.nav.server_is_ready():
            self.get_logger().warning('Wait for Home and active Nav2 before selecting a map goal')
            return
        self.at_destination = False
        self.send(msg.pose, f'Outbound W{len(self.poses)}')

    def start_return(self, request, response):
        if self.busy or not self.nav.server_is_ready():
            response.message = 'Wait for the current goal and active Nav2'
            return response
        if self.return_index is None:
            if not self.at_destination:
                response.message = 'Reach the destination before starting the return'
                return response
            # The robot already reached the last waypoint
            self.return_index = len(self.poses) - 2
        if self.return_index < 0:
            response.message = 'Return complete'
            return response
        response.success = self.send_return_leg()
        response.message = 'Autonomous return started' if response.success else 'Nav2 is unavailable'
        return response

    def send_return_leg(self):
        while self.return_index > 0 and self.distance(self.poses[self.return_index]) < SKIP_RADIUS:
            self.get_logger().info(f'Skipping W{self.return_index}: robot is within {SKIP_RADIUS} m')
            self.return_index -= 1
        target = f'W{self.return_index}' if self.return_index else 'Home'
        return self.send(self.facing_robot_path(self.poses[self.return_index]), f'Return to {target}')

    def distance(self, pose):
        if self.robot is None:
            return math.inf
        return math.hypot(pose.position.x - self.robot.position.x,
                          pose.position.y - self.robot.position.y)

    def facing_robot_path(self, pose):
        # Outbound headings point the wrong way on the return, so face the direction of travel
        goal = deepcopy(pose)
        if self.robot is None or self.distance(pose) < 1e-3:
            return goal
        yaw = math.atan2(pose.position.y - self.robot.position.y,
                         pose.position.x - self.robot.position.x)
        goal.orientation.x = 0.0
        goal.orientation.y = 0.0
        goal.orientation.z = math.sin(yaw / 2)
        goal.orientation.w = math.cos(yaw / 2)
        return goal

    def send(self, pose, label):
        self.busy = True
        self.status = label
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = deepcopy(pose)
        self.get_logger().info(f'{label} at ({pose.position.x:.3f}, {pose.position.y:.3f})')
        try:
            future = self.nav.send_goal_async(goal)
        except RuntimeError as error:
            self.stop_leg(str(error))
            return False
        future.add_done_callback(lambda reply: self.accepted(reply, pose))
        return True

    def accepted(self, future, pose):
        try:
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(lambda reply: self.finished(reply, pose))
                return
        except Exception as error:
            self.get_logger().error(str(error))
        self.stop_leg('Goal rejected or unavailable')

    def finished(self, future, pose):
        try:
            result = future.result()
        except Exception as error:
            self.stop_leg(str(error))
            return
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.stop_leg(f'Goal ended with status {result.status}')
            return
        self.busy = False
        self.get_logger().info(f'{self.status} succeeded')
        if self.return_index is None:
            self.poses.append(pose)
            self.at_destination = True
            self.status = f'W{len(self.poses) - 1} reached'
            return
        self.return_index -= 1
        if self.return_index >= 0:
            self.send_return_leg()
        else:
            # Keep Home and clear the old route, so the next map goal starts a new mission
            self.poses = self.poses[:1]
            self.return_index = None
            self.at_destination = False
            self.status = 'Home reached'
            self.get_logger().info(self.status)

    def stop_leg(self, reason):
        self.busy = False
        self.status = 'Leg stopped'
        self.get_logger().warning(reason)


if __name__ == '__main__':
    rclpy.init()
    mission = WaypointMission()
    try:
        rclpy.spin(mission)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        mission.destroy_node()
        rclpy.try_shutdown()
