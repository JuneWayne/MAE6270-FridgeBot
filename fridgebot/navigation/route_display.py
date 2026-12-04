from copy import deepcopy
from math import hypot

from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class RouteDisplay:
    def __init__(self, node):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = node.create_publisher(MarkerArray, '/route/display', qos)
        self.outbound = []
        self.inbound = []

    def marker(self, name, index, kind, color):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns, marker.id, marker.type = name, index, kind
        marker.pose.orientation.w = 1.0
        marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
        return marker

    def publish(self, poses, robot, returning, status):
        blue = (0.0, 0.35, 0.85)
        red = (0.85, 0.12, 0.05)
        dark = (0.13, 0.08, 0.28)
        points = self.inbound if returning else self.outbound
        point = robot.position
        if not points or hypot(point.x - points[-1].x, point.y - points[-1].y) >= 0.035:
            points.append(Point(x=point.x, y=point.y, z=0.04))
        markers = []
        for index, path in enumerate((self.outbound, self.inbound)):
            if len(path) >= 2:
                line = self.marker('trajectory', index, Marker.LINE_STRIP, (blue, red)[index])
                line.scale.x = 0.045
                line.points = path
                markers.append(line)
        for index, pose in enumerate(poses):
            x, y = pose.position.x, pose.position.y
            dot = self.marker('waypoints', index, Marker.SPHERE, dark)
            dot.pose.position = Point(x=x, y=y, z=0.06)
            dot.scale.x = dot.scale.y = dot.scale.z = 0.13
            label = self.marker('names', index, Marker.TEXT_VIEW_FACING, dark)
            label.text = f'W{index}' if index else 'Home'
            label.pose.position = Point(x=x, y=y + 0.21, z=0.15)
            label.scale.z = 0.22
            markers.extend((dot, label))

        arrow = self.marker('robot', 0, Marker.ARROW, (0.05, 0.6, 0.15))
        arrow.pose = deepcopy(robot)
        arrow.pose.position.z = 0.10
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.32, 0.12, 0.12
        markers.append(arrow)
        caption = self.marker('mission', 0, Marker.TEXT_VIEW_FACING, dark)
        caption.pose.position = Point(x=point.x, y=point.y - 0.31, z=0.15)
        caption.scale.z = 0.17
        caption.text = status
        markers.append(caption)
        self.publisher.publish(MarkerArray(markers=markers))
