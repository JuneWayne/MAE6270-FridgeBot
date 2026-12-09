"""Find the hanging panel, align, dock about 10 cm away, then return to the start pose.

Builds on the team's camera_dock.py: the same /cmd_vel and /odom safety checks,
fresh-frame checks, odometry-measured final leg and --preview / --drive modes.
What changed:

* The panel is found by its brown face in the colour image, so it no longer has
  to sit at the image centre. Depth points inside the brown region give a plane
  fit: distance, sideways offset and the angle of the panel face.
* Only part of the face needs to be visible, so the camera tracks it to about
  0.40 m instead of losing it when an edge leaves the frame.
* If the panel is out of view (up to about 60 degrees to either side), the robot
  turns in steps to search for it.
* Every motion is a pure turn or straight drive measured on /odom and saved to
  MOVES_PATH as it finishes. After docking, the robot replays the moves in
  reverse to its starting position and heading. --undock finishes an
  interrupted return.

Modes:
  --preview      Stationary check: measure the panel and print the plan (default)
  --drive        Search, align, dock, pause, return to the start pose
  --undock       Reverse whatever moves are still recorded
  --image FILE   Offline check of the brown colour mask on a saved photo
"""

import argparse
import json
import math
import os
import time

import numpy as np


CAMERA = "/camera/camera"
FRESH_SECONDS = 0.40

# Brown panel face on the D435i colour image (tuned on the lab frame, 2026-12-08)
# Auto white balance moves the face from about H 20 S 230 to H 15 S 120 between runs,
# so the range covers both; the darker bench edge is removed by the STRIP_PX opening
BROWN_LOW = (8, 80, 65)
BROWN_HIGH = (27, 255, 230)
MIN_AREA = 1500          # pixels; the face is about 19,000 px at 2 m
MIN_FILL = 0.60          # region area / bounding box area
STRIP_PX = 41            # brown strips thinner than this many rows are ignored

# Panel dimensions and tolerances
EXPECTED_WIDTH = 0.420   # brown face width, metres
WIDTH_TOLERANCE = 0.10
PLANE_BAND = 0.02        # face pixels must lie this close to the fitted face plane
EDGE_MARGIN = 30         # pixels; a face edge this close to the image side is not used

# Camera mount relative to the turning centre (midpoint of the drive wheels), calibrated on the
# robot 2026-12-08: a straight backward drive gave the yaw, turns in place gave the offset.
# The week 11 README value of 0.14 m left put the robot about 9 cm left of the panel centre
CAM_X = 0.30             # forward
CAM_Y = 0.05             # left
CAM_YAW = math.radians(1.6)   # camera points this much left of straight ahead
# Bumper-to-panel gap = camera depth + BUMPER_OFFSET (team calibration 1.79832 - 1.770)
BUMPER_OFFSET = 0.028

# Docking plan
TARGET_GAP = 0.10        # final bumper-to-panel gap, metres
STANDOFF = 0.90          # square-up point straight out from the panel centre
# Camera depth where vision stops and odometry finishes. Closer than about 0.50 m the 0.41 m
# board touches the image border, and the one-edge estimate there reads 2-4 cm off the
# two-edge one, which sent the robot back and forth; legs also overshoot by up to 5 cm
AIM_DEPTH = 0.55
MAX_LEG = 0.60           # longest approach leg before measuring again
SQUARE_ANGLE = math.radians(4)
SQUARE_OFFSET = 0.04     # metres off the panel centre line
# The frame legs beside the board leave about 10 cm per side, so the blind final leg
# starts only when the robot is on the centre line and square to the face
# The one-edge estimate near the hand-off reads about 2 cm off the two-edge estimate further out,
# so 3 cm still leaves 6 cm or more to each frame leg
LINE_TOLERANCE = 0.03
# Turns under TURN_LEAD cannot be made, so allow 4 deg; that drifts 2 cm over the final leg
FACE_TOLERANCE = math.radians(4)
BACKUP = 0.25            # back away this far to correct sideways when too close
MAX_TRIES = 6
SEARCH_STEP = math.radians(20)
SEARCH_LIMIT = math.radians(60)

# Motion (the motor minimum drive makes the robot move faster than requested)
DRIVE_SPEED = 0.06
TURN_SPEED = 0.60
DRIVE_LEAD = 0.015       # stop early; the robot coasts about 1.5 cm after a zero command
TURN_LEAD = math.radians(3)
TURN_TOLERANCE = math.radians(1.5)
# A move that reverses the last one must swing the casters round first, and at the
# normal speed the robot can sit still for about 2 s, so push harder until it breaks free
BOOST_EVERY = 0.5        # seconds without motion before each step up
TURN_BOOST = 0.15        # rad/s added per step
# Harder pushes made the robot snap round 10 deg in 0.1 s, and ICP lost track (ratio 0.22)
TURN_MAX = 0.9
DRIVE_BOOST = 0.05       # m/s added per step; below about 0.16 the motor minimum drive rules
DRIVE_MAX = 0.25
STALL_SECONDS = 3.0      # give up after this long without motion, even at full boost
ODOM_MAX_AGE = 0.50     # pause motion if /odom is older than this
ODOM_WAIT = 3.0         # give up if /odom stays stale this long

MOVES_PATH = os.path.expanduser("~/.fridgebot_dock_moves.json")


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# ---------------------------------------------------------------- vision ---

def brown_region(bgr):
    """Largest brown region: mask, bounding box and whether it touches the image sides."""
    import cv2

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, BROWN_LOW, BROWN_HIGH)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    # Cut thin horizontal brown strips (desk and bench edges) away from the panel face:
    # anything shorter than STRIP_PX rows disappears; the face is far taller
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((STRIP_PX, 1), np.uint8))

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count < 2:
        raise ValueError("No brown panel face in view")

    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, w, h, area = stats[best]
    if area < MIN_AREA:
        raise ValueError(f"Brown region too small ({area} px)")
    if area / float(w * h) < MIN_FILL:
        raise ValueError("Brown region is not panel-shaped")

    # Which image sides cut the face off: (left, right)
    clipped = (bool(x <= 1), bool(x + w >= mask.shape[1] - 1))
    return (labels == best).astype(np.uint8) * 255, (x, y, w, h), clipped


def panel(bgr, depth, fx_matrix):
    """Panel centre and face normal in the colour optical frame, from one frame pair."""
    import cv2

    region, _, _ = brown_region(bgr)
    inner = cv2.erode(region, np.ones((9, 9), np.uint8))
    valid = (inner > 0) & np.isfinite(depth) & (depth > 0)
    vv, uu = np.nonzero(valid)
    if len(uu) < 150:
        raise ValueError("Not enough valid depth on the brown face")

    rays = np.column_stack((uu, vv, np.ones(len(uu)))) @ np.linalg.inv(fx_matrix).T
    every = rays * depth[vv, uu].astype(float)[:, None]
    # Drop brown pixels well behind or in front of the face (desk edges, background)
    near = np.abs(every[:, 2] - np.median(every[:, 2])) < 0.20
    every, uu = every[near], uu[near]
    if len(every) < 150:
        raise ValueError("Not enough depth points on the panel face")

    # Trimmed plane fit on a sample (same method as box_pose_rgbd.py)
    points = every[::max(1, len(every)//2000)]
    for _ in range(3):
        mean = points.mean(axis=0)
        normal = np.linalg.svd(points-mean, full_matrices=False)[2][-1]
        error = np.abs((points-mean) @ normal)
        keep = error < max(0.008, 3.0*float(np.median(error)))
        if np.count_nonzero(keep) < 100:
            raise ValueError("Panel plane is unstable")
        points = points[keep]

    mean = points.mean(axis=0)
    normal = np.linalg.svd(points-mean, full_matrices=False)[2][-1]
    if normal @ mean < 0:
        normal = -normal   # points away from the camera, into the panel

    # Every face pixel that lies on that plane; a brown shelf edge only 6 cm behind the board
    # drops out here, so it can no longer make the face look cut off at the image side
    on = np.abs((every-mean) @ normal) < PLANE_BAND
    if np.count_nonzero(on) < 150:
        raise ValueError("Not enough depth points on the panel face")
    every, uu = every[on], uu[on]
    # Room between each face edge and its image side; the 9 x 9 erosion leaves about 4 px on a side
    # that cuts the face off
    room = (int(uu.min()), int(depth.shape[1]-1-uu.max()))
    clipped = min(room) <= EDGE_MARGIN

    # Width along the face itself, so an angled panel still measures 0.42 m
    across = np.cross([0.0, 1.0, 0.0], normal)
    across /= np.linalg.norm(across)
    spread = every @ across
    # Put back the 4.5 px that the erosion took off each edge
    pad = 4.5*float(np.median(every[:, 2]))/fx_matrix[0, 0]
    low = float(np.percentile(spread, 0.5)) - pad
    high = float(np.percentile(spread, 99.5)) + pad
    width = high - low
    if not clipped and abs(width-EXPECTED_WIDTH) > WIDTH_TOLERANCE:
        raise ValueError(f"Face width {width:.2f} m does not match the panel")

    # The centroid of a cut-off face lies toward the visible side, which pulled the robot off
    # centre, so use the edges: both when both are clear of the image sides, otherwise the edge
    # with more room plus half the known width (near the hand-off the right edge sits on the
    # border, and switching between cases there moved the centre by 3 cm)
    if max(room) <= 8:
        raise ValueError("Panel fills the image width; centre unknown")
    if not clipped:
        middle = (low + high)/2
    elif room[0] >= room[1]:
        middle = low + EXPECTED_WIDTH/2
    else:
        middle = high - EXPECTED_WIDTH/2
    center = mean + (middle - float(mean @ across))*across

    return center, normal, width, clipped


def to_base(center, normal):
    """Panel centre and outward normal in base_link (x forward, y left)."""
    # Camera forward and left, turned by the camera yaw into the robot's directions
    turn = np.array([[math.cos(CAM_YAW), -math.sin(CAM_YAW)],
                     [math.sin(CAM_YAW), math.cos(CAM_YAW)]])
    ahead = turn @ np.array([center[2], -center[0]])
    bx, by = CAM_X + ahead[0], CAM_Y + ahead[1]
    out = turn @ np.array([-normal[2], normal[0]])   # panel normal pointing back at the robot
    out /= np.linalg.norm(out)
    return {
        "depth": float(center[2]),
        "bx": float(bx),
        "by": float(by),
        "out": out,
        "bearing": math.atan2(by, bx),                # turn that points at the panel
        "facing": math.atan2(-out[1], -out[0]),       # turn that faces the panel square-on
        "off_line": abs(out[1]*bx - out[0]*by),       # distance from the panel centre line
    }


def describe(m):
    print(
        f"Panel at camera depth {m['depth']:.3f} m (bumper gap "
        f"{m['depth']+BUMPER_OFFSET:.3f} m), {m['by']:+.3f} m left, "
        f"bearing {math.degrees(m['bearing']):+.1f} deg, face turned "
        f"{math.degrees(m['facing']):+.1f} deg, {m['off_line']:.3f} m off its centre line, "
        f"width {m['width']:.2f} m",
        flush=True
    )


# ------------------------------------------------------------------- ROS ---

class Robot:
    def __init__(self, drive):
        import rclpy
        from cv_bridge import CvBridge
        from geometry_msgs.msg import Twist
        from message_filters import ApproximateTimeSynchronizer, Subscriber
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import CameraInfo, Image

        # Ctrl+C or a cancel from dock_mission must leave ROS up, so close() can still send zero velocity
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.rclpy, self.Twist = rclpy, Twist
        self.node = rclpy.create_node("camera_panel_dock")
        self.bridge = CvBridge()
        self.info = None
        self.pair = None
        self.odom = None
        self.odom_lost = -1e9
        self.pub = (
            self.node.create_publisher(Twist, "/cmd_vel", 1)
            if drive else None
        )
        # Nav2 keeps an idle /cmd_vel publisher, so watch what is actually sent instead of
        # counting publishers; our own messages come back here too and are matched to self.sent
        self.sent = []
        self.foreign_at = -1e9
        if drive:
            self.node.create_subscription(Twist, "/cmd_vel", self.receive_command, 10)

        qos = qos_profile_sensor_data
        self.node.create_subscription(
            CameraInfo, CAMERA+"/color/camera_info",
            lambda msg: setattr(self, "info", msg), qos
        )
        self.node.create_subscription(Odometry, "/odom", self.receive_odometry, qos)
        color = Subscriber(self.node, Image, CAMERA+"/color/image_raw", qos_profile=qos)
        depth = Subscriber(
            self.node, Image, CAMERA+"/aligned_depth_to_color/image_raw", qos_profile=qos
        )
        self.sync = ApproximateTimeSynchronizer([color, depth], queue_size=10, slop=0.05)
        self.sync.registerCallback(lambda c, d: setattr(self, "pair", (c, d)))

    def receive_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not (0.99 <= norm <= 1.01 and math.isfinite(p.x) and math.isfinite(p.y)):
            self.odom_lost = time.monotonic()   # ICP publishes a null pose when lost
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.odom = (time.monotonic(), p.x, p.y, yaw)

    def receive_command(self, msg):
        value = (msg.linear.x, msg.angular.z)
        if value == (0.0, 0.0):
            return
        now = time.monotonic()
        self.sent = [s for s in self.sent if now - s[0] < 1.0]
        if not any(s[1:] == value for s in self.sent):
            self.foreign_at = now

    def foreign_motion(self):
        """True if another node sent a motion command in the last second."""
        return time.monotonic() - self.foreign_at < 1.0

    def spin(self, seconds=0.02):
        self.rclpy.spin_once(self.node, timeout_sec=seconds)

    def pose(self):
        """Latest /odom pose; holds the robot still while waiting out a short gap."""
        # The first message can take several seconds to arrive while DDS discovery finishes
        end = time.monotonic() + (ODOM_WAIT if self.odom is not None else 10.0)
        while self.odom is None or time.monotonic()-self.odom[0] > ODOM_MAX_AGE:
            if self.pub is not None:
                self.command()
            if time.monotonic() > end:
                lost = time.monotonic()-self.odom_lost < ODOM_WAIT+1
                raise ValueError(
                    "ICP odometry lost track; robot stopped" if lost else
                    f"/odom stale for {ODOM_WAIT:.0f} s; robot stopped"
                )
            self.spin(0.05)
        return self.odom[1:]

    def command(self, linear=0.0, angular=0.0):
        msg = self.Twist()
        msg.linear.x, msg.angular.z = float(linear), float(angular)
        if (msg.linear.x, msg.angular.z) != (0.0, 0.0):
            self.sent.append((time.monotonic(), msg.linear.x, msg.angular.z))
        self.pub.publish(msg)

    def stop(self, settle=0.6):
        end = time.monotonic()+settle
        while time.monotonic() < end:
            self.command()
            self.spin(0.05)

    def check_control(self):
        self.stop(0.2)   # fresh /odom and zero velocity before every move
        # Discovery of the motor subscriber can take several seconds when the CPU is busy
        end = time.monotonic()+10.0
        while not any(
            info.node_name == "motor_interface"
            for info in self.node.get_subscriptions_info_by_topic("/cmd_vel")
        ):
            if time.monotonic() > end:
                raise ValueError("motor_interface is not subscribed to /cmd_vel")
            self.command()
            self.spin(0.05)
        if self.foreign_motion():
            raise ValueError("Another node is sending motion on /cmd_vel "
                             "(wait for the Nav2 goal to finish, stop the joystick)")
    # ------------------------------------------------------------ vision ---

    def measure(self, frames=8, timeout=4.0):
        """Median of several fresh frames, in base_link; raises ValueError if not found."""
        results, reason = [], "No camera frames (is align_depth enabled?)"
        end = time.monotonic()+timeout
        while len(results) < frames and time.monotonic() < end:
            self.spin(0.05)
            if self.info is None or self.pair is None:
                continue
            color_msg, depth_msg = self.pair
            self.pair = None

            stamp = depth_msg.header.stamp.sec + depth_msg.header.stamp.nanosec*1e-9
            age = self.node.get_clock().now().nanoseconds*1e-9 - stamp
            if not -0.05 <= age <= FRESH_SECONDS:
                reason = "Depth timestamps are stale"
                continue
            if depth_msg.encoding not in ("16UC1", "32FC1"):
                raise ValueError("Unsupported depth encoding "+depth_msg.encoding)
            if (
                (depth_msg.width, depth_msg.height) != (self.info.width, self.info.height)
                or depth_msg.header.frame_id != self.info.header.frame_id
            ):
                raise ValueError("Aligned depth and color calibration do not match")

            bgr = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg).astype(np.float32)
            if depth_msg.encoding == "16UC1":
                depth *= 0.001
            matrix = np.asarray(self.info.k, dtype=float).reshape(3, 3)
            self.last_frame = bgr
            try:
                results.append(panel(bgr, depth, matrix))
            except ValueError as error:
                reason = str(error)
                self.last_failed = bgr

        if len(results) < max(3, frames//2):
            if getattr(self, "last_failed", None) is not None:
                import cv2
                path = os.path.expanduser("~/dock_fail.png")
                cv2.imwrite(path, self.last_failed)
                reason += f" (camera view saved to {path})"
            raise ValueError(reason)
        center = np.median([r[0] for r in results], axis=0)
        normal = np.median([r[1] for r in results], axis=0)
        normal /= np.linalg.norm(normal)
        m = to_base(center, normal)
        m["width"] = float(np.median([r[2] for r in results]))
        return m

    # ------------------------------------------------------------ motion ---

    def turned(self, yaw0):
        return wrap(self.pose()[2]-yaw0)

    def travelled(self, x0, y0, yaw0):
        x, y, _ = self.pose()
        dx, dy = x-x0, y-y0
        return (dx*math.cos(yaw0) + dy*math.sin(yaw0),
                dy*math.cos(yaw0) - dx*math.sin(yaw0))

    def fail(self, message, measure):
        """Stop, then raise with the motion already made, so the caller can still record it."""
        self.stop()
        error = ValueError(message)
        error.done = measure()
        raise error

    def rotate(self, angle):
        """Turn in place (rad, + left). Returns the turn measured on /odom."""
        # A turn inside TURN_LEAD never starts, so skip it instead of four idle tries
        if abs(angle) <= max(TURN_TOLERANCE, TURN_LEAD):
            return 0.0
        self.check_control()
        yaw0 = self.pose()[2]
        for _ in range(4):
            begin = last_change = time.monotonic()
            last_turn = self.turned(yaw0)
            sign = math.copysign(1.0, angle-last_turn)
            while sign*(angle-self.turned(yaw0)) > TURN_LEAD:
                self.spin()
                now, current = time.monotonic(), self.turned(yaw0)
                if abs(current-last_turn) > math.radians(0.5):
                    last_change, last_turn = now, current
                if self.foreign_motion():
                    self.fail("Turn stopped: another node sent motion on /cmd_vel",
                              lambda: self.turned(yaw0))
                if now-last_change > STALL_SECONDS:
                    self.fail("Turn stopped: no measured rotation", lambda: self.turned(yaw0))
                if now-begin > 20:
                    self.fail("Turn timed out", lambda: self.turned(yaw0))
                # Back to the normal speed as soon as /odom shows the robot turning
                steps = int((now-last_change)/BOOST_EVERY)
                self.command(angular=sign*min(TURN_MAX, TURN_SPEED + steps*TURN_BOOST))
            self.stop()
            if abs(angle-self.turned(yaw0)) <= TURN_TOLERANCE:
                break
        return self.turned(yaw0)

    def drive(self, distance):
        """Drive straight (m, + forward). Returns the travel measured on /odom."""
        if abs(distance) < 0.01:
            return 0.0
        self.check_control()
        x0, y0, yaw0 = self.pose()
        sign = math.copysign(1.0, distance)
        begin = last_change = time.monotonic()
        progress = 0.0
        while True:
            self.spin()
            forward, lateral = self.travelled(x0, y0, yaw0)
            if sign*forward >= abs(distance)-DRIVE_LEAD:
                break
            now = time.monotonic()
            if abs(lateral) > 0.04 or abs(self.turned(yaw0)) > math.radians(5):
                self.fail("Drive stopped: robot left its straight line", lambda: self.travelled(x0, y0, yaw0)[0])
            if self.foreign_motion():
                self.fail("Drive stopped: another node sent motion on /cmd_vel",
                          lambda: self.travelled(x0, y0, yaw0)[0])
            if abs(forward-progress) > 0.004:
                last_change, progress = now, forward
            if now-last_change > STALL_SECONDS:
                self.fail("Drive stopped: no measured progress (blocked or /odom froze)", lambda: self.travelled(x0, y0, yaw0)[0])
            if now-begin > 10 + abs(distance)/0.03:
                self.fail("Drive timed out", lambda: self.travelled(x0, y0, yaw0)[0])
            # Same breakaway boost as rotate(), dropped again once the robot moves
            steps = int((now-last_change)/BOOST_EVERY)
            self.command(linear=sign*min(DRIVE_MAX, DRIVE_SPEED + steps*DRIVE_BOOST))
        self.stop()
        return self.travelled(x0, y0, yaw0)[0]

    def close(self):
        if self.pub is not None and self.rclpy.ok():
            for _ in range(3):
                self.command()
                time.sleep(0.025)
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


# ------------------------------------------------------------ procedures ---

def save(moves, pose):
    # The pose lets --undock check that the robot and /odom are still where the moves ended
    with open(MOVES_PATH, "w") as handle:
        json.dump({"moves": moves, "pose": list(pose)}, handle)


def load():
    with open(MOVES_PATH) as handle:
        data = json.load(handle)
    if isinstance(data, list):
        return data, None
    return data["moves"], data["pose"]


def record(moves, kind, value, pose):
    if value == 0.0:
        return
    moves.append([kind, value])
    save(moves, pose)
    print(f"  {kind} {math.degrees(value):+.1f} deg" if kind == "turn"
          else f"  {kind} {value:+.3f} m", flush=True)


def turn(robot, moves, angle):
    try:
        done = robot.rotate(angle)
    except ValueError as error:
        # A stalled or stopped turn may still have moved the robot, and --undock must know
        record(moves, "turn", getattr(error, "done", 0.0), robot.pose())
        raise
    record(moves, "turn", done, robot.pose())


def drive(robot, moves, distance):
    try:
        done = robot.drive(distance)
    except ValueError as error:
        record(moves, "drive", getattr(error, "done", 0.0), robot.pose())
        raise
    record(moves, "drive", done, robot.pose())


def measure_clear(robot, moves):
    """Measure the panel; if it fills the image, back away until an edge is in view."""
    for _ in range(2):
        try:
            return robot.measure()
        except ValueError as error:
            if "fills the image" not in str(error):
                raise
        print(f"Panel fills the image; backing up {BACKUP:.2f} m to see its edges", flush=True)
        drive(robot, moves, -BACKUP)
    return robot.measure()


def search(robot, moves):
    """Measure the panel, turning in steps up to SEARCH_LIMIT each side if it is out of view."""
    try:
        return measure_clear(robot, moves)
    except ValueError as error:
        print(f"Panel not in view ({error}); searching", flush=True)
    heading = 0.0
    for target in (SEARCH_STEP, -SEARCH_STEP, 2*SEARCH_STEP,
                   -2*SEARCH_STEP, 3*SEARCH_STEP, -3*SEARCH_STEP):
        if abs(target) > SEARCH_LIMIT + 1e-6:
            continue
        turn(robot, moves, target-heading)
        heading = target
        try:
            return robot.measure()
        except ValueError:
            continue
    raise ValueError("Panel not found within 60 degrees either side")


def drive_replan(robot, moves, distance):
    """Drive before the hand-off; a drift off the straight line only ends the leg early, since vision plans the next one."""
    try:
        drive(robot, moves, distance)
    except ValueError as error:
        if "straight line" not in str(error):
            raise
        print("  drive ended early: robot drifted sideways; measuring again", flush=True)


def converge(robot, moves, m, leg):
    """Move leg metres closer on a path that ends on the centre line, then face the panel square-on."""
    center = np.array([m["bx"], m["by"]])
    # Robot distance from the panel measured along the panel normal
    along = -float(center @ m["out"])
    target = center + (along-leg)*m["out"]
    heading = math.atan2(target[1], target[0])
    turn(robot, moves, heading)
    drive_replan(robot, moves, float(np.hypot(*target)))
    turn(robot, moves, wrap(m["facing"]-heading))


def dock(robot, gap, standoff):
    if os.path.exists(MOVES_PATH):
        raise ValueError(f"{MOVES_PATH} exists: run --undock first to return to the "
                         "last start pose, or delete the file to start fresh")
    # The start heading lets --undock finish square even though drives also turn the robot a little
    moves = [["start_yaw", robot.pose()[2]]]
    save(moves, robot.pose())

    # 1. Recognise the panel
    m = search(robot, moves)
    describe(m)

    # 2. Align: get onto the panel's centre line, facing it square-on
    for _ in range(2):
        if abs(m["facing"]) <= SQUARE_ANGLE and m["off_line"] <= SQUARE_OFFSET:
            break
        px = m["bx"] + standoff*m["out"][0]
        py = m["by"] + standoff*m["out"][1]
        if math.hypot(m["bx"]-px, m["by"]-py) > math.hypot(m["bx"], m["by"]) - 0.2:
            break   # already closer than the standoff point; just face the panel below
        print("Aligning to the panel centre line", flush=True)
        heading = math.atan2(py, px)
        turn(robot, moves, heading)
        drive_replan(robot, moves, math.hypot(px, py))
        turn(robot, moves, wrap(m["facing"]-heading))
        m = robot.measure()
        describe(m)

    # 3. Approach in legs that each end on the centre line, square to the face
    for _ in range(MAX_TRIES):
        # Every leg aimed at AIM_DEPTH counts as close, so legs stay longer than DRIVE_LEAD
        close = m["depth"] <= AIM_DEPTH + 0.03
        # Where the robot centre ends after the straight final leg, measured from the centre line;
        # the distance from where it stands now overstates a small angle by the full 0.7 m lever
        final = m["depth"] + BUMPER_OFFSET - gap
        arrive = abs(m["out"][1]*(m["bx"]-final) - m["out"][0]*m["by"])
        centred = arrive <= LINE_TOLERANCE and abs(m["facing"]) <= FACE_TOLERANCE
        if close and centred:
            break
        if close:
            # Too close to move sideways without risking the frame legs, so back away and redo the leg
            print(f"Not lined up (would dock {arrive*100:.1f} cm off the centre line, face turned "
                  f"{math.degrees(m['facing']):+.1f} deg); backing up", flush=True)
            drive(robot, moves, -BACKUP)
        else:
            converge(robot, moves, m, min(MAX_LEG, m["depth"]-AIM_DEPTH))
        m = measure_clear(robot, moves)
        describe(m)
    else:
        raise ValueError("Could not line up with the panel centre; stopped before the final leg")

    # Keep the last view before the blind leg, so the centring can be checked by eye
    if getattr(robot, "last_frame", None) is not None:
        import cv2
        cv2.imwrite(os.path.expanduser("~/dock_handoff.png"), robot.last_frame)

    # 4. Final leg on odometry: the camera is too close to measure reliably
    final = m["depth"] + BUMPER_OFFSET - gap
    print(f"Final leg {final:.3f} m on /odom to a {gap:.2f} m gap, "
          f"docking {arrive*100:.1f} cm off the centre line", flush=True)
    if final > 0:
        drive(robot, moves, final)
    print(f"Docked. {len(moves)-1} moves recorded.", flush=True)


def undock(robot):
    """Replay the recorded moves in reverse, back to the starting position and heading."""
    if not os.path.exists(MOVES_PATH):
        raise ValueError("No recorded docking moves to reverse")
    moves, saved = load()
    if saved is not None:
        x, y, yaw = robot.pose()
        moved = math.hypot(x-saved[0], y-saved[1])
        turned = abs(wrap(yaw-saved[2]))
        # Moves replayed from another place drive the robot blind, so set them aside instead
        if moved > 0.10 or turned > math.radians(10):
            os.replace(MOVES_PATH, MOVES_PATH + ".stale")
            raise ValueError(f"The robot is {moved:.2f} m and {math.degrees(turned):.0f} deg away from "
                             "where the docking moves ended (robot moved, or /odom restarted). "
                             "The moves no longer apply and were set aside; drive the robot clear "
                             "with the joystick")
    start = moves.pop(0)[1] if moves and moves[0][0] == "start_yaw" else None
    print(f"Returning to the start pose: reversing {len(moves)} moves", flush=True)
    drifts = 0
    while moves:
        kind, value = moves[-1]
        try:
            done = robot.rotate(-value) if kind == "turn" else robot.drive(-value)
        except ValueError as error:
            # Keep only what is still left to undo, so the next --undock does not overshoot
            if getattr(error, "done", None) is not None:
                moves[-1][1] = value + error.done
                save(([["start_yaw", start]] if start is not None else []) + moves, robot.pose())
            # Long reverse drives can swing a few degrees as the casters turn; the way back is
            # open, so finish the rest of the same drive from where the robot now is
            if "straight line" in str(error) and drifts < 3:
                drifts += 1
                print("  reverse drive drifted; continuing it", flush=True)
                continue
            raise
        remaining = value + done
        limit = math.radians(3) if kind == "turn" else 0.03
        if abs(remaining) > limit:
            moves[-1][1] = remaining
            save(([["start_yaw", start]] if start is not None else []) + moves, robot.pose())
            # A robot that sticks and then breaks free can overshoot by several cm or degrees,
            # so undo the rest of the same move again before giving up
            if drifts < 3:
                drifts += 1
                print(f"  reverse {kind} missed by {remaining if kind == 'drive' else math.degrees(remaining):+.3f}; "
                      "correcting", flush=True)
                continue
            raise ValueError(f"Reverse {kind} incomplete; run --undock to finish")
        drifts = 0
        moves.pop()
        save(([["start_yaw", start]] if start is not None else []) + moves, robot.pose())
        print(f"  reversed {kind}", flush=True)

    # Heading changes inside the drives are not in the list, so finish on the start yaw from /odom
    if start is not None:
        error = wrap(start - robot.pose()[2])
        if abs(error) > math.radians(20):
            print(f"  heading is {math.degrees(error):+.1f} deg off; too large, so /odom was "
                  "probably restarted: no correction", flush=True)
        else:
            done = robot.rotate(error)
            # rotate() skips turns inside TURN_LEAD, so report what was actually turned
            print(f"  heading off by {math.degrees(error):+.1f} deg; turned {math.degrees(done):+.1f} deg",
                  flush=True)
    os.remove(MOVES_PATH)
    print("Back at the start pose.", flush=True)


def offline(path):
    import cv2

    bgr = cv2.imread(path)
    if bgr is None:
        raise ValueError("Cannot read "+path)
    region, (x, y, w, h), clipped = brown_region(bgr)
    overlay = bgr.copy()
    overlay[region > 0] = (0.5*overlay[region > 0] + (0, 120, 0)).astype(np.uint8)
    cv2.rectangle(overlay, (x, y), (x+w, y+h), (0, 0, 255), 2)
    out = os.path.splitext(path)[0]+"_brown.jpg"
    cv2.imwrite(out, overlay)
    print(f"Brown face {w} x {h} px at ({x}, {y}); touches image side: {clipped}; "
          f"overlay saved to {out}")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--drive", action="store_true")
    mode.add_argument("--preview", action="store_true", help="stationary check (default)")
    mode.add_argument("--undock", action="store_true")
    mode.add_argument("--image", metavar="FILE")
    parser.add_argument("--gap", type=float, default=TARGET_GAP,
                        help="final bumper-to-panel gap in metres (default 0.10)")
    parser.add_argument("--standoff", type=float, default=STANDOFF,
                        help="alignment point in front of the panel in metres (default 0.90)")
    parser.add_argument("--pause", type=float, default=3.0,
                        help="seconds to wait while docked before returning (default 3)")
    parser.add_argument("--no-return", action="store_true",
                        help="stay docked; run --undock later to return")
    args = parser.parse_args()

    if not 0.03 <= args.gap <= 0.40:
        parser.error("--gap must be between 0.03 and 0.40 metres")
    if not 0.50 <= args.standoff <= 1.50:
        parser.error("--standoff must be between 0.50 and 1.50 metres")

    if args.image:
        offline(args.image)
        return

    robot = Robot(drive=args.drive or args.undock)
    try:
        if args.drive:
            dock(robot, args.gap, args.standoff)
            if not args.no_return:
                print(f"Pausing {args.pause:.0f} s at the panel", flush=True)
                robot.stop(max(0.0, args.pause))
                undock(robot)
        elif args.undock:
            undock(robot)
        else:
            describe(robot.measure())
    finally:
        robot.close()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyboardInterrupt) as error:
        raise SystemExit(f"Stopped: {error or 'cancelled'}")
