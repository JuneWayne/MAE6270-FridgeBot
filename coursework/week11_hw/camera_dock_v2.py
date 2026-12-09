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
BROWN_LOW = (14, 150, 65)
BROWN_HIGH = (27, 255, 220)
MIN_AREA = 1500          # pixels; the face is about 19,000 px at 2 m
MIN_FILL = 0.65          # region area / bounding box area

# Panel dimensions and tolerances
EXPECTED_WIDTH = 0.420   # brown face width, metres
WIDTH_TOLERANCE = 0.10

# Camera mount relative to base_link (week 11 README; re-measure if it moved)
CAM_X = 0.2286           # forward
CAM_Y = 0.1397           # left
# Bumper-to-panel gap = camera depth + BUMPER_OFFSET (team calibration 1.79832 - 1.770)
BUMPER_OFFSET = 0.028

# Docking plan
TARGET_GAP = 0.10        # final bumper-to-panel gap, metres
STANDOFF = 0.90          # square-up point straight out from the panel centre
HANDOFF_DEPTH = 0.40     # camera depth where vision stops and odometry finishes
MAX_LEG = 0.60           # longest approach leg before measuring again
SQUARE_ANGLE = math.radians(4)
SQUARE_OFFSET = 0.04     # metres off the panel centre line
SEARCH_STEP = math.radians(20)
SEARCH_LIMIT = math.radians(60)

# Motion (the motor minimum drive makes the robot move faster than requested)
DRIVE_SPEED = 0.06
TURN_SPEED = 0.40
DRIVE_LEAD = 0.03        # stop early; the robot coasts after a zero command
TURN_LEAD = math.radians(3)
TURN_TOLERANCE = math.radians(1.5)
ODOM_MAX_AGE = 0.30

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

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count < 2:
        raise ValueError("No brown panel face in view")

    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, w, h, area = stats[best]
    if area < MIN_AREA:
        raise ValueError(f"Brown region too small ({area} px)")
    if area / float(w * h) < MIN_FILL:
        raise ValueError("Brown region is not panel-shaped")

    clipped = x <= 1 or x + w >= mask.shape[1] - 1
    return (labels == best).astype(np.uint8) * 255, (x, y, w, h), clipped


def panel(bgr, depth, fx_matrix):
    """Panel centre and face normal in the colour optical frame, from one frame pair."""
    import cv2

    region, box, clipped = brown_region(bgr)
    inner = cv2.erode(region, np.ones((9, 9), np.uint8))
    valid = (inner > 0) & np.isfinite(depth) & (depth > 0)
    vv, uu = np.nonzero(valid)
    if len(uu) < 150:
        raise ValueError("Not enough valid depth on the brown face")

    step = max(1, len(uu)//2000)
    uu, vv = uu[::step], vv[::step]
    rays = np.column_stack((uu, vv, np.ones(len(uu)))) @ np.linalg.inv(fx_matrix).T
    points = rays * depth[vv, uu].astype(float)[:, None]

    # Trimmed plane fit (same method as box_pose_rgbd.py)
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

    # Width along the face itself, so an angled panel still measures 0.42 m
    across = np.cross([0.0, 1.0, 0.0], normal)
    across /= np.linalg.norm(across)
    width = float(np.ptp(points @ across))
    if not clipped and abs(width-EXPECTED_WIDTH) > WIDTH_TOLERANCE:
        raise ValueError(f"Face width {width:.2f} m does not match the panel")

    return mean, normal, width, clipped


def to_base(center, normal):
    """Panel centre and outward normal in base_link (x forward, y left)."""
    bx, by = CAM_X + center[2], CAM_Y - center[0]
    out = np.array([-normal[2], normal[0]])   # panel normal pointing back at the robot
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
        from sensor_msgs.msg import CameraInfo, Image

        rclpy.init()
        self.rclpy, self.Twist = rclpy, Twist
        self.node = rclpy.create_node("camera_panel_dock")
        self.bridge = CvBridge()
        self.info = None
        self.pair = None
        self.odom = None
        self.pub = (
            self.node.create_publisher(Twist, "/cmd_vel", 1)
            if drive else None
        )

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
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.odom = (time.monotonic(), p.x, p.y, yaw)

    def spin(self, seconds=0.02):
        self.rclpy.spin_once(self.node, timeout_sec=seconds)

    def pose(self):
        if self.odom is None or time.monotonic()-self.odom[0] > ODOM_MAX_AGE:
            raise ValueError("/odom is stale or missing; robot stopped")
        return self.odom[1:]

    def command(self, linear=0.0, angular=0.0):
        msg = self.Twist()
        msg.linear.x, msg.angular.z = float(linear), float(angular)
        self.pub.publish(msg)

    def stop(self, settle=0.6):
        end = time.monotonic()+settle
        while time.monotonic() < end:
            self.command()
            self.spin(0.05)

    def check_control(self):
        self.stop(0.2)   # fresh /odom and zero velocity before every move
        if (
            self.node.count_publishers("/cmd_vel") != 1
            or self.pub.get_subscription_count() == 0
        ):
            raise ValueError(
                "Need a motor subscriber and exclusive control of /cmd_vel "
                "(stop Nav2 and the joystick)"
            )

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
            try:
                results.append(panel(bgr, depth, matrix))
            except ValueError as error:
                reason = str(error)

        if len(results) < max(3, frames//2):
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

    def rotate(self, angle):
        """Turn in place (rad, + left). Returns the turn measured on /odom."""
        if abs(angle) < TURN_TOLERANCE:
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
                if now-last_change > 2.0:
                    self.stop()
                    raise ValueError("Turn stopped: no measured rotation")
                if now-begin > 20:
                    self.stop()
                    raise ValueError("Turn timed out")
                self.command(angular=sign*TURN_SPEED)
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
                self.stop()
                raise ValueError("Drive stopped: robot left its straight line")
            if abs(forward-progress) > 0.004:
                last_change, progress = now, forward
            if now-last_change > 2.0:
                self.stop()
                raise ValueError("Drive stopped: no measured progress (blocked or /odom froze)")
            if now-begin > 10 + abs(distance)/0.03:
                self.stop()
                raise ValueError("Drive timed out")
            self.command(linear=sign*DRIVE_SPEED)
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

def save(moves):
    with open(MOVES_PATH, "w") as handle:
        json.dump(moves, handle)


def record(moves, kind, value):
    if value == 0.0:
        return
    moves.append([kind, value])
    save(moves)
    print(f"  {kind} {math.degrees(value):+.1f} deg" if kind == "turn"
          else f"  {kind} {value:+.3f} m", flush=True)


def turn(robot, moves, angle):
    record(moves, "turn", robot.rotate(angle))


def drive(robot, moves, distance):
    record(moves, "drive", robot.drive(distance))


def search(robot, moves):
    """Measure the panel, turning in steps up to SEARCH_LIMIT each side if it is out of view."""
    try:
        return robot.measure()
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


def dock(robot, gap, standoff):
    if os.path.exists(MOVES_PATH):
        raise ValueError(f"{MOVES_PATH} exists: run --undock first to return to the "
                         "last start pose, or delete the file to start fresh")
    moves = []
    save(moves)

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
        drive(robot, moves, math.hypot(px, py))
        turn(robot, moves, wrap(m["facing"]-heading))
        m = robot.measure()
        describe(m)

    # 3. Approach on vision, measuring again after each leg
    while m["depth"] > HANDOFF_DEPTH + 0.02:
        if abs(m["bearing"]) > math.radians(2):
            turn(robot, moves, m["bearing"])
        drive(robot, moves, min(MAX_LEG, m["depth"]-HANDOFF_DEPTH))
        m = robot.measure()
        describe(m)

    # 4. Final leg on odometry: the camera is too close to measure reliably
    final = m["depth"] + BUMPER_OFFSET - gap
    print(f"Final leg {final:.3f} m on /odom to a {gap:.2f} m gap", flush=True)
    if final > 0:
        drive(robot, moves, final)
    print(f"Docked. {len(moves)} moves recorded.", flush=True)


def undock(robot):
    """Replay the recorded moves in reverse, back to the starting position and heading."""
    if not os.path.exists(MOVES_PATH):
        raise ValueError("No recorded docking moves to reverse")
    with open(MOVES_PATH) as handle:
        moves = json.load(handle)
    print(f"Returning to the start pose: reversing {len(moves)} moves", flush=True)
    while moves:
        kind, value = moves[-1]
        done = robot.rotate(-value) if kind == "turn" else robot.drive(-value)
        remaining = value + done
        limit = math.radians(3) if kind == "turn" else 0.03
        if abs(remaining) > limit:
            moves[-1][1] = remaining
            save(moves)
            raise ValueError(f"Reverse {kind} incomplete; run --undock to finish")
        moves.pop()
        save(moves)
        print(f"  reversed {kind}", flush=True)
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
        raise SystemExit(f"Stopped: {error}")
