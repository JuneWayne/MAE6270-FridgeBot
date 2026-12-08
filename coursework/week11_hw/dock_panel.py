#!/usr/bin/env python3
"""Straight approach to a previously identified, stationary, centered panel."""
import argparse
import math
import time
from collections import deque
from statistics import median


TARGET_GAP = 0.10
HANDOFF_DEPTH = 0.60
SPEED = 0.035
TRAVEL_TOLERANCE = 0.08  # metres of difference between camera and odometry travel


def projected_motion(start, pose):
    x, y, yaw = start
    dx, dy = pose[0] - x, pose[1] - y
    turn = math.atan2(math.sin(pose[2] - yaw), math.cos(pose[2] - yaw))
    return (dx * math.cos(yaw) + dy * math.sin(yaw),
            dy * math.cos(yaw) - dx * math.sin(yaw), turn)


def plan(depth, offset, stop_lead):
    # The camera is behind the front bumper when offset is positive
    travel = depth - offset - TARGET_GAP - stop_lead
    final = max(0.0, HANDOFF_DEPTH - offset - TARGET_GAP - stop_lead)
    return travel, final


def checked_panel_depth(initial_depth, ranges, odom_travel):
    depth = median(z for _, z in ranges)
    camera_travel = initial_depth - depth
    if abs(camera_travel - odom_travel) > TRAVEL_TOLERANCE + 1e-9:
        raise ValueError(f"Camera travel {camera_travel:.3f} m and odometry travel "
                         f"{odom_travel:.3f} m disagree by more than {TRAVEL_TOLERANCE:.2f} m")
    return depth


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cal-depth", required=True, type=float,
                        help="camera depth at a stationary calibration position, metres")
    parser.add_argument("--cal-gap", required=True, type=float,
                        help="front bumper to panel at that same position, metres")
    parser.add_argument("--stop-lead", type=float, default=0.0,
                        help="measured travel after zero command, metres")
    parser.add_argument("--drive", action="store_true", help="enable motor commands")
    parser.add_argument("--panel-depth", type=float,
                        help="starting depth supplied by the panel measurement, metres")
    args = parser.parse_args()
    if args.panel_depth is not None and (not math.isfinite(args.panel_depth) or args.panel_depth <= 0):
        parser.error("Panel depth must be positive and finite")
    if not all(math.isfinite(v) for v in (args.cal_depth, args.cal_gap, args.stop_lead)):
        parser.error("Measurements must be finite")
    if min(args.cal_gap, args.cal_depth) <= 0 or args.stop_lead < 0:
        parser.error("Distances must be positive and stop lead nonnegative")
    offset = args.cal_depth - args.cal_gap

    import numpy as np
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node("panel_straight_approach")
    bridge = CvBridge()
    odom = None
    odom_frame = None
    odom_fault = None
    ranges = deque(maxlen=5)
    last_stamp = {}
    pub = node.create_publisher(Twist, "/cmd_vel", 1) if args.drive else None
    moving = False

    def fresh(msg, key):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = node.get_clock().now().nanoseconds * 1e-9 - stamp
        if not -0.05 <= age <= 0.30 or stamp <= last_stamp.get(key, 0):
            return False
        last_stamp[key] = stamp
        return True

    def on_odom(msg):
        nonlocal odom, odom_frame, odom_fault
        if not fresh(msg, "odom"):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        frame = (msg.header.frame_id, msg.child_frame_id)
        if odom_frame is not None and frame != odom_frame:
            odom_fault = "Odometry frame changed"
        if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            odom_fault = "Invalid odometry"
        now = time.monotonic()
        if odom and math.hypot(p.x-odom[1][0], p.y-odom[1][1]) > 0.02 + 0.30*(now-odom[0]):
            odom_fault = "Odometry jumped"
        odom_frame = frame
        odom = now, (p.x, p.y, yaw)

    def on_depth(msg):
        if not fresh(msg, "depth"):
            return
        if msg.encoding not in ("16UC1", "32FC1"):
            ranges.clear()
            return
        data = bridge.imgmsg_to_cv2(msg)
        y, x = msg.height//2, msg.width//2
        patch = data[y-4:y+5, x-4:x+5]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size < 40:
            ranges.clear()
            return
        z = float(np.median(valid)) * (0.001 if msg.encoding == "16UC1" else 1)
        ranges.append((time.monotonic(), z))

    def command(speed):
        msg = Twist()
        msg.linear.x = speed
        pub.publish(msg)

    node.create_subscription(Odometry, "/odom", on_odom, qos_profile_sensor_data)
    node.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw",
                             on_depth, qos_profile_sensor_data)
    start = None
    using_depth = True
    deadline = time.monotonic() + 12
    last_command_time = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.025)
            now = time.monotonic()
            if odom_fault:
                raise ValueError(odom_fault)
            odom_ok = odom is not None and now-odom[0] < 0.30
            depth_ok = len(ranges) == 5 and now-ranges[0][0] < 0.50 and now-ranges[-1][0] < 0.20
            if start is None:
                if now > deadline:
                    raise ValueError("No stable center depth or fresh /odom; check topics and timestamps")
                if not odom_ok or not depth_ok or max(z for _, z in ranges)-min(z for _, z in ranges) > 0.025:
                    continue
                initial = median(z for _, z in ranges)
                if args.panel_depth is not None:
                    if abs(initial - args.panel_depth) > 0.04:
                        raise ValueError("Panel depth changed before docking. Re-aim and retry.")
                    initial = args.panel_depth
                if initial <= HANDOFF_DEPTH:
                    raise ValueError("Start farther back than 0.60 m camera depth")
                limit, final = plan(initial, offset, args.stop_lead)
                print(f"Depth {initial:.3f} m; estimated bumper gap {initial-offset:.3f} m; "
                      f"planned travel {limit:.3f} m; final leg {final:.3f} m", flush=True)
                if limit <= 0 or not args.drive:
                    break
                if node.count_publishers("/cmd_vel") != 1 or pub.get_subscription_count() == 0:
                    raise ValueError("Need motor subscriber and exclusive control of /cmd_vel")
                start = odom[1]
                deadline = now + 2.0 * limit/SPEED + 3
                progress_time, progress_mark = now, 0.0
            if not odom_ok or now > deadline:
                raise ValueError("Odometry stale or approach timed out")
            if node.count_publishers("/cmd_vel") != 1 or pub.get_subscription_count() == 0:
                raise ValueError("Velocity command connections changed")
            traveled, lateral, turn = projected_motion(start, odom[1])
            if abs(lateral) > 0.025 or abs(turn) > math.radians(4) or traveled < -0.01:
                raise ValueError("Robot left the straight approach line")
            if using_depth:
                if not depth_ok:
                    raise ValueError("Lost depth before handoff")
                z = ranges[-1][1]
                if abs(initial-z-traveled) > 0.04:
                    raise ValueError("Camera and odometry disagree")
                z = checked_panel_depth(initial, ranges, traveled)
                remaining = z - offset - TARGET_GAP - args.stop_lead
                if remaining <= 0:
                    break
                if z <= HANDOFF_DEPTH:
                    using_depth = False
                    limit = min(limit, traveled + remaining)
                    print(f"Odometry handoff; remaining {limit-traveled:.3f} m", flush=True)
            if traveled >= limit:
                break
            if traveled > progress_mark + 0.004:
                progress_time, progress_mark = now, traveled
            if now-progress_time > 0.6:
                raise ValueError("No measured forward progress")
            if now-last_command_time >= 0.05:
                moving = True
                command(SPEED)
                last_command_time = now
    finally:
        if moving and rclpy.ok():
            for _ in range(3):
                command(0.0)
                time.sleep(0.03)
            print("Zero velocity sent. Measure actual bumper clearance.", flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyboardInterrupt) as error:
        raise SystemExit(f"Stopped: {error}")
