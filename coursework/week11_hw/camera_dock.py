
"""Approach and dock with the hanging panel using camera alignment and odometry."""

import argparse
import math
import time
from collections import deque

import numpy as np


# Docking distance
STOP_DEPTH = 0.30
FRESH_SECONDS = 0.40
CAMERA = "/camera/camera"

# Initial alignment
ALIGN_TOLERANCE = 0.025
ALIGN_TIMEOUT = 15.0
ALIGN_MAX_SPEED = 0.10
ALIGN_MIN_SPEED = 0.06

# Panel dimensions and tolerances
EXPECTED_WIDTH = 0.420
EXPECTED_HEIGHT = 0.32385
WIDTH_TOLERANCE = 0.09
HEIGHT_TOLERANCE = 0.075

# Number of consecutive invalid face-size measurements
MAX_BAD_SIZE_COUNT = 3

# Depth detection tolerance
DEPTH_TOLERANCE = 0.06


def align_panel(pub, center_x, fx, image_width, Twist):
    """Rotate in place until the panel is horizontally centered."""
    image_center = image_width / 2.0
    error = center_x - image_center

    if abs(error) <= image_width * ALIGN_TOLERANCE:
        pub.publish(Twist())
        return True

    angle_error = math.atan2(error, fx)

    # Target right of center -> rotate clockwise.
    angular_speed = -1.2 * angle_error

    angular_speed = max(
        -ALIGN_MAX_SPEED,
        min(ALIGN_MAX_SPEED, angular_speed)
    )

    if abs(angular_speed) < ALIGN_MIN_SPEED:
        angular_speed = math.copysign(
            ALIGN_MIN_SPEED,
            angular_speed
        )

    command = Twist()
    command.angular.z = angular_speed
    pub.publish(command)

    return False


def final_approach(node, pub, samples, distance, twist, spin):
    """Measure final forward travel using odometry."""
    pub.publish(twist())

    def pose():
        if not samples:
            raise ValueError("No /odom at handoff; staying stopped")

        msg = samples[-1]

        stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

        age = (
            node.get_clock().now().nanoseconds * 1e-9
            - stamp
        )

        if not -0.05 <= age <= 0.30:
            raise ValueError("Final leg stopped: stale /odom")

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        norm = math.hypot(q.x, q.y, q.z, q.w)

        if not (
            0.99 <= norm <= 1.01
            and math.isfinite(p.x)
            and math.isfinite(p.y)
        ):
            raise ValueError(
                "Final leg stopped: invalid odometry pose"
            )

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        return stamp, p.x, p.y, yaw, (
            msg.header.frame_id,
            msg.child_frame_id
        )

    stamp, x0, y0, yaw0, frames = pose()

    last_x, last_y = x0, y0
    begin = time.monotonic()
    last_motion = begin
    progress_time = begin
    progress_mark = 0.0
    moving = False

    print(
        f"Camera stop. Measuring up to {distance:.3f} m forward with /odom.",
        flush=True
    )

    while node.context.ok():
        spin(node, timeout_sec=0.025)

        now = time.monotonic()
        current, x, y, yaw, current_frames = pose()

        if current_frames != frames or current < stamp:
            raise ValueError(
                "Final leg stopped: odometry frame or clock changed"
            )

        step = math.hypot(x-last_x, y-last_y)

        if step > 0.012 + 0.25*(current-stamp):
            raise ValueError("Final leg stopped: odometry jumped")

        if step > 0.002:
            last_motion = now

        last_x, last_y, stamp = x, y, current

        dx, dy = x-x0, y-y0

        forward = (
            dx*math.cos(yaw0)
            + dy*math.sin(yaw0)
        )

        lateral = (
            dy*math.cos(yaw0)
            - dx*math.sin(yaw0)
        )

        turn = math.atan2(
            math.sin(yaw-yaw0),
            math.cos(yaw-yaw0)
        )

        if (
            abs(lateral) > 0.025
            or abs(turn) > math.radians(4)
            or forward < -0.01
        ):
            raise ValueError(
                "Final leg stopped: robot left its approach line"
            )

        if forward >= distance:
            pub.publish(twist())
            print(
                f"Final stop commanded at {forward:.3f} m measured travel.",
                flush=True
            )
            return

        if (
            node.count_publishers("/cmd_vel") != 1
            or pub.get_subscription_count() == 0
        ):
            raise ValueError(
                "Final leg stopped: velocity connections changed"
            )

        if now-begin > 5 + distance/0.01:
            raise ValueError("Final approach timed out")

        if not moving and now-last_motion < 0.5:
            pub.publish(twist())
            continue

        if not moving or forward-progress_mark > 0.004:
            progress_time = now
            progress_mark = forward

        if now-progress_time > 0.6:
            raise ValueError(
                "Final leg stopped: no measured progress"
            )

        moving = True

        command = twist()
        command.linear.x = 0.025
        pub.publish(command)


def edges(line, center):
    left = np.flatnonzero(~line[:center])
    right = np.flatnonzero(~line[center:])

    if not line[center] or not left.size or not right.size:
        raise ValueError(
            "Panel edge missing; check aim and visibility"
        )

    return int(left[-1]+1), int(center+right[0])


def panel(depth, fx, fy):
    """Detect the panel and return depth, dimensions, and center."""
    h, w = depth.shape
    y, x = h//2, w//2

    patch = depth[y-4:y+5, x-4:x+5]
    samples = patch[np.isfinite(patch) & (patch > 0)]

    if samples.size < 40:
        raise ValueError(
            "Insufficient valid depth at image center"
        )

    z = float(np.median(samples))

    near = (
        np.isfinite(depth)
        & (depth > 0)
        & (np.abs(depth-z) < DEPTH_TOLERANCE)
    )

    x0, x1 = edges(
        near[y-3:y+4].sum(axis=0) >= 4,
        x
    )

    y0, y1 = edges(
        near[:, x-3:x+4].sum(axis=1) >= 4,
        y
    )

    width = (x1-x0)*z/fx
    height = (y1-y0)*z/fy

    if near[y0:y1, x0:x1].mean() < 0.75:
        raise ValueError(
            "Panel interior has inconsistent depth"
        )

    center_x = (x0+x1)/2.0

    return z, width, height, center_x


def valid_face_size(width, height):
    """Check whether measured panel dimensions are plausible."""
    return (
        abs(width-EXPECTED_WIDTH) <= WIDTH_TOLERANCE
        and abs(height-EXPECTED_HEIGHT) <= HEIGHT_TOLERANCE
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)

    mode = parser.add_mutually_exclusive_group()

    mode.add_argument("--drive", action="store_true")

    mode.add_argument(
        "--preview",
        action="store_true",
        help="stationary check (default)"
    )

    parser.add_argument(
        "--final-travel",
        type=float,
        default=0.0,
        metavar="METRES",
        help="additional odometry-measured travel after camera stop"
    )

    args = parser.parse_args()

    if not 0 <= args.final_travel <= 0.635:
        parser.error(
            "--final-travel must be between 0 and 0.635 metres"
        )

    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node("camera_panel_approach")

    bridge = CvBridge()

    pub = (
        node.create_publisher(Twist, "/cmd_vel", 1)
        if args.drive else None
    )

    info = None
    frame = None
    odometry = deque(maxlen=1)

    if args.final_travel and args.drive:
        from nav_msgs.msg import Odometry

        def receive_odometry(msg):
            odometry.append(msg)

        node.create_subscription(
            Odometry,
            "/odom",
            receive_odometry,
            qos_profile_sensor_data
        )

    def calibration(msg):
        nonlocal info
        info = msg

    def receive(msg):
        nonlocal frame
        frame = msg

    node.create_subscription(
        CameraInfo,
        CAMERA+"/color/camera_info",
        calibration,
        qos_profile_sensor_data
    )

    node.create_subscription(
        Image,
        CAMERA+"/aligned_depth_to_color/image_raw",
        receive,
        qos_profile_sensor_data
    )

    started = False
    motion_commanded = False

    aligned = not args.drive
    aligned_count = 0
    align_begin = None

    bad_size_count = 0

    history = deque(maxlen=3)

    begin = last_frame = time.monotonic()
    last_stamp = 0
    previous = None

    waiting = "Waiting for color camera_info"

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            now = time.monotonic()

            if (
                motion_commanded
                and now-last_frame > FRESH_SECONDS
            ):
                raise ValueError(
                    "Depth stream stopped or timestamps became stale"
                )

            if not motion_commanded and now-begin > 12:
                raise ValueError(waiting)

            if info is None:
                continue

            if frame is None:
                if last_stamp == 0:
                    waiting = (
                        "Waiting for a fresh aligned depth image"
                    )
                continue

            msg, frame = frame, None

            stamp = (
                msg.header.stamp.sec*10**9
                + msg.header.stamp.nanosec
            )

            age = (
                node.get_clock().now().nanoseconds-stamp
            )*1e-9

            if (
                stamp <= last_stamp
                or not -0.05 <= age <= FRESH_SECONDS
            ):
                waiting = (
                    "Depth timestamps are stale or out of order"
                )
                continue

            last_stamp = stamp

            if (
                (msg.width, msg.height)
                != (info.width, info.height)
                or msg.header.frame_id != info.header.frame_id
                or not all(
                    np.isfinite(f) and f > 0
                    for f in (info.k[0], info.k[4])
                )
            ):
                raise ValueError(
                    "Aligned depth and color calibration do not match"
                )

            if msg.encoding not in ("16UC1", "32FC1"):
                raise ValueError(
                    "Unsupported depth encoding "+msg.encoding
                )

            depth = bridge.imgmsg_to_cv2(msg).astype(np.float32)

            if msg.encoding == "16UC1":
                depth *= 0.001

            try:
                z, width, height, center_x = panel(
                    depth,
                    info.k[0],
                    info.k[4]
                )

            except ValueError as error:
                if motion_commanded:
                    raise

                waiting = str(error)
                history.clear()
                continue

            last_frame = now

            # Initial horizontal alignment.
            if args.drive and not aligned:
                if align_begin is None:
                    align_begin = now

                if now-align_begin > ALIGN_TIMEOUT:
                    raise ValueError(
                        "Panel alignment timed out; check initial aim"
                    )

                if (
                    node.count_publishers("/cmd_vel") != 1
                    or pub.get_subscription_count() == 0
                ):
                    raise ValueError(
                        "Need a motor subscriber and exclusive /cmd_vel control"
                    )

                centered = align_panel(
                    pub,
                    center_x,
                    info.k[0],
                    msg.width,
                    Twist
                )

                motion_commanded = True

                if centered:
                    aligned_count += 1
                else:
                    aligned_count = 0

                if aligned_count >= 5:
                    pub.publish(Twist())
                    aligned = True

                    print(
                        "Panel centered. Starting forward approach.",
                        flush=True
                    )

                continue

            # Reject isolated bad face-size readings.
            if aligned and not valid_face_size(width, height):
                bad_size_count += 1

                print(
                    f"Face size warning ({bad_size_count}/"
                    f"{MAX_BAD_SIZE_COUNT}): "
                    f"{width:.2f} x {height:.2f} m",
                    flush=True
                )

                # Stop temporarily while checking the next frame.
                if args.drive:
                    pub.publish(Twist())

                if bad_size_count >= MAX_BAD_SIZE_COUNT:
                    raise ValueError(
                        f"Panel face size repeatedly invalid: "
                        f"{width:.2f} x {height:.2f} m"
                    )

                continue

            # A valid measurement resets the consecutive-error counter.
            bad_size_count = 0

            if not started:
                history.append(z)

                waiting = (
                    "Waiting for three consistent panel measurements"
                )

                if (
                    len(history) < 3
                    or max(history)-min(history) > 0.03
                ):
                    continue

                print(
                    f"Panel {width:.2f} x {height:.2f} m at {z:.3f} m; "
                    f"target camera depth {STOP_DEPTH:.2f} m",
                    flush=True
                )

                if not args.drive:
                    print(
                        f"Requested final travel: "
                        f"{args.final_travel:.3f} m"
                    )
                    return

                progress_time = now
                progress_depth = z

            if (
                previous is not None
                and abs(z-previous) > 0.08
            ):
                raise ValueError(
                    "Panel depth jumped; verify target"
                )

            if z <= STOP_DEPTH:
                print(
                    f"Stop threshold reached at camera depth "
                    f"{z:.3f} m",
                    flush=True
                )

                if started and args.final_travel:
                    remaining = max(
                        0.0,
                        args.final_travel - (STOP_DEPTH-z)
                    )

                    final_approach(
                        node,
                        pub,
                        odometry,
                        remaining,
                        Twist,
                        rclpy.spin_once
                    )

                elif args.final_travel:
                    print(
                        "Already inside the camera stop at startup; "
                        "final leg skipped."
                    )

                return

            if (
                node.count_publishers("/cmd_vel") != 1
                or pub.get_subscription_count() == 0
            ):
                raise ValueError(
                    "Need a motor subscriber and exclusive control of /cmd_vel"
                )

            if z < progress_depth-0.015:
                progress_time = now
                progress_depth = z

            if now-progress_time > 2.5 or now-begin > 120:
                raise ValueError(
                    "Panel is not getting closer or approach timed out"
                )

            command = Twist()
            command.linear.x = 0.035

            previous = z
            started = True
            motion_commanded = True

            pub.publish(command)

    finally:
        if motion_commanded and rclpy.ok():
            for _ in range(3):
                pub.publish(Twist())
                time.sleep(0.025)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyboardInterrupt) as error:
        raise SystemExit(f"Stopped: {error}")
