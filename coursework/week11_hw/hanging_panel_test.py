import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import CameraInfo, Image

rclpy.init()
node = rclpy.create_node("panel_spot_check")

def read(kind, topic):
    print("Waiting for", topic, flush=True)
    ok, msg = wait_for_message(
        kind, node, topic, qos_profile=qos_profile_sensor_data, time_to_wait=10)
    if not ok:
        raise SystemExit("No data on " + topic + ". Check that the camera is running with aligned depth enabled.")
    return msg

info = read(CameraInfo, "/camera/camera/color/camera_info")
msg = read(Image, "/camera/camera/aligned_depth_to_color/image_raw")
depth = CvBridge().imgmsg_to_cv2(msg, "passthrough").astype(float)
if msg.encoding == "16UC1":
    depth *= 0.001
elif msg.encoding != "32FC1":
    raise SystemExit("Unexpected depth encoding: " + msg.encoding)

h, w = depth.shape
if (w, h) != (info.width, info.height) or min(info.k[0], info.k[4]) <= 0:
    raise SystemExit("Depth image and color calibration do not match.")
y, x = h // 2, w // 2
patch = depth[y-4:y+5, x-4:x+5]
valid = patch[np.isfinite(patch) & (patch > 0)]
if valid.size < 40:
    raise SystemExit("Too little valid depth at image center. Re-aim and retry.")
z = float(np.median(valid))
near = np.abs(depth - z) < 0.05

def span(line, center):
    if not line[center]:
        raise SystemExit("Depth is uneven at image center. Re-aim and retry.")
    left = np.flatnonzero(~line[:center])
    right = np.flatnonzero(~line[center:])
    if not left.size or not right.size:
        raise SystemExit("An edge is outside the image or blends into the background.")
    return center + right[0] - left[-1] - 1

width = span(near[y-3:y+4].sum(axis=0) >= 4, x) * z / info.k[0]
height = span(near[:, x-3:x+4].sum(axis=1) >= 4, y) * z / info.k[4]
print(f"Center depth: {z:.2f} m | Estimated face: {100*width:.1f} x {100*height:.1f} cm")
