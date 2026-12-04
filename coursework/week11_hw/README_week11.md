# Week 11 box detection

Use the RealSense D435i to measure a point on the box surface and estimate the box pose. The point is on the visible face. The pose gives the position and orientation of the box centre.

## Prepare each terminal

1. Open the project folder on the robot or base computer.
2. Run `source scripts/ros_env.sh`.
3. Run `cd coursework/week11_hw`.

Use ROS 2 Jazzy and domain 3 on both computers. Run the camera and detection programs on the robot. Run RViz on either computer. [Computer setup](../../docs/setup/README.md)

## Prepare the target and software

1. Connect the D435i to a USB 3 port.
2. Close other programs that use the camera.
3. Put a closed yellow tape border around the **0.325 m wide × 0.420 m high** box face. The box depth is **0.050 m**.
4. Put one white patch inside the upper left corner of the border with the box upright.
5. Keep the entire border and patch visible.

Run `python3 check_dependencies.py`. Install missing packages on the computer that runs the programs.

```bash
sudo apt install python3-opencv python3-numpy ros-jazzy-cv-bridge \
  ros-jazzy-message-filters ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs ros-jazzy-visualization-msgs
```

The robot also needs `ros-jazzy-realsense2-camera`. The display computer needs `ros-jazzy-rviz2`.

## Start the camera

In robot terminal 1, run the camera with depth alignment.

```bash
ros2 launch realsense2_camera rs_launch.py \
  enable_color:=true enable_depth:=true align_depth.enable:=true
```

Wait for the camera to start. In another terminal, run `ros2 topic list -t`. Check for these inputs.

| Input | Topic |
|---|---|
| Color image | `/camera/camera/color/image_raw` |
| Depth aligned with the color image | `/camera/camera/aligned_depth_to_color/image_raw` |
| Color camera calibration | `/camera/camera/color/camera_info` |

## Set the camera mount transform

The lab mount used a level, forward-facing camera. The approximate offsets from the base origin were 0.2286 m forward, 0.1397 m left, and 0.5715 m up. Check these values on the robot.

If the robot already publishes `base_link → camera_link`, use that transform. Otherwise, run this command in robot terminal 2 with the measured values.

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.2286 --y 0.1397 --z 0.5715 \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link --child-frame-id camera_link
```

The camera driver supplies the transform to the optical frame. Check the full chain with `ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame`. Press **Ctrl+C** after the transform appears.

## Start detection

Run each command in a separate terminal in `coursework/week11_hw`. Keep the camera and mount terminals open.

| Terminal | Command | Output |
|---|---|---|
| Robot 3 | `python3 box_detector_3d.py` | Surface point in camera coordinates |
| Robot 4 | `python3 robot_point_transform.py` | The same point in robot coordinates |
| Robot 5 | `python3 box_pose_rgbd.py` | Box pose, debug image, and cube marker |
| Display | `rviz2 -d rivz_config_week11.rviz` | RViz view in `base_link` |

For an image-only test, run `python3 yellow_detector_2d.py` with the 3D point detector stopped. Both publish the same debug image and mask topics.

## Read the results

The point detector selects the largest valid yellow quadrilateral. It uses the median depth in a 7 × 7 pixel area at the image centroid. It projects that point into 3D with the color camera calibration.

The pose estimator fits a plane to the visible face. The white patch identifies corner 0. The program projects the corners onto the plane. It moves the estimated face centre inward by half the box depth to locate the box centre.

| RViz display | Topic | What to check |
|---|---|---|
| Image | `/eriche/target/debug_image` | Green outline and red centroid |
| Image | `/eriche/target/mask` | Yellow border appears white |
| PointStamped | `/eriche/target/point` | Camera X right, Y down, Z forward |
| PointStamped | `/eriche/target/point_base` | Robot X forward, Y left, Z up |
| Image | `/eriche/target/pose_debug` | Marked corner and `POSE OK` |
| Marker | `/eriche/target/box_marker` | Cube follows box orientation |
| Pose | `/eriche/target/pose_camera` | Box pose in `camera_color_optical_frame` |

Use **Best Effort** and **Volatile** for camera image displays. Set **History Length** to 1 for the point display. To inspect one measurement, run `ros2 topic echo /eriche/target/point_base --once`.

## Check the result before recording

1. Keep the robot stationary.
2. Compare the displayed point with a measurement from the same coordinate origin.
3. Move the box left. Robot Y should increase.
4. Raise the box. Robot Z should increase.
5. Turn the box. Check that the cube turns with it.
6. Remove the box from view. The cube should disappear after about 0.5 s. RViz can retain the last point.

Record the moving target, the detection image, and the RViz result. Include the method and measured errors in the lab report.

## Find a fault

| Indication | Check |
|---|---|
| Camera missing | Run `rs-enumerate-devices`. Check the USB connection. |
| Missing depth or XYZ | Check the aligned depth topic, color calibration, and synchronized image count in the detector log. Color, aligned depth, and calibration must match in size and frame. |
| Invalid depth | The detector accepts `16UC1` in millimetres or `32FC1` in metres. It rejects invalid samples and unsupported distortion. |
| Missing `base_link` | Check the mount publisher and the full transform chain. |
| Point appears stationary | Check for new messages on `/eriche/target/point`. The topic type must be `geometry_msgs/msg/PointStamped`. |
| Pose missing | Check the white patch, glare, border visibility, and box dimensions. |
| Slow display | Show only the pose image, cube, and one point. Check the input rate with `ros2 topic hz /camera/camera/color/image_raw`. |

Close RViz. Press **Ctrl+C** in each detector terminal. Stop the mount publisher. Stop the camera driver.

[RealSense driver](https://github.com/realsenseai/realsense-ros) · [ROS depth image units](https://reps.openrobotics.org/rep-0118/) · [ROS static transforms](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Static-Broadcaster-Py.html)
