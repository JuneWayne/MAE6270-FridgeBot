# Camera and LiDAR dashboard

The robot computer runs the sensors. The base computer shows the camera image and the current LiDAR scan. Prepare each terminal in the project folder. [Computer setup](../setup/README.md#prepare-each-terminal)

## Install the sensor display packages once

Run `sudo apt update` on both computers.

| Computer | Install command |
|---|---|
| Robot | `sudo apt install python3-opencv python3-numpy ros-jazzy-cv-bridge ros-jazzy-velodyne v4l-utils` |
| Base | `sudo apt install python3-pyqt5 python3-numpy python3-pyqtgraph python3-opengl ros-jazzy-cv-bridge ros-jazzy-sensor-msgs-py` |

## Start the sensors

1. Connect the camera to the robot USB port.
2. Close other programs that use the camera.
3. Run `v4l2-ctl --list-devices` on the robot.
4. If you need LiDAR, connect the VLP-16 to the robot Ethernet port.
5. Switch on LiDAR power before starting its driver.

Run each required command in a separate terminal. Keep the terminals open.

| Terminal | Command | Expected result |
|---|---|---|
| Robot 1 | `bash scripts/start_camera.sh` | JPEG images on `/image_raw/compressed` |
| Robot 2 | `bash scripts/vlp16.sh lidar` | Point cloud on `/velodyne_points` |
| Base | `python3 -m fridgebot.sensors.fridgebot_dashboard` | Camera image on the left. LiDAR points on the right. |

The camera command uses `/dev/video6`, YUYV capture, and a limit of 10 frames per second. If the device path changes, pass the correct path as the first argument. For RealSense color and aligned depth, use the [D435i mapping procedure](../mapping/README.md#make-the-d435i-map).

## Use the display

| Control | Action |
|---|---|
| Left mouse drag | Rotate the LiDAR view |
| Middle mouse drag | Move the LiDAR view |
| Mouse wheel | Change magnification |
| **Reset 3D view** | Restore the initial view |
| **F11** / **Esc** | Enter / leave full screen |

The LiDAR grid uses metres. Its axes are X (red), Y (green), and Z (blue). The grid lies at Z = 0 in the sensor frame. The default grid extends 5 m from the origin. To extend it to 10 m, add `--ros-args -p lidar_view_radius_m:=10.0` to the dashboard command. Use the [manual controls](../control/README.md) to drive the robot.

## Use raw camera images

Use these two commands for raw images on `/image_raw`. Stop the previous camera and dashboard programs first.

| Computer | Command |
|---|---|
| Robot | `bash scripts/start_camera.sh /dev/video6 --fourcc YUYV --transport raw --fps 10` |
| Base | `python3 -m fridgebot.sensors.fridgebot_dashboard --ros-args -p camera_transport:=raw` |

For a different raw image topic, add `-p camera_topic:=/camera/image_raw` after `--ros-args`. Use the actual topic name from `ros2 topic list -t`.

## Check a blank display

1. On the base, run `ros2 topic info /image_raw/compressed --verbose` for the default camera mode.
2. For LiDAR, run `ros2 topic info /velodyne_points --verbose`.
3. Check for a publisher on each active sensor topic.
4. To check image delivery, run `ros2 topic echo /image_raw/compressed --once --field header --qos-reliability best_effort`.

If the base cannot find a publisher, check the robot program and network. If delivery stops, compare `ros2 topic hz /image_raw/compressed` on both computers. For a slower connection, add `--fps 5` after the camera device argument. The dashboard clears old data after two seconds.

Close the dashboard after use. Press **Ctrl+C** in each sensor terminal.
