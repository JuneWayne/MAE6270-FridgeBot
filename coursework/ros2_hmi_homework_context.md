# ROS 2 HMI homework — handoff context

## Assignment

Course slides identify this as **MAE4270/6270 Experimental Robotics**. The task is to build a ROS 2 human–machine interface (HMI) for a physical pan-and-tilt servo setup.

Required behavior from the supplied slides:

1. Connect a USB camera and publish its live image through ROS 2.
2. Connect a physical gamepad and publish its input through ROS 2 (typically `/joy`).
3. Build a ROS 2-compatible GUI that displays the live camera image and visualizes physical gamepad input.
4. Add a **virtual gamepad** to the GUI (sliders, buttons, or joystick) for pan/tilt control.
5. Generate ROS 2 commands from the GUI to move the **physical pan-and-tilt servos through the Week 4 hardware interface**.

Submission: a **1–2 page PDF** with an actual `rqt_graph` screenshot of the ROS 2 node/topic flow and a brief description of the HMI implementation, plus a **short video** showing the GUI, live camera, physical gamepad input visualization, and GUI control of the physical servos.

The slides say the GUI method is flexible: a custom ROS 2 GUI node, ROS 2 rqt plugins, or another ROS 2-compatible interface are all acceptable. The example diagram shows a camera node publishing `/image`, a gamepad node publishing `/Joy`, a GUI node subscribing to those inputs and publishing pan/tilt commands, and a servo interface node forwarding commands to an Arduino/servo assembly. These topic labels are illustrative; verify the actual names and message types on the user's system.

## User environment and known status

- User is on Windows and has been using **Ubuntu under WSL** for ROS work. WSL USB connection has been unstable.
- ROS distribution: **ROS 2 Jazzy** (confirmed by user).
- The user has been guided to install Ubuntu-side packages for a USB camera, joystick, rqt graph, RViz, `cv_bridge`, PyQt5, and V4L utilities. **Installation completion has not been verified.**
- `usbipd-win` is present on Windows. A recent `usbipd list` showed the laptop **Integrated Camera** at BUSID `1-11`, but no connected external camera. A previously seen **HD Web Camera** appeared only under `Persisted`, meaning it was not connected at that check. A previously seen **Arduino Uno (COM3)** also appeared under `Persisted`, not `Connected`.
- The Week 4 hardware interface code, servo command topic/service, message type, servo ranges, camera model, and physical gamepad model have **not** been provided. Do not invent the interface or send an arbitrary servo command.
- This agent could run `usbipd list` in Windows but could not inspect the user's WSL distro directly because `wsl --list --verbose` returned access denied from the agent environment. Ask the user for Ubuntu terminal output when needed.

## Suggested architecture

```text
USB camera -> camera ROS node -> image topic -> HMI GUI
Physical gamepad -> joy_node -> /joy -> HMI GUI indicators
GUI virtual pan/tilt controls -> actual Week 4 command topic/service
    -> Week 4 hardware interface -> Arduino/controller -> physical servos
```

A small **Python/PyQt5 + rclpy** GUI is a practical option: image display, gamepad axes/buttons, pan and tilt sliders, Center button, and connection status. Use `cv_bridge` to display `sensor_msgs/msg/Image`. Publish exactly the command type expected by the Week 4 interface. Clamp controls to the hardware's known safe range, start centered, and test small movements. Coordinate ROS callbacks with the Qt event loop using signals or a timer.

## Recommended work order

1. **Verify external camera detection in Windows.** Have user plug it in and run `usbipd list`. Identify its current BUSID; do not assume `1-11` is the external camera. If using WSL, bind/attach that BUSID per Microsoft's USBIPD instructions. In Ubuntu, confirm `lsusb` and `/dev/video*`, then start the camera driver and verify the image topic has frames.
2. **Verify physical gamepad.** Attach it to WSL if needed, start `ros2 run joy joy_node`, and check that `ros2 topic echo /joy` changes as the controls move.
3. **Inspect Week 4 hardware interface.** Obtain its code/launch file or run `ros2 node list`, `ros2 topic list -t`, and `ros2 service list -t` while it is running. Use `ros2 topic info -v` and `ros2 interface show` to determine the exact command contract. Test only a small, safe movement.
4. **Implement GUI** and connect the verified camera, `/joy`, and servo command interface.
5. **Run the complete system**, confirm physical servo movement, capture an actual `rqt_graph` screenshot, then prepare the 1–2 page PDF and demonstration video.

## Candidate Jazzy packages/commands

These are candidate Ubuntu-side packages, not a claim that they are installed or appropriate for a specialized depth camera:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install \
  ros-jazzy-usb-cam \
  ros-jazzy-joy \
  ros-jazzy-rqt-graph \
  ros-jazzy-rviz2 \
  ros-jazzy-cv-bridge \
  python3-pyqt5 \
  v4l-utils
```

For a standard V4L USB webcam, `ros2 run usb_cam usb_cam_node_exe` is a starting point. Discover the actual published image topic with `ros2 topic list -t`; do not assume its name. A specialized camera may require its vendor's ROS driver.

## Immediate next step for the next agent

The user asked for concise, step-by-step help. Start by checking that the **external camera is now connected**. Request or run `usbipd list`, identify its BUSID, and guide its WSL attachment and `/dev/video*` verification before moving to the camera ROS node. Keep each step small and wait for its result before giving the next hardware-specific command.

## Sources previously consulted

- [Microsoft: Connect USB devices to WSL](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)
- [ROS Index: `usb_cam`](https://index.ros.org/p/usb_cam/)
- [ROS 2 Jazzy: `joy`](https://docs.ros.org/en/jazzy/p/joy/)
- [Ubuntu Desktop installation guide](https://ubuntu.com/desktop/docs/en/latest/tutorial/install-ubuntu-desktop/) (native Ubuntu is an alternative if WSL passthrough remains unstable)
