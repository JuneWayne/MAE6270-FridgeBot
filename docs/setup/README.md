# Computer setup

Use Ubuntu with ROS 2 Jazzy on both computers. [ROS 2 installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

1. Use the `refactored-main` branch on both computers. For a new copy, run `git clone --branch refactored-main https://github.com/JuneWayne/MAE6270-FridgeBot.git`.
2. Connect both computers to the robot Wi-Fi network.
3. If you use VMware, select a bridged network adapter.
4. Connect the robot Ethernet port to the Velodyne LiDAR.
5. Set the Ethernet interface to an unused address on the LiDAR subnet.

## Install packages once

Run `sudo apt update` on each computer. Install the packages for your task.

| Computer | Task | Command |
|---|---|---|
| Robot | Motor control | `sudo apt install python3-serial` |
| Robot | Velodyne LiDAR | `sudo apt install ros-jazzy-velodyne` |
| Robot | Live navigation | `sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-rtabmap-odom python3-yaml` |
| Robot | D435i camera driver | `sudo apt install ros-jazzy-realsense2-camera` |
| Robot | Week 12 mapping and export | `sudo apt install ros-jazzy-rtabmap-ros ros-jazzy-rtabmap ros-jazzy-nav2-map-server netpbm` |
| Base | Joystick and RViz | `sudo apt install ros-jazzy-joy ros-jazzy-rviz2` |

For live navigation, use the robot packages for motor control, Velodyne LiDAR, and navigation. Install RViz on the base computer. [Dashboard packages](../sensors/README.md#install-the-sensor-display-packages-once) · [Arduino firmware](../control/README.md#prepare-the-arduino)

## Prepare each terminal

1. Open the project folder. On this computer, use `cd ~/human_machine_interface`. A new clone normally uses `MAE6270-FridgeBot`.
2. Run `source scripts/ros_env.sh`.

The script selects Jazzy, ROS domain 3, and subnet discovery. Run subsequent commands from this folder unless the guide specifies another folder.

## Check the network

1. Start the required sensor on the robot.
2. Run `ros2 topic list` on the robot.
3. Run `ros2 topic list` on the base.
4. If the sensor topic appears only on the robot, check the Wi-Fi connection and ROS domain.

If the lab uses static peers, set `ROS_STATIC_PEERS` to the other computer's Wi-Fi address before starting ROS programs. For example, use `export ROS_STATIC_PEERS=172.16.0.5` on the base only if that is the robot address.
