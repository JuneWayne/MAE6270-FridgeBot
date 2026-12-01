# Set up the robot and base computers

[FridgeBot start menu](../../README.md)

Use Ubuntu with ROS 2 Jazzy. Install the Jazzy packages under `/opt/ros/jazzy` on each computer. [ROS 2 installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

1. Put this repository on both computers. For a new copy, run:

   ```bash
   git clone https://github.com/JuneWayne/MAE6270-FridgeBot.git
   ```

2. Connect both computers to the same robot Wi-Fi network. In VMware, use a bridged adapter on that network.
3. On the robot, use the wired Ethernet interface for the Velodyne. Set it to an unused address on the LiDAR subnet.
4. Open each terminal in the repository root. Use the actual folder name on that computer.

   ```bash
   cd ~/MAE6270-FridgeBot
   source ros_env.sh
   ```

The launch scripts load this environment. Source it yourself for direct `ros2` and `python3` commands. It sets `ROS_DOMAIN_ID=3`, sets discovery to `SUBNET`, and unsets `ROS_LOCALHOST_ONLY`.

## Install packages once

Run `sudo apt update` on each computer first. Install the packages for the task.

| Task | Computer | Command |
|---|---|---|
| Motor control | Robot | `sudo apt install python3-serial` |
| Joystick and RViz | Base | `sudo apt install ros-jazzy-joy ros-jazzy-rviz2` |
| Velodyne driver | Robot | `sudo apt install ros-jazzy-velodyne` |
| D435i RGB-D driver | Robot | `sudo apt install ros-jazzy-realsense2-camera` |
| RTAB-Map, odometry, and map export | Robot | `sudo apt install ros-jazzy-rtabmap-ros ros-jazzy-rtabmap ros-jazzy-nav2-map-server netpbm` |
| Week 13 navigation | Robot | `sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup python3-yaml` |

For the color camera and dashboard, install the packages listed in the [dashboard guide](../sensors/README.md#install-the-sensor-display-packages-once). Prepare the [Arduino firmware](../control/README.md#prepare-the-arduino) before first use.

## Check discovery

In a sourced terminal, run `ros2 topic list` on the robot and the base. If a topic appears only on the robot, check the base Wi-Fi adapter and ROS domain. If the lab uses a static peer, set `export ROS_STATIC_PEERS=172.16.0.5` in the base terminal before you start RViz or the dashboard. Use the robot's current Wi-Fi address. For the reverse direction, use the base Wi-Fi address on the robot.
