# FridgeBot

## Live navigation

FridgeBot uses ROS 2 Jazzy. SLAM Toolbox builds a new map during each run. Nav2 drives the robot to each selected waypoint.

1. Set up both computers. [Computer setup](docs/setup/README.md)
2. Check the LiDAR mount. [Mount settings](docs/navigation/README.md#check-the-lidar-mount)
3. Start the robot interfaces, Nav2, SLAM Toolbox, and RViz in order. [Terminal commands](docs/navigation/README.md#start-navigation)
4. Wait for **Home** and an active Nav2 navigator. [Startup checks](docs/navigation/README.md#check-the-live-map-and-home)
5. Select one waypoint at a time with **2D Goal Pose**. Wait for each waypoint label before selecting the next goal.
6. At the destination, start the autonomous return. [Return command](docs/navigation/README.md#return-to-home)

The robot visits the previous waypoints in reverse order. RViz shows **Home reached** at the end. [Recording and shutdown](docs/navigation/README.md#capture-the-rviz-screenshot) · [Nav2 tutorial comparison](docs/navigation/README.md#comparison-with-the-nav2-tutorial)

## Other procedures

| Task | Guide |
|---|---|
| Set up the Arduino or drive with the joystick | [Motor control](docs/control/README.md) |
| Display the camera image and LiDAR points | [Sensor dashboard](docs/sensors/README.md) |
| Make the two Week 12 maps | [RTAB-Map procedure](docs/mapping/README.md) |
| Detect the Week 11 box | [Box detection](coursework/week11_hw/README_week11.md) |

## Project folders

| Folder | Contents |
|---|---|
| `fridgebot/` | Drive, sensor, and navigation programs |
| `scripts/` | Startup and map export commands |
| `launch/`, `config/` | ROS launch files, parameters, and RViz views |
| `hardware/` | Arduino firmware |
| `docs/`, `tests/` | Operating guides and software tests |
| `coursework/` | Earlier labs, lectures, reports, and presentations |

Team members are Ethan Cao, Eric He, Ray Fang, and Katherine Craig.
