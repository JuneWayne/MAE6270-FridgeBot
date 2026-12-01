# FridgeBot startup

Connect both computers to the robot Wi-Fi network. Use a separate terminal for each startup command. In each terminal, open the project folder:

```bash
cd ~/MAE6270-FridgeBot
```

## Make a map (SLAM)

Choose one sensor column. Run its commands from top to bottom. Use a new run name for each map.

| Computer | Velodyne VLP-16 | RealSense D435i |
|---|---|---|
| Robot | `bash start_robot.sh` | `bash start_robot.sh` |
| Robot | `bash vlp16.sh lidar` | `bash d435i.sh camera` |
| Robot | `bash vlp16.sh map lab4 --max-translation 0.8` | `bash d435i.sh map lab4` |
| Base | `bash vlp16.sh view` | `bash d435i.sh view` |
| Base | `bash start_base.sh` | `bash start_base.sh` |

Drive with the joystick. The Arduino controls the motors. LiDAR odometry matches laser scans to estimate motion. Camera odometry uses color features and aligned depth. RTAB-Map uses the motion estimate to build the map. RViz shows the map.

At the end of the run, stop the robot. Press **Ctrl+C** in the mapper terminal. Wait for the prompt. Export the grid on the robot with `bash vlp16.sh export lab4` or `bash d435i.sh export lab4`.

## Navigate on a saved map (Nav2)

Start with the previous launches stopped. Run the rows in order. This example uses the saved `lab3` map and a robot radius of 0.29 m.

| Computer | Command | Function |
|---|---|---|
| Robot | `bash start_robot.sh` | Convert velocity commands to wheel commands for the Arduino. |
| Robot | `bash nav13.sh lidar` | Read the Velodyne scans. |
| Robot | `bash nav13.sh mount 0 0 0.96 3.14159 0 0` | Set the LiDAR position and direction on the robot. |
| Robot | `bash nav13.sh odom --max-translation 0.8 --match-distance 0.3 --voxel-size 0.10` | Estimate robot motion from the scans. |
| Robot | `bash nav13.sh manual` | Launch Nav2 for lab3. Keep this terminal open. |
| Robot, separate terminal | `bash nav13.sh localize` | Start the map server and AMCL. Wait for `success=True`. |
| Base | `bash nav13.sh view` | Show the saved map, live scan, and path in RViz. |

The mount command assumes a centered, level LiDAR with its scan center 0.96 m above the base origin. The 180° yaw assumes the LiDAR forward axis points toward the rear of the robot. [Check the LiDAR direction](docs/navigation/README.md#check-the-forward-direction).

1. In RViz, wait for **Saved lab map**.
2. Use **2D Pose Estimate** to mark the robot position.
3. Drag the arrow toward the physical front of the robot.
4. On the robot, run `bash nav13.sh navigate`.
5. Wait for `success=True`.
6. Use **2D Goal Pose** to select a destination in open space.

**Current status.** Joystick control works. Nav2 completed goals in earlier runs. In the latest run, the wheels stayed still at turns. See the [Week 13 handoff](docs/navigation/HANDOFF.md).

## Guides

[Setup](docs/setup/README.md) · [Motors and joystick](docs/control/README.md) · [Camera and LiDAR dashboard](docs/sensors/README.md) · [Mapping and export](docs/mapping/README.md) · [Navigation](docs/navigation/README.md) · [Box detection](week11_hw/README_week11.md)

Team members: Ethan Cao, Eric He, Ray Fang, and Katherine Craig.
