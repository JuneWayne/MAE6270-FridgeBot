# FridgeBot startup

Connect both computers to the robot Wi-Fi network. Keep each long-running process in its own terminal. In each terminal, open the project folder:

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

Run these steps in order from the project folder. Keep robot terminals 1 through 5 open. Use robot terminal 6 for both `localize` and `navigate`.

| Step | Where | Action |
|---|---|---|
| 1 | Robot 1 | Run `bash start_robot.sh` to start the motor interface. |
| 2 | Robot 2 | Run `bash nav13.sh lidar` to start the Velodyne. |
| 3 | Robot 3 | Run `bash nav13.sh mount 0 0 0.96 3.14159 0 0` to set the LiDAR mount transform. |
| 4 | Robot 4 | Run `bash nav13.sh odom --max-translation 0.8 --match-distance 0.3 --voxel-size 0.10` to start odometry. |
| 5 | Robot 5 | Run `bash nav13.sh manual` to launch Nav2 for the saved lab3 map. |
| 6 | Robot 6 | Run **`bash nav13.sh localize`** to activate the map server and AMCL. |
| 7 | Robot 6 | Wait for `success=True`. |
| 8 | Base terminal | Run `bash nav13.sh view` if the navigation view is closed. |
| 9 | Base RViz | Select **2D Pose Estimate** when the saved map appears. |
| 10 | Base RViz | Drag from the robot’s position toward its physical front. |
| 11 | Robot 6 | Run **`bash nav13.sh navigate`** to activate the navigation action servers. |
| 12 | Robot 6 | Wait for `success=True`. |
| 13 | Base RViz | Select **2D Goal Pose**. |
| 14 | Base RViz | Drag from the destination in the desired final direction. |

**Already set the initial pose in this session?** If `localize` returned `success=True` and AMCL printed `Setting pose`, continue at step 11.

See the mount assumptions and RViz settings in the [navigation guide](docs/navigation/README.md).

**Current status.** Joystick control works. Nav2 completed goals in earlier runs. In the latest run, the wheels stayed still at turns. See the [Week 13 handoff](docs/navigation/HANDOFF.md).

## Guides

[Setup](docs/setup/README.md) · [Motors and joystick](docs/control/README.md) · [Camera and LiDAR dashboard](docs/sensors/README.md) · [Mapping and export](docs/mapping/README.md) · [Navigation](docs/navigation/README.md) · [Box detection](week11_hw/README_week11.md)

Team members: Ethan Cao, Eric He, Ray Fang, and Katherine Craig.
