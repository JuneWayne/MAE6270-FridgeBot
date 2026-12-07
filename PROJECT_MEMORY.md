# FridgeBot project handoff

**Status on 7 December 2026.** The team drove from Home through six clicked waypoints on a new map. Odometry sometimes stopped for up to 30 seconds. Autonomous return passed local software tests. A physical return and autonomous docking remain open. [Team run report](<Week 13 Homework - Team 3.docx>)

## Repeat the team's outbound run

Use branch `refactored-main` on both computers. Check the active settings in step 2 and step 3 below. Keep the robot's working files when comparing copies.

1. Connect both computers to the robot Wi-Fi.
2. Connect the powered VLP-16 to the robot computer by Ethernet.
3. Connect the motor Arduino at `/dev/ttyACM0`.
4. Switch on motor power.
5. Stop any previous robot launch, joystick driver, or grid search.
6. Check that the robot and base clocks agree before starting ROS.
7. Open the repository folder in each terminal.
8. Run `source scripts/ros_env.sh` in each terminal. This selects Jazzy and ROS domain 3.

Run one command per terminal. Keep each program open.

| Terminal | Command |
|---|---|
| Robot 1 | `ros2 launch ./launch/robot_interfaces.launch.xml` |
| Robot 2 | `bash scripts/start_navigation.sh` |
| Robot 3 | `ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PWD/config/slam.yaml" use_sim_time:=false` |
| Base | `rviz2 -d config/live_navigation.rviz` |

Robot 1 starts the motors, LiDAR driver, mount transform, and ICP odometry. Start only one motor interface. Robot 2 can wait for Robot 3 during startup. The base needs RViz and the matching view file. SLAM Toolbox runs on the robot. [Package installation](docs/setup/README.md#install-packages-once)

1. In a fourth robot terminal, check `ros2 lifecycle get /bt_navigator`. Expect `active`.
2. Check `ros2 param get /slam_toolbox transform_timeout`. Expect `1.5`.
3. Check `ros2 param get /controller_server controller_frequency`. Expect `10.0`.
4. Wait for the live map and **Home** in RViz.
5. Use **2D Goal Pose** to select one reachable point and its final heading.
6. Wait for the waypoint label before the next click. A failed goal gets no label.

## Navigation and hardware settings

| Part | Configuration |
|---|---|
| Mapping | Online asynchronous SLAM Toolbox. Input `/scan`. Output `/map` and `map → odom`. Each mission builds a new map. AMCL and the saved-map server stay off. |
| SLAM timing | Transform timeout 1.5 s. Transform publication period 0.02 s. Map update interval 5 s. Grid resolution 0.05 m. |
| Odometry | RTAB-Map ICP reads `/velodyne_points`. It publishes `/odom` and `odom → base_link`. The local launch uses planar motion, a 0.10 m voxel, 0.30 m correspondence distance, and 0.80 m maximum translation. The report gives no winning voxel size. |
| Geometry | Robot radius 0.35 m in both costmaps. The `base_link → velodyne` launch defaults are XYZ = (0, 0, 0.96) m and roll, pitch, yaw = (0, 0, 3.14159) rad. Check the physical mount if it has moved. |
| Controller | MPPI at 10 Hz. Speed limits 0.25 m/s and 0.8 rad/s. Batch size 500. Model step 0.1 s. Prediction length 28 steps. Goal tolerances 0.20 m and 0.50 rad. |
| Drive | Controller sends `/cmd_vel_nav`. The velocity smoother sends `/cmd_vel_smoothed`. The collision monitor sends `/cmd_vel`. The motor interface reads `Twist` from this final topic. Minimum drive is 85 for an in-place turn and 50 for other motion. A stopped wheel receives zero. |
| Waypoints | RViz sends `/route/waypoint`. The mission node calls `/navigate_to_pose`. It stores Home and each successful goal in memory. Keep the mission running until the return ends. |

The team report identifies three files with tuning changes. This checkout includes the reported values. Thirteen motor tests and three waypoint tests passed locally. The tests used a simulated serial port and mission callbacks. [SLAM](config/slam.yaml) · [Motor interface](fridgebot/drive/motor_interface.py) · [Nav2 settings](fridgebot/navigation/navigation_params.py)

## Faults seen in the lab

| Observation | What the team found |
|---|---|
| Every goal failed with future extrapolation | The base clock was 5.85 s ahead. The team set the base clock from the robot over SSH. They disabled automatic time sync on the offline network. Restore automatic sync after the offline session if you disabled it. |
| RViz showed no map or TF | The base used domain 0. The team set domain 3 in the base shell startup. They also copied the matching RViz view and used the live-SLAM code from the robot. |
| SLAM could not compute the odometry pose | A path typo loaded defaults for `base_footprint`. The project YAML selects `base_link`. |
| Controller aborted shortly after motion began | The team measured a late `map → odom` transform. They increased `transform_timeout` first to 0.5 s and then to 1.5 s. |
| Small turn commands produced no motion | The team measured a motor dead zone and added the minimum drive values above. |
| Robot overshot goals and used a full CPU core | The team reduced speed, controller rate, and MPPI batch size. At 10 Hz the controller needed a 0.1 s model step to start. |
| Motor interface could not lock the serial port | Another process held `/dev/ttyACM0`. Close the previous motor interface before starting Robot 1. |
| Odometry stopped during some goals | Raw LiDAR packets continued at about 9.9 Hz. During the next freeze, watch `ros2 topic hz /velodyne_points` and `ros2 topic hz /odom` in separate robot terminals. If clouds stop, inspect the converter and its input. If clouds continue, inspect ICP. The proposed ICP reset setting has no physical test result. |

## Transform timing tests

An earlier 10-second check received a 343 × 304 map. It counted one distinct `map → odom` timestamp and 39 distinct `odom → base_link` timestamps. Scans were arriving. The map transform timestamp stalled during that check. A separate 3 Hz scan test produced repeated odometry pose errors.

The optional stationary grid search tests ten voxel sizes (0.05–0.50 m) and ten SLAM timeouts (0.10–1.00 s). Stop normal navigation before the sweep. Use `bash scripts/fridgebot-grid.sh interfaces` in robot terminal 1. Use `bash scripts/fridgebot-grid.sh` in robot terminal 2. To continue an earlier run with the same settings, use `bash scripts/fridgebot-grid.sh resume` in terminal 2. Use `bash scripts/fridgebot-grid.sh diagnose` to check both transform timestamps and map reception during a trial.

Each full trial has 10 s for startup and 30 s for measurement. Results go to `~/tf-sweep-*/results.csv`. Invalid trials have no score. The first reported change in output occurred at trial 21 (0.15 m voxel, 0.10 s timeout on the default grid). No final ranking was supplied. The printed p95 is in **milliseconds**. For 95% of samples, the larger absolute timestamp error of the two transforms was at or below that value. Use `input_abs_p95_ms` to compare input age when changing the timeout. A stationary score alone cannot establish tracking during a turn.

## Finish the final demonstration

1. **Verify reverse return.** Drive Home → W1 → W2. At W2, call `ros2 service call /route/return std_srvs/srv/Trigger '{}'`. Expect W1 → Home. A successful service reply means the sequence started. **Home reached** means it finished. After a failed leg, correct the fault and call the service again to retry that leg. [Mission code](fridgebot/navigation/waypoint_mission.py)
2. **Reach the transition point.** Make the last clicked waypoint face the actual docking station. The report does not identify W6 as the transition point.
3. **Implement docking.** Measure the required final robot pose relative to the target. The existing RealSense detector expects a marked box with a yellow border and a white patch. Verify the actual target. Connect target detection, alignment, approach, and stopping. The repository has no demonstrated station-specific docking maneuver. [Camera and pose code](coursework/week11_hw/README_week11.md)
4. **Connect docking to return.** After docking, clear the station and regain the transition point. The current return starts with the previous waypoint because it assumes the last clicked waypoint is the robot's current position.
5. **Capture the evidence.** The team has an outbound video and an outbound RViz screenshot. Some goals took two or three attempts. Record a clean outbound run and the physical return. Capture all waypoint labels, the blue outbound path, and the red return path in one RViz screenshot. Add the observed results to the team's report. Demonstrate docking as required by the final-project slides.
