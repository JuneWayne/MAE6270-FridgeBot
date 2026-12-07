# Live navigation and autonomous return

SLAM Toolbox builds a new map from the live LiDAR scan. Nav2 uses this map for the outbound trip and the return trip.

## Prepare the robot

1. Complete the [computer setup](../setup/README.md).
2. Stop previous mapping, navigation, and joystick programs.
3. Connect Arduino board 0 at `/dev/ttyACM0`.
4. Connect the Velodyne VLP-16.
5. Switch on LiDAR power.
6. Compare the clocks on both computers before you start ROS. Use `date -u` on each computer. The team found a 5.85 s clock difference on the offline network. If the clocks differ, synchronize the base clock with the robot clock.

## Check the LiDAR mount

These are the launch defaults from `base_link` to `velodyne`. The physical mount still needs verification. [Robot launch file](../../launch/robot_interfaces.launch.xml)

| Position from the base origin | Rotation about the base axes |
|---|---|
| X forward = 0 m | Roll about X = 0 rad |
| Y left = 0 m | Pitch about Y = 0 rad |
| Z up = 0.96 m | Yaw about Z = 3.14159 rad (180°) |

1. Measure the position of the LiDAR scan origin from the `base_link` origin.
2. Check the direction of the sensor axes. The defaults assume a level sensor with its X axis toward the rear.
3. If a value differs, add the measured argument to the robot interface command below. Use metres and radians.

For example, a level sensor with its X axis toward the front uses `yaw:=0`. The robot radius is **0.35 m** in both costmaps. [Costmap settings](../../fridgebot/navigation/navigation_params.py)

## Start navigation

Switch on motor power. Open each terminal in the project folder. Run `source scripts/ros_env.sh` in each terminal. Keep all four programs open.

**Robot terminal 1 — Robot interfaces**

```bash
ros2 launch ./launch/robot_interfaces.launch.xml
```

**Robot terminal 2 — Nav2 and waypoint control**

```bash
bash scripts/start_navigation.sh
```

**Robot terminal 3 — Live SLAM**

Start SLAM after you start the Nav2 command. Nav2 needs the map transform from SLAM to complete startup.

```bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$PWD/config/slam.yaml" \
  use_sim_time:=false
```

**Base terminal — RViz**

You can open RViz before the map is ready. Keep RViz open while the robot starts.

```bash
rviz2 -d config/live_navigation.rviz
```

## Check the live map and Home

Keep the robot stationary until **Home** appears in RViz. **Home** is the first robot pose that the mission node records in the map frame.

Open robot terminal 4 in the project folder. Run `source scripts/ros_env.sh`. Use this terminal for the checks and the return command.

| Check | Expected result |
|---|---|
| `ros2 topic echo /scan --once --field header --qos-reliability best_effort` | A LiDAR scan header with frame `velodyne` |
| `ros2 topic echo /odom --once --field child_frame_id` | `base_link` |
| `ros2 topic info /map --verbose` | One publisher named `slam_toolbox` |
| `ros2 lifecycle get /bt_navigator` | `active` |
| `ros2 param get /slam_toolbox transform_timeout` | `1.5` seconds |
| `ros2 param get /controller_server controller_frequency` | `10.0` Hz |
| `ros2 param get /local_costmap/local_costmap robot_radius` | `0.35` |
| `ros2 param get /global_costmap/global_costmap robot_radius` | `0.35` |
| `ros2 run tf2_ros tf2_echo map base_link` | Robot position and orientation. Press **Ctrl+C** to end this check. |

## Drive to the destination

1. Start a screen recording of the RViz window before selecting the first waypoint.
2. Select **2D Goal Pose**.
3. Drag from a clear point on the live map in the desired final direction.
4. Wait for the numbered label. **W1** identifies the first reached waypoint.
5. Repeat steps 2 through 4 for each remaining waypoint.
6. At the destination, stop the recording.

## Return to Home

1. Start a second screen recording of the RViz window.
2. In robot terminal 4, run the return command once.

   ```bash
   ros2 service call /route/return std_srvs/srv/Trigger '{}'
   ```

3. Check for `success=True`. This indicates that the return has started.
4. Wait for **Home reached** in RViz.
5. Stop the recording.

For Home → W1 → W2 → W3, the return is W3 → W2 → W1 → Home. Nav2 plans each leg on the live map. If a leg fails, the sequence stops. Read the error in robot terminal 2. After correcting the cause, repeat the return command to retry that leg.

## Capture the RViz screenshot

1. Enable **Live SLAM map**.
2. Enable **Waypoints and trajectory**.
3. Capture all waypoint labels and both trajectories in one RViz screenshot.

Blue shows the measured outbound trajectory. Red shows the measured return trajectory. The green arrow shows the robot pose. **Planned path** shows the current Nav2 plan.

## Stop the run

If you need to cancel an active goal, use robot terminal 4.

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

1. Wait for the robot to stop.
2. If you need the final map, run `ros2 run nav2_map_server map_saver_cli -f ~/navigation_run1`. Use a new file name.
3. Press **Ctrl+C** in robot terminal 2.
4. Press **Ctrl+C** in robot terminal 3.
5. Press **Ctrl+C** in robot terminal 1.
6. Switch off motor power.
7. Close RViz.

## Check an odometry freeze

The team reached W6. During some legs, odometry stopped for up to 30 seconds. The LiDAR continued to send packets.

1. Before the next run, open two more robot terminals.
2. Run `source scripts/ros_env.sh` in each terminal.
3. Run `ros2 topic hz /velodyne_points` in the first terminal.
4. Run `ros2 topic hz /odom` in the second terminal.
5. During a freeze, compare the two streams. If both stop, check the LiDAR packets and the point-cloud converter. If points continue while odometry stops, read the ICP log in robot terminal 1.

## Test transform delay

Use the standalone grid search between navigation runs. Stop the robot interfaces, Nav2, and SLAM before the test. Keep the robot stationary.

1. In robot terminal 1, run `bash scripts/fridgebot-grid.sh interfaces`.
2. In robot terminal 2, run `bash scripts/fridgebot-grid.sh`. To continue a saved run, use `bash scripts/fridgebot-grid.sh resume`.
3. Read `results.csv` in the directory printed by the script. [Trial settings and results](../../PROJECT_MEMORY.md#transform-timing-tests)
4. Stop the test interfaces before you start normal navigation.

## Comparison with the Nav2 tutorial

The [Nav2 tutorial](https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/#tutorial-steps) uses ROS 2 Rolling. FridgeBot uses Jazzy.

| Tutorial step | FridgeBot configuration |
|---|---|
| Start the robot interfaces | The FridgeBot launch starts the motor interface, the LiDAR driver, the mount transform, and LiDAR odometry. [Launch file](../../launch/robot_interfaces.launch.xml) |
| Start Nav2 | The startup script applies the robot settings. The local launch uses the official `bringup_launch.py` with `use_localization:=False`. AMCL and the saved-map server stay off. The Jazzy launch omits `use_keepout_zones` and `use_speed_zones`. [Startup script](../../scripts/start_navigation.sh) · [Local launch](../../launch/navigation.launch.xml) · [Jazzy launch](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bringup/launch/bringup_launch.py) |
| Start SLAM | The official `online_async_launch.py` uses the robot clock. SLAM Toolbox reads `/scan` and publishes `/map` and the `map → odom` transform. [SLAM settings](../../config/slam.yaml) |
| Send a goal | The tutorial uses RViz or `/goal_pose`. The FridgeBot RViz view sends each click to `/route/waypoint`. The mission node calls `/navigate_to_pose` and records successful goals for `/route/return`. [RViz view](../../config/live_navigation.rviz) · [Mission node](../../fridgebot/navigation/waypoint_mission.py) |
