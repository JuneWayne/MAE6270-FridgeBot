# Navigate with a saved lab map

[FridgeBot start menu](../../README.md)

Use one exported 2D map for Week 13. The robot runs Nav2 and AMCL. The base runs RViz. AMCL uses the saved map and the live laser scan to estimate the robot pose. LiDAR odometry measures motion between poses.

## Prepare the robot

1. Complete the [computer and package setup](../setup/README.md#install-packages-once).
2. On the robot, put the map YAML beside its image. For the team's Velodyne run, use `~/slam_hw/lab3/lab3.yaml` and `lab3.pgm`. If you have only the database from this run, use `bash vlp16.sh export lab3`. [Map export](../mapping/README.md#6-save-the-results)
3. Stop any previous Nav2, mapping, or standalone odometry launch. Keep only one publisher for each transform.
4. Stop joystick control and queued motion commands. Nav2 will supply the velocity commands.
5. Connect the Arduino and LiDAR. Switch on motor and LiDAR power.
6. In each new terminal, run `cd ~/MAE6270-FridgeBot`. Before a direct `ros2` command, run `source ros_env.sh`.

## Start five robot terminals

Run one row per terminal, in order. Keep each terminal open. The commands use the team's lab3 measurements and odometry trial settings.

| Terminal | Command on robot computer | Check |
|---|---|---|
| 1. Motor interface | `bash start_robot.sh` | Wait for `Arduino: READY` or `Arduino: OK`. |
| 2. Velodyne | `bash nav13.sh lidar` | The driver supplies the cloud on `/velodyne_points` and the laser scan on `/scan`. |
| 3. LiDAR mount | `bash nav13.sh mount 0 0 0.96 3.14159 0 0` | This publishes the fixed transform from `base_link` to `velodyne`. Check the mounting assumptions below. |
| 4. Odometry | `bash nav13.sh odom --max-translation 0.8 --match-distance 0.3 --voxel-size 0.10` | Wait for successful ICP updates. Odometry publishes `/odom` and the transform from `odom` to `base_link`. |
| 5. Navigation | `bash nav13.sh manual` | Launch Nav2. Keep this terminal open. Start localization in the next section. |

The mount arguments are `X Y Z YAW PITCH ROLL`. Measure from the `base_link` origin to the LiDAR scan origin. Use metres for position and radians for angles. The example assumes a centered, level mount at a height of 0.96 m. The 180° yaw assumes the LiDAR forward axis points toward the rear of the robot. The radius of 0.29 m assumes 29 cm from the center to the farthest part of this robot.

`manual` uses `~/slam_hw/lab3/lab3.yaml` and a radius of 0.29 m. The collision monitor transform tolerance is 0.8 s. Both costmap transform tolerances are 0.6 s. To change these values, use `bash nav13.sh manual MAP.yaml RADIUS --tf-wait SECONDS --costmap-wait SECONDS`. The existing `nav` command starts both groups automatically.

During path following, Nav2 counts a position change of more than 0.01 m as progress. The Jazzy default time limit is 10 s.

See the [Week 13 handoff](HANDOFF.md) for the test results and the open turn failure.

## Load the view and set the initial pose

1. **Robot, separate terminal.** Run `bash nav13.sh localize` from the project folder.
2. Wait for `success=True`.
3. **Base, RViz terminal.** Run `bash nav13.sh view` from the project folder.
4. **RViz.** Set **Global Options → Fixed Frame** to `map`.
5. Enable **Saved lab map**. Check for **Map received** on `/map`.
6. Select **2D Pose Estimate**.
7. Click the robot's physical position on the map. Drag the arrow toward its physical front before releasing the button.
8. Enable **Live laser scan**. Check that the scan agrees with nearby walls and doorways.

## Check the forward direction

Use this check if the robot appears to face backward. Keep the robot stationary.

1. In RViz, set **Fixed Frame** to `base_link`.
2. Add an **Axes** display. The red axis points forward.
3. Put a tall box in front of the robot. Use a box that reaches the scan height.
4. Move the box sideways. Identify its points on **Live laser scan**.
5. If the points appear in front, keep the mount yaw. Restore **Fixed Frame** to `map`. Set **2D Pose Estimate** in the actual heading.
6. If the points appear directly behind, stop terminal 3. If the LiDAR forward axis points toward the front of the robot, use zero yaw. Run `bash nav13.sh mount 0 0 0.96 0 0 0` in that terminal. Repeat the box test before you set the initial pose.

## Send a goal and stop

1. **Robot, after the initial pose is set.** Run `bash nav13.sh navigate`. Wait for `success=True`.
2. **Base, RViz.** Select **2D Goal Pose**.
3. Click a nearby open location. Drag the arrow in the desired final heading.
4. Check **Planned path** for the blue path on `/plan`. Check **Travelled trajectory** for the red odometry arrows on `/odom` as the robot moves. For the Week 13 record, capture both in RViz and record the physical robot travelling to the goal.
5. At shutdown, cancel any active goal. Confirm the robot has stopped.
6. Stop the robot launches with **Ctrl+C**, starting with Nav2. Switch off motor power.

## Find a startup or motion problem

| Symptom | Action |
|---|---|
| No saved map in RViz | Check `ros2 param get /map_server yaml_filename` on the robot. For lab3 it should show `/home/victor/slam_hw/lab3/lab3.yaml`. If a different user's path appears, check for a second Nav2 launch. Read the first map server error. Verify the YAML's `image` entry. |
| The scan appears but the map frame is missing | Confirm the map server is active. Set the initial pose. Check `ros2 run tf2_ros tf2_echo map base_link` for changing timestamps. |
| Odometry cannot transform the scan cloud | Check `ros2 run tf2_ros tf2_echo base_link velodyne`. Verify the mount terminal is running. |
| Goal rejected or no path | Check the lifecycle states of `/planner_server` and `/bt_navigator`. Read the first failure in the Nav2 terminal. Run one Nav2 stack on the robot. |
| Blue path but collision monitor stops the robot | Read the first transform or sensor error. For future extrapolation on odometry, run `ros2 run tf2_ros tf2_monitor odom base_link` on the robot. Compare its delay with `ros2 topic hz /odom` and the ICP log at the stop. Keep the collision monitor enabled. |
| Blue path but wheels do not turn | Run `bash monitor_cmd_vel.sh`. Check for a nonzero velocity command. Check the motor interface for an Arduino reply. The navigation speed limits come from the [joystick settings](../../config/week8_joystick.yaml). |

[Return to the start menu](../../README.md)
