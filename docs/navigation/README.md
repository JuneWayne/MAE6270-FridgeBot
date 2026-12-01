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

<a id="start-five-robot-terminals"></a>

## Start Nav2 and send a goal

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

The mount arguments are `X Y Z YAW PITCH ROLL`. Measure from the `base_link` origin to the LiDAR scan origin. Use metres for position and radians for angles. The example assumes a centered, level mount at a height of 0.96 m. The 180° yaw assumes the LiDAR forward axis points toward the rear of the robot. The radius of 0.29 m assumes 29 cm from the center to the farthest part of this robot.

`manual` uses `~/slam_hw/lab3/lab3.yaml` and a radius of 0.29 m. The collision monitor transform tolerance is 0.8 s. Both costmap transform tolerances are 0.6 s. To change these values, use `bash nav13.sh manual MAP.yaml RADIUS --tf-wait SECONDS --costmap-wait SECONDS`. The existing `nav` command starts both groups automatically.

During path following, Nav2 counts a position change of more than 0.01 m as progress. The Jazzy default time limit is 10 s.

The controller runs at a target rate of 20 Hz. MPPI evaluates 1000 candidate paths per cycle. Candidate path visualization is off to reduce CPU load. RViz shows the planned path on `/plan`.

For a robot that stalls during a turn, use `bash nav13.sh manual --turn-rate 1.0` at step 5. This trial uses the Nav2 rotation shim. For a new path with a heading error above 45 degrees, the shim requests an in-place turn. It also controls the final turn at the goal. The target is 1.0 rad/s (about 57 degrees/s). The shim increases the command gradually and checks the costmap for collisions. MPPI controls the remaining path. Use `bash nav13.sh manual` to return to the original mode.

See the [Week 13 handoff](HANDOFF.md) for the test results and the open turn failure.

## Load the view and set the initial pose

Use **Global Options → Fixed Frame** = `map`. Enable **Saved lab map** for `/map`. Enable **Live laser scan** to see the scan against walls and doorways.

## Check the forward direction

Use this check if the robot appears to face backward. Keep the robot stationary.

1. In RViz, set **Fixed Frame** to `base_link`.
2. Add an **Axes** display. The red axis points forward.
3. Put a tall box in front of the robot. Use a box that reaches the scan height.
4. Move the box sideways. Identify its points on **Live laser scan**.
5. If the points appear in front, keep the mount yaw. Restore **Fixed Frame** to `map`. Set **2D Pose Estimate** in the actual heading.
6. If the points appear directly behind, stop terminal 3. If the LiDAR forward axis points toward the front of the robot, use zero yaw. Run `bash nav13.sh mount 0 0 0.96 0 0 0` in that terminal. Repeat the box test before you set the initial pose.

## Record the run and stop

**Planned path** shows the blue path on `/plan`. **Travelled trajectory** shows the red odometry arrows on `/odom`. For Week 13, record the RViz paths and the physical robot as it travels to the goal.

1. Cancel any active goal.
2. Wait for the robot to stop.
3. Stop the robot launches with **Ctrl+C**, starting with Nav2.
4. Switch off motor power.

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
