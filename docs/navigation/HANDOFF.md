# Week 13 navigation handoff

**Status on 2026-11-30.** The operator confirmed that joystick control works. Nav2 completed several goals on earlier runs. On the latest runs, the first forward goal failed. At a turn, the operator saw no wheel motion. The cause of the autonomous stop is still open.

## Current setup

Use the [robot startup commands](README.md#start-five-robot-terminals) in order. Run [RViz on the base computer](README.md#load-the-view-and-set-the-initial-pose). The robot runs ROS 2 Jazzy, Velodyne ICP odometry, AMCL, and Nav2. AMCL uses the saved map at `/home/victor/slam_hw/lab3/lab3.yaml`.

| Setting | Current value |
|---|---|
| LiDAR mount relative to `base_link` | X and Y 0 m, Z 0.96 m, yaw 3.14159 rad, pitch and roll 0 rad |
| Nav2 costmap radius | 0.29 m |
| ICP odometry | Maximum translation 0.8 m, match distance 0.3 m, voxel size 0.10 m |
| Nav2 transform tolerances | `--tf-wait 0.8` for the collision monitor, `--costmap-wait 0.6` for both costmaps |

## Test results

- The robot failed the first goal with both odometry configurations. The trial used point-to-plane matching and a 1.0 m match distance. The operator then restored the odometry command above.
- An earlier log shows `Failed to make progress`, a local costmap clear, and a second path attempt. The operator reports about 20 s before recovery starts. The spin follows the failure.
- An earlier run also logged `Robot to stop due to invalid source` and a late `odom` to `base_link` transform. Evidence from the latest stop does not establish the same cause.

## Next investigation

Use the first failed **autonomous turn** as the reference. Compare `/cmd_vel_smoothed` (collision monitor input), `/cmd_vel` (motor interface input), and the collision monitor log at the same time. Compare the turn request in `angular.z` before recovery starts.

- If the monitor receives a turn request and reports an invalid source, trace the scan time and its transform. Keep collision protection active.
- If a sustained turn request reaches the motor interface and both wheels stay still, inspect the calculated left and right drive values and the Arduino replies. An Arduino `OK` confirms receipt of a command. Wheel motion requires separate evidence.

Keep the investigation on the autonomous command path. Joystick operation is already confirmed. [Nav2 launcher](../../nav13.sh) · [ICP launcher](../../vlp16.sh) · [Motor interface](../../wheel_control/motor_interface.py)
