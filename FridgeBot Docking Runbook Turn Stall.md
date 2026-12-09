# FridgeBot Docking Runbook: Turn Stall

Dec 8, 2026 · @Bingxuan He

## Goal and current status

The docking script fails at its first turn with `Turn stopped: no measured rotation`. Your job is to find whether the robot is not turning (motor drive too weak) or turning without odometry seeing it (ICP odometry problem), apply the matching fix, and complete one full docking run.

The script is `coursework/week11_hw/camera_dock_v2.py` on the robot PC. One `--drive` run must:

1. Find the brown hanging panel with the D435i camera, from about 1.1–2 m, up to 45° to either side.
2. Turn and drive onto the panel's centre line, facing it square-on.
3. Approach and stop with the front bumper 15 cm from the panel (`--gap 0.15`).
4. Pause 3 s, then reverse every recorded move back to the start position and heading.

**Last run (Dec 8, 9:00 p.m.):** the panel was measured correctly (bumper gap 1.131 m, 0.119 m left, bearing +5.1°, face turned +3.1°, width 0.37 m). The script printed `Aligning to the panel centre line`, then stopped with `Turn stopped: no measured rotation`. A run at 8:08 p.m. completed the same alignment turns, so the failure is new or intermittent. Whether the robot physically moved during the 9:00 p.m. attempt is unknown.

## System context

Everything runs on the robot PC: user `victor`, IP `172.16.0.5`, ROS 2 Jazzy, repository `~/MAE6270-FridgeBot`. **Every terminal must first run** `cd ~/MAE6270-FridgeBot && source scripts/ros_env.sh` (sets `ROS_DOMAIN_ID=3`). A terminal without it sees no robot topics.

| Terminal | Command | Healthy output |
| --- | --- | --- |
| T1 robot interfaces | `ros2 launch ./launch/robot_interfaces.launch.xml` | Repeated `icp_odometry ... Odom: ratio=0.7...` lines |
| T2 camera | `ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true align_depth.enable:=true rgb_camera.color_profile:=640x480x15 depth_module.depth_profile:=640x480x15` | Aligned depth at about 14 Hz |
| T3 checks | `ros2 topic hz /odom`, `ros2 topic info /cmd_vel` | `/odom` 7–10 Hz; `/cmd_vel` 0 publishers, 1 subscriber |
| T4 docking | `cd coursework/week11_hw && python3 camera_dock_v2.py ...` | See success criteria |

T1 starts the Arduino motor interface (`/cmd_vel` subscriber), the Velodyne VLP-16, the LiDAR mount transform and RTAB-Map ICP odometry (`/odom`, `odom` to `base_link`). ICP is launched with `publish_null_when_lost = true`, so when it loses track it keeps publishing messages with an invalid (null) pose.

The motor interface (`fridgebot/drive/motor_interface.py`) is open-loop. It raises any non-zero wheel request to a minimum drive: **85 when turning in place**, 50 otherwise, out of 340. A floor test on Dec 5 found 0.3 rad/s does not turn the robot (drive about 53), 0.5 rad/s turns slowly (about 88), 1.0 rad/s turns fast.

Key settings at the top of `camera_dock_v2.py`:

| Constant | Value | Meaning |
| --- | --- | --- |
| `TURN_SPEED` | 0.40 rad/s | Requested in-place turn rate |
| `TURN_LEAD` / `TURN_TOLERANCE` | 3° / 1.5° | Stop early by 3°; accept within 1.5° |
| `DRIVE_SPEED` | 0.06 m/s | Requested straight speed (runs faster because of the minimum drive) |
| `ODOM_MAX_AGE` / `ODOM_WAIT` | 0.5 s / 3 s | Pause if `/odom` is older than 0.5 s; give up after 3 s |
| `MOVES_PATH` | `~/.fridgebot_dock_moves.json` | Recorded moves, used by `--undock` |

The stall check is in `Robot.rotate()`: if the measured heading changes by less than 0.5° for 2 s while turning, it raises `Turn stopped: no measured rotation`.
