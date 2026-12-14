# FridgeBot: Final Project Documentation

**Course:** MAE 4270/6270 Experimental Robotics, University of Virginia
**Team 3:** Ethan Cao, Eric He, Ray Fang, Katherine Craig
**Repository:** <https://github.com/JuneWayne/MAE6270-FridgeBot>, branch `refactored-main`
**Period covered:** November 20 to December 9, 2026
**Written:** December 9, 2026. **Updated:** December 14, 2026 (grid search analysis, LiDAR height fix)

---

## 0. How to use this document

This document records the full FridgeBot experiment:

- the system architecture (nodes, topics, transforms, services)
- LiDAR odometry and the parameter grid search
- live-SLAM waypoint navigation and its timing fixes
- vision-based docking and the experiments that made it work
- the joined mission: waypoints, then docking, then the route return

It is written for two readers:

1. **Another agent** that must understand the system and continue the work. Section 3 (architecture), Section 12 (open issues) and Section 14 (file index) are the main entry points.
2. **The team**, to build the final presentation. Section 13 gives a slide-by-slide outline with the figures and numbers to use.

**Status labels used in this document**

| Label | Meaning |
|---|---|
| **Verified** | Measured on the robot, or read from code or logs on the robot PC |
| **Untested** | Written and checked offline, but not yet run on the robot |

---

## 1. Project summary

### 1.1 Goal

FridgeBot is a differential-drive robot. The final task has three parts:

1. **Waypoint navigation.** An operator at a base PC clicks waypoints on a live map. The map is built during the run, with no saved map.
2. **Autonomous docking.** At the last waypoint, the robot finds a brown hanging board with its camera. It aligns with the centre of the board and stops with the front bumper about 10 cm from the board. The board hangs in an aluminium frame, and metal frame legs stand on each side, so the robot must arrive centred, or a wheel hits a leg.
3. **Autonomous return.** The robot backs out of the dock and drives the waypoints in reverse order back to Home.

### 1.2 Outcome

| Part | Result | Status |
|---|---|---|
| Live SLAM map and waypoint navigation | Home through 7 waypoints (about 7 m) on a live map from the base PC | Verified |
| Docking alone | 7 runs with no contact. Bumper gap 0.09–0.10 m. Centred within 0.5–2.7 cm at the hand-off | Verified |
| Docking with Nav2, SLAM and the camera all running | 3 full missions passed (docked 1.3, 2.2 and 1.3 cm off the centre line) | Verified |
| Cancel, undo and return from the base PC | Passed two times | Verified |
| Long route return after docking (operator test, Dec 8, 11 p.m.) | Docking passed (2.4 cm off the centre line). The return to W6 moved forward and backward, and the operator stopped it | Verified failure; fix **Untested** |
| Fixes from that operator test (Section 8.5) | Written, offline-tested | **Untested** on the robot |

### 1.3 Main results in one list

- ICP odometry works only with a voxel size of 0.15 m or larger on this CPU. Sizes 0.05 m and 0.10 m failed in 20 of 20 grid-search trials. SLAM keeps up only from 0.25 m (data age about 200 ms). At 0.20 m, the robot's current value, SLAM lags 0.8–8 s. `transform_timeout` does not make data fresher: it only post-dates the transform stamp.
- The LiDAR now also gives a scan of every height from 0.10 m to 1.0 m (`/scan_low`, from `pointcloud_to_laserscan`), not only the single ring at 0.96 m.
- Waypoint goals stopped failing after these fixes: synchronised clocks, `transform_timeout` raised from 0 to 0.5, then 1.5, then 2.5 s, and `restamp_tf: true` in SLAM Toolbox.
- Docking became reliable after these changes:
  - a perception pipeline based on colour, a fitted plane and the board edges
  - a calibrated camera mount (the old offset put the robot 9 cm left of centre)
  - a turn and drive controller that steps up the command when the robot does not move ("breakaway boost")
  - a final check before the blind leg that backs up the robot if it is not centred

---

## 2. Platform

| Item | Value |
|---|---|
| Robot PC | Lenovo ThinkPad X280, Ubuntu 24.04, ROS 2 Jazzy |
| Base PC | ROG Zephyrus G16, Ubuntu, ROS 2 Jazzy |
| ROS network | `ROS_DOMAIN_ID=3`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, set by `scripts/ros_env.sh`. Default middleware (Fast DDS) |
| LiDAR | Velodyne VLP-16 at `192.168.1.103`, 600 rpm (about 10 Hz), sends to `255.255.255.255:2368`. Mounted at 0.96 m height and turned 180° (yaw = 3.14159) |
| Depth camera | Intel RealSense D435i, run at 640×480 and 15 fps, colour and depth aligned |
| Drive | Arduino motor controller on `/dev/ttyACM0` (USB serial). Open loop, with no wheel encoders. Front casters |
| Odometry | RTAB-Map `icp_odometry` on the 3D LiDAR cloud |
| Mapping | SLAM Toolbox, online asynchronous mode, on the 2D `/scan` |
| Navigation | Nav2 (Jazzy) with the MPPI controller, without AMCL (`use_localization:=False`) |

**CPU is the shared limit.** The ThinkPad runs ICP, SLAM, Nav2, the camera driver and docking at the same time. Many decisions in this document (camera at 640×480×15, voxel size 0.20 m, controller at 10 Hz, MPPI batch size 500) keep the CPU free enough for odometry.

Measured with everything running (Dec 8): CPU 77 % idle, `/odom` message age below 0.35 s, aligned depth at 13 fps.

---

## 3. System architecture

### 3.1 Launch structure (robot PC)

The robot runs three terminals, in this order. The base PC runs RViz and rqt.

| Terminal | Command | Starts |
|---|---|---|
| T1 | `ros2 launch ./launch/robot_interfaces.launch.xml` | Motor interface, LiDAR mount transform, Velodyne driver, cloud converter, laser scan node, ICP odometry |
| T2 | `bash scripts/start_navigation.sh` | Nav2 (all servers), `waypoint_mission`, `dock_mission`, RealSense camera |
| T3 | `ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PWD/config/slam.yaml" use_sim_time:=false` | SLAM Toolbox |
| T4 | `ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node` with the arguments in Section 5.2 (also in `robopc_commands.txt`) | Multi-height scan `/scan_low` |
| Base | `rviz2 -d config/live_navigation.rviz` and `rqt` | Map view, **2D Goal Pose** tool, Service Caller |

`start_navigation.sh` first runs `fridgebot/navigation/navigation_params.py`. That script reads the installed `nav2_params.yaml`, applies the robot settings and writes a temporary file. Then it starts `launch/navigation.launch.xml` with that file. Extra arguments pass through to the launch file, for example `camera:=false` or `dock_gap:=0.11`.

### 3.2 Node and topic graph

```mermaid
flowchart LR
  subgraph HW[Hardware]
    VLP[VLP-16 LiDAR]
    CAM[D435i camera]
    ARD[Arduino motors]
  end

  subgraph T1[T1: robot_interfaces.launch.xml]
    VDRV[velodyne_driver_node]
    VTF[velodyne_transform_node]
    VSCAN[velodyne_laserscan_node]
    ICP[icp_odometry]
    MNT[lidar_mount static TF]
    MOT[motor_interface]
  end

  subgraph T3[T3: SLAM]
    SLAM[slam_toolbox]
  end

  subgraph T4[T4: height scan]
    P2L[pointcloud_to_laserscan_node]
  end

  subgraph T2[T2: navigation.launch.xml]
    BT[bt_navigator]
    PLN[planner_server]
    CTL[controller_server MPPI]
    VS[velocity_smoother]
    CM[collision_monitor]
    BEH[behavior_server]
    WM[waypoint_mission]
    DM[dock_mission]
    RS[camera/camera realsense2_camera]
    DOCK[camera_panel_dock<br/>camera_dock_v2.py, child process]
  end

  subgraph BASE[Base PC]
    RVIZ[RViz2]
    RQT[rqt Service Caller]
  end

  VLP -- UDP packets --> VDRV
  VDRV -- /velodyne_packets --> VTF
  VTF -- /velodyne_points --> ICP
  VTF -- /velodyne_points --> VSCAN
  VTF -- /velodyne_points --> P2L
  P2L -- /scan_low --> RVIZ
  VSCAN -- /scan --> SLAM
  VSCAN -- /scan --> CTL
  VSCAN -- /scan --> CM
  ICP -- /odom + TF odom→base_link --> CTL
  SLAM -- /map + TF map→odom --> PLN
  RVIZ -- /route/waypoint --> WM
  WM -- action /navigate_to_pose --> BT
  BT --> PLN
  BT --> CTL
  BT --> BEH
  CTL -- /cmd_vel_nav --> VS
  BEH -- /cmd_vel_nav --> VS
  VS -- /cmd_vel_smoothed --> CM
  CM -- /cmd_vel --> MOT
  MOT -- USB serial --> ARD
  CAM --> RS
  RS -- color + aligned depth + camera_info --> DOCK
  ICP -- /odom --> DOCK
  DOCK -- /cmd_vel --> MOT
  RQT -- /route/dock_and_return --> DM
  DM -- starts --> DOCK
  DM -- /route/return --> WM
  DM -- set_parameters: white balance --> RS
  DM -- /route/dock_status --> RQT
  WM -- /route/display --> RVIZ
  SLAM -- /map --> RVIZ
```

### 3.3 Transform tree

```mermaid
flowchart TD
  map -->|slam_toolbox, map→odom| odom
  odom -->|icp_odometry, odom→base_link| base_link
  base_link -->|lidar_mount static: z 0.96 m, yaw 180°| velodyne
  base_link -.->|not in TF; fixed in camera_dock_v2.py: CAM_X 0.30, CAM_Y 0.05, yaw 1.6°| camera
```

- `map → odom` comes from SLAM Toolbox. It corrects odometry drift with scan matching.
- `odom → base_link` comes from ICP odometry, at about 8–10 Hz.
- `base_link → velodyne` is static. The LiDAR is mounted backward, so yaw = π.
- The camera is **not** in the TF tree. `camera_dock_v2.py` converts camera points to the robot frame with its own calibrated constants (Section 7.6).

### 3.4 Per-node interfaces

| Node | Package or file | Subscribes | Publishes | Services and actions |
|---|---|---|---|---|
| `velodyne_driver_node` | `velodyne` | UDP 2368 | `/velodyne_packets` | — |
| `velodyne_transform_node` | `velodyne` | `/velodyne_packets` | `/velodyne_points` (PointCloud2, 16 rings) | — |
| `velodyne_laserscan_node` | `velodyne` (`ring: -1`) | `/velodyne_points` | `/scan` (LaserScan, one ring) | — |
| `pointcloud_to_laserscan_node` | `pointcloud_to_laserscan` (T4) | `/velodyne_points` (as `cloud_in`) | `/scan_low` (LaserScan, all points 0.10–1.0 m high) | — |
| `lidar_mount` | `tf2_ros` static publisher | — | `/tf_static` `base_link → velodyne` | — |
| `icp_odometry` | `rtabmap_odom` via `scripts/vlp16.sh odom` | `/velodyne_points` (as `scan_cloud`) | `/odom`, TF `odom → base_link` | `/icp_odometry/reset_odom`, `/icp_odometry/reset_odom_to_pose` |
| `motor_interface` | `fridgebot/drive/robot_motor.py`, `motor_interface.py` | `/cmd_vel` (Twist) | — | — |
| `slam_toolbox` | `slam_toolbox` with `config/slam.yaml` | `/scan`, TF | `/map`, TF `map → odom` | SLAM Toolbox services |
| `controller_server` | Nav2, MPPI | `/odom`, `/scan` (local costmap), path | `/cmd_vel_nav` | `follow_path` action |
| `planner_server` | Nav2, NavFn | `/map` (global costmap), `/scan` | path | `compute_path_to_pose` action |
| `behavior_server` | Nav2 | costmaps | `/cmd_vel_nav` | spin, backup, wait |
| `bt_navigator` | Nav2 | — | — | `/navigate_to_pose` action server |
| `velocity_smoother` | Nav2 | `/cmd_vel_nav` | `/cmd_vel_smoothed` | — |
| `collision_monitor` | Nav2 | `/cmd_vel_smoothed`, `/scan` | `/cmd_vel` | — |
| Other Nav2 nodes | `smoother_server`, `route_server`, `waypoint_follower`, `docking_server`, `lifecycle_manager_navigation` | Started by the bringup launch, not used by our mission | | |
| `waypoint_mission` | `fridgebot/navigation/waypoint_mission.py` | `/route/waypoint` (PoseStamped), TF `map → base_link` | `/route/display` (MarkerArray, through `route_display.py`) | Server `/route/return` (Trigger). Client `/navigate_to_pose` |
| `dock_mission` | `fridgebot/navigation/dock_mission.py` | `/cmd_vel` (to see whether the robot moves) | `/route/dock_status` (String, latched) | Servers `/route/dock_and_return`, `/route/dock_cancel`, `/route/dock_undo`. Clients `/route/return`, `/camera/camera/set_parameters` |
| `camera/camera` | `realsense2_camera` | — | `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` | `set_parameters` |
| `camera_panel_dock` | `coursework/week11_hw/camera_dock_v2.py` (child process of `dock_mission`) | colour and depth (time-synchronised, 0.05 s slop), `camera_info`, `/odom`, `/cmd_vel` (to detect other senders) | `/cmd_vel` | — |

### 3.5 Velocity command chain

Only one command source must drive the motors at a time.

```text
Nav2 navigation:   controller_server → /cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed → collision_monitor → /cmd_vel → motor_interface
Docking:           camera_panel_dock ───────────────────────────────────────────────────────────────────→ /cmd_vel → motor_interface
```

- `navigation_params.py` sets `enable_stamped_cmd_vel: False` on all Nav2 nodes, because `motor_interface` reads plain `Twist`.
- Docking publishes straight to `/cmd_vel`. Two guards keep the sources apart:
  1. `dock_mission` refuses to start if any non-zero `/cmd_vel` arrived in the last 2 s, for example a running Nav2 goal.
  2. `camera_dock_v2.py` watches `/cmd_vel` while it drives. If a non-zero command that it did not send arrives, it stops at once ("Another node is sending motion").
- `motor_interface` is open loop. It converts the Twist to wheel RPM, then to a drive value out of 340. A **minimum drive** lifts small requests: 85 when the wheels turn in opposite directions (turn in place), 50 otherwise. Requests below 3 become 0. Without this, Nav2's small commands did not move the robot (Section 6.2).

### 3.6 Mission sequence

```mermaid
sequenceDiagram
  participant Op as Operator (base PC)
  participant WM as waypoint_mission
  participant Nav as Nav2
  participant DM as dock_mission
  participant DK as camera_dock_v2.py
  participant Cam as RealSense

  Note over WM: Home recorded from TF map→base_link at start-up
  loop Each waypoint
    Op->>WM: RViz 2D Goal Pose → /route/waypoint
    WM->>Nav: /navigate_to_pose
    Nav-->>WM: succeeded → store Wn
  end
  Op->>DM: rqt: call /route/dock_and_return
  DM->>Cam: auto white balance ON (2 s), then OFF (locked)
  DM->>DK: start child process --drive --gap 0.10 --pause 3
  DK-->>DM: progress lines → /route/dock_status
  Note over DK: search → align → approach → final leg → pause → reverse every move
  DK-->>DM: exit code 0
  DM->>WM: /route/return
  loop Return legs
    WM->>Nav: /navigate_to_pose (W(n-1) … Home)
  end
  WM-->>Op: "Home reached" (a new mission can start)
```

If docking stops (non-zero exit code), the robot holds its position. The operator then calls `/route/dock_undo` to back out, and then `/route/return`.

---

## 4. LiDAR odometry and the parameter grid search

### 4.1 Why ICP odometry

The robot has no wheel encoders, so odometry comes from the LiDAR. RTAB-Map `icp_odometry` matches each new VLP-16 cloud to the previous ones and publishes `/odom` and `odom → base_link`.

Settings (from `launch/robot_interfaces.launch.xml` and `scripts/vlp16.sh odom`):

| Parameter | Value | Reason |
|---|---|---|
| Input | `scan_cloud = /velodyne_points` (full 3D cloud, all 16 rings) | More structure to match than one 2D ring |
| `Icp/VoxelSize` | **0.20 m** | Raised from 0.10 m after the grid search (Section 4.3). The analysis recommends 0.25 m |
| `Icp/MaxCorrespondenceDistance` | 0.3 m | |
| `Icp/MaxTranslation` | 0.8 m | Rejects jumps larger than this between frames |
| `Reg/Force3DoF` | true | Motion on a level floor: x, y, yaw only |
| `frame_id` | `base_link` | |
| `publish_null_when_lost` | true | When lost, ICP publishes a null pose instead of a wrong one |

### 4.2 The problem

During the Week 13 navigation tests (Dec 4–5):

- some goals aborted with "extrapolation" errors
- `/odom` sometimes stopped for up to 30 s while the LiDAR kept sending packets
- some clicks needed 2–3 attempts

The team suspected two linked settings: the ICP voxel size (CPU load, so odometry rate) and the SLAM Toolbox `transform_timeout` (how the `map → odom` transform is stamped). Both decide whether Nav2 finds a valid transform chain `map → odom → base_link` in time.

### 4.3 The grid search

**Tool:** `scripts/fridgebot-grid.sh` (commits `bd047eb`, `b8cca5f`, `b1cb813`, by Ethan Cao). The script makes a temporary copy of the launch files and runs each trial on the real robot while it stands still.

| Mode | Use |
|---|---|
| `bash scripts/fridgebot-grid.sh interfaces` | Robot terminal 1: motors, LiDAR and transforms, without odometry |
| `bash scripts/fridgebot-grid.sh` | Robot terminal 2: run the full grid |
| `bash scripts/fridgebot-grid.sh resume` | Continue a stopped grid at the first unfinished trial |
| `bash scripts/fridgebot-grid.sh diagnose` | Check transform timestamps and map reception during one trial |

**Grid:** 10 voxel sizes (0.05–0.50 m) × 10 SLAM transform timeouts (0.1–1.0 s) = **100 trials**. `transform_publish_period` stayed at 0.02 s.

**Each trial:** start ICP odometry and SLAM Toolbox with the trial values, wait 10 s, then measure for 30 s with a probe node (`tf_delay_probe`). The probe records every `map → odom` and `odom → base_link` timestamp on `/tf` and checks that `/map` arrives.

**Metrics** (in `~/tf-sweep-*/results.csv`):

| Column | Meaning |
|---|---|
| `status` | `ok`, or `invalid` if no map or no advancing transform appeared |
| `odom_mean_ms` | Mean age of the `odom → base_link` stamp |
| `map_mean_ms` | Mean age of the `map → odom` stamp. Negative means the stamp is in the future |
| `tf_abs_p95_ms` | 95th percentile of the larger absolute stamp error of the two transforms |

**Two runs.** A first run (`~/tf-sweep-w3ctxuqv`, 16 trials) stopped early. In it, voxel 0.05 m failed 10/10 and voxel 0.10 m gave a map in 4 of 6 trials, but with map data 3–4 s old. The full run (`~/tf-sweep-38wlyla5`, 100 trials, Dec 4) is the basis below. Both result files are in `docs/grid_search/`.

**How to read the metrics.** SLAM Toolbox stamps `map → odom` at the **scan time plus `transform_timeout`** (the sweep ran with `restamp_tf: false`). So the raw stamp age mixes two things: the real lag of the data, and an artificial shift into the future. The script separates them:

- `scan_age_p95_ms` = stamp age + timeout = the **real age of the scan** behind `map → odom` (95th percentile). This shows whether SLAM keeps up.
- `odom_mean_ms` = mean age of `odom → base_link`. This shows whether ICP keeps up.
- `tf_abs_p95_ms` = the stamp error that Nav2 sees, post-dating included.
- `within_target` is always `False`, because the target was left at its default of 0 ms. Ignore it.

![Grid search heatmaps](docs/grid_search/grid_heatmaps.png)

**Results by voxel size** (median over the 10 timeouts):

| Voxel size (m) | Valid trials | ICP odometry age, mean (ms) | SLAM data age, p95 (ms) | Range of SLAM data age (ms) |
|---|---|---|---|---|
| 0.05 | **0 / 10** | — | — | — |
| 0.10 | **0 / 10** | — | — | — |
| 0.15 | 10 / 10 | 210 | 8593 | 4 670–23 932 |
| **0.20 (robot now)** | 10 / 10 | 150 | **1688** | 824–8115 |
| **0.25 (recommended)** | 10 / 10 | 123 | **209** | 176–294 |
| 0.30 | 9 / 10 | 119 | 191 | |
| 0.35 | 9 / 10 | 116 | 189 | |
| 0.40 | 10 / 10 | 115 | 188 | |
| 0.45 | 10 / 10 | 115 | 194 | |
| 0.50 | 10 / 10 | 110 | 192 | |

![Effect of voxel size](docs/grid_search/grid_voxel_effect.png)

**Results by timeout** (median over the 60 trials with voxel ≥ 0.25 m):

| `transform_timeout` (s) | SLAM data age, p95 (ms) | `map → odom` stamp age, mean (ms) | Stamp error, p95 (ms) |
|---|---|---|---|
| 0.1 | 192 | +29 | 185 |
| 0.2 | 207 | −71 | 179 |
| 0.5 | 192 | −371 | 432 |
| 1.0 | 202 | −873 | 936 |

![Effect of the timeout](docs/grid_search/grid_timeout_effect.png)

**Conclusions**

1. **Voxel size is the parameter that matters.** It sets the ICP CPU load, and the CPU is shared with SLAM.
   - 0.05 m and 0.10 m: ICP uses all the CPU. No trial produced a map with advancing transforms (20/20 failed). The old setting was 0.10 m, which explains the odometry freezes of up to 30 s.
   - 0.15 m and 0.20 m: ICP runs, but it starves SLAM. The real SLAM data age is 0.8–24 s, and it varies a lot from trial to trial.
   - **0.25 m and larger: SLAM keeps up.** The data age drops to about 190–210 ms and stays flat. Odometry age falls from 150 ms (0.20 m) to 123 ms (0.25 m), then improves only a little (110 ms at 0.50 m).
2. **Recommendation: 0.25 m.** It is the smallest voxel where both ICP and SLAM keep up in 10/10 trials, so ICP keeps the most detail for matching. The robot runs 0.20 m (commit `0ae8c84`), which is on the edge: valid in 10/10 trials, but with SLAM lagging 0.8–8 s. Change `--voxel-size 0.20` to `0.25` in `launch/robot_interfaces.launch.xml`, then test a turn-heavy route, because a coarser voxel can match worse during turns.
3. **`transform_timeout` does not make data fresher.** The real data age stays at about 190 ms for every timeout. The stamp moves about 1000 ms into the future for each 1 s of timeout. A still robot therefore scores best at 0.1–0.2 s.
4. **Why navigation still needed a large timeout.** Nav2 looks up `map → odom` at the time of its own data, which can be newer than the last SLAM transform. A post-dated stamp covers that gap, so the "extrapolation" aborts stopped at 1.5 s. On Dec 8 the team set `restamp_tf: true`, which stamps the transform with the current time instead. The sweep did not test that mode.
5. **Limits.** The robot stood still in every trial. One trial per cell, so single cells are noisy (two failures at 0.30 and 0.35 m have no pattern). The sweep did not measure odometry accuracy, only timing.

---

## 5. LiDAR scan levels

### 5.1 Verified facts

- The VLP-16 has **16 laser rings** from −15° to +15°. `velodyne_transform_node` publishes all of them as the 3D cloud `/velodyne_points`.
- `velodyne_laserscan_node` makes the 2D `/scan` from **one ring only** (`ring: -1` selects the ring closest to horizontal). The LiDAR is at 0.96 m, so `/scan` sees obstacles only in a thin slice at about 0.96 m height.
- `/scan` feeds SLAM Toolbox, both Nav2 costmaps (`obstacle_layer`, which replaces the default `voxel_layer` in `navigation_params.py`) and `collision_monitor`.
- **ICP odometry uses the full 3D cloud** (`scan_cloud = /velodyne_points`, all 16 rings). The comment in `launch/robot_interfaces.launch.xml` is: "Use the 3D cloud for odometry and leave the 2D scan for SLAM".
- The package `pointcloud_to_laserscan` is installed on the robot. It runs by hand in terminal T4 (Section 5.2); no launch file starts it.

### 5.2 The fix: a scan of all heights with `pointcloud_to_laserscan`

The single ring at 0.96 m misses obstacles that are lower or higher than that plane, for example table legs, chair seats, low boxes and the docking frame. The team added a fourth robot terminal (recorded in `robopc_commands.txt`):

```bash
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args \
  -r cloud_in:=/velodyne_points -r scan:=/scan_low \
  -p target_frame:=base_link -p min_height:=0.10 -p max_height:=1.0 \
  -p range_min:=0.40 -p range_max:=10.0 -p angle_increment:=0.0087 -p use_inf:=true
```

| Parameter | Value | Effect |
|---|---|---|
| `cloud_in` | `/velodyne_points` | Uses all 16 rings |
| `target_frame` | `base_link` | Heights are measured from the robot base, so the LiDAR's 180° mount and 0.96 m height are handled by TF |
| `min_height`, `max_height` | 0.10 m, 1.0 m | Keeps every point from just above the floor to above the robot body. The floor is removed |
| `range_min`, `range_max` | 0.40 m, 10.0 m | Removes the robot's own body and frame (robot radius 0.35 m) |
| `angle_increment` | 0.0087 rad (0.5°) | 720 beams per turn |
| `use_inf` | true | Beams with no return are "infinite", so they clear old obstacles |
| Output | `/scan_low` | For each bearing, the **nearest** point at any height in the band |

So `/scan_low` shows the closest obstacle at every height between 0.10 and 1.0 m, not only at 0.96 m.

**Important: where `/scan_low` is used.** No launch or parameter file in the repository reads `/scan_low`. SLAM Toolbox (`scan_topic: /scan`), both Nav2 costmaps and `collision_monitor` still read the single-ring `/scan`. So in the current code, `/scan_low` is a view in RViz. To let Nav2 avoid low obstacles, add `/scan_low` as a second observation source of the local and global `obstacle_layer` (and of `collision_monitor`) in `navigation_params.py`. Keep SLAM on `/scan`, because furniture at several heights makes a less stable map. This change is **not made and not tested**.

---

## 6. Waypoint navigation with live SLAM

### 6.1 Design

- SLAM Toolbox builds a new map in each run from `/scan`. There is no saved map and no AMCL.
- Nav2 runs with `use_localization:=False`.
- The base PC RViz view `config/live_navigation.rviz` has a **2D Goal Pose** tool that publishes to `/route/waypoint`. Plain RViz publishes to `/goal_pose`, which the mission node does not read.
- `waypoint_mission` records **Home** from TF `map → base_link` when it starts. It sends each clicked pose to `/navigate_to_pose`, and it stores each waypoint after its goal succeeds. On `/route/return` it drives the stored waypoints in reverse order to Home.
- `route_display.py` draws the waypoints and the outbound and return paths on `/route/display`.

### 6.2 Problems and fixes, in the order found

| # | Symptom | Cause | Fix | Where |
|---|---|---|---|---|
| 1 | Every goal aborted: "extrapolation into the future" | The base PC clock was **5.85 s ahead** of the robot. RViz goals were stamped in the robot's future | **Synchronise the clocks.** Set the base clock from the robot over SSH: `sudo date -s "@$(ssh victor@<robot-ip> 'date +%s.%N')"`. Later, `waypoint_mission` restamps every goal with the robot's own clock, so goals no longer depend on the base clock | Base PC; `waypoint_mission.py` (`goal.pose.header.stamp = now`) |
| 2 | RViz: "No map received", "No tf data" | Base PC on ROS domain 0, robot on domain 3 | `export ROS_DOMAIN_ID=3` in `~/.bashrc`; `source scripts/ros_env.sh` in each terminal | Base PC |
| 3 | Controller aborted each goal about 0.5 s after it started (`map → odom` extrapolation) | SLAM Toolbox's `map → odom` arrived 0.1–0.3 s late | **Raise `transform_timeout`**: 0.5, then 1.5 s (commit `0ae8c84`), then 2.5 s (Dec 8) | `config/slam.yaml` |
| 4 | Late or stale `map → odom` while moving | The transform was stamped with the scan time. Scan processing on the busy CPU makes it old before Nav2 uses it | **`restamp_tf: true`**: SLAM Toolbox stamps `map → odom` with the current time instead of the scan time (Dec 8) | `config/slam.yaml` |
| 5 | No map; "Failed to compute odom pose"; Nav2 spin–wait–back-up loop | Typo in the SLAM launch path (`PWD/config/slam/yaml`), so defaults for `base_footprint` loaded | Correct path `slam_params_file:="$PWD/config/slam.yaml"` | T3 command |
| 6 | Robot stalled on turns | Open-loop drive: Nav2's 0.14 rad/s gave a drive of about 38 of 340. Floor test: 0.3 rad/s no turn, 0.5 slow, 1.0 fast | **Minimum drive** 85 for a turn in place, 50 otherwise | `fridgebot/drive/motor_interface.py` |
| 7 | Sprinting, overshoot, loops, growing lag; Nav2 at 103 % CPU | Nav2 used the joystick top speed (0.88 m/s, 1.88 rad/s) | Speed cap 0.25 m/s and 0.8 rad/s; controller 20 → 10 Hz; MPPI `batch_size` 1000 → 500, `model_dt` 0.1, `time_steps` 28 | `navigation_params.py` |
| 8 | Nav2 did not start at 10 Hz ("Controller period more then model dt") | MPPI needs `model_dt` ≥ the controller period | `model_dt = 0.1` | `navigation_params.py` |
| 9 | Goals hard to finish exactly on a slow, open-loop robot | Default tolerances too tight | Goal tolerance 0.2 m and 0.5 rad | `navigation_params.py` |
| 10 | `/odom` froze for up to 30 s | ICP overloaded at voxel 0.10 m | Voxel 0.20 m after the grid search; the full analysis recommends 0.25 m (Section 4.3) | `robot_interfaces.launch.xml` |

**Current SLAM settings** (`config/slam.yaml`, Verified):

```yaml
slam_toolbox:
  ros__parameters:
    base_frame: base_link
    odom_frame: odom
    map_frame: map
    scan_topic: /scan
    resolution: 0.05
    transform_publish_period: 0.02
    transform_timeout: 2.5
    map_update_interval: 5.0
    restamp_tf: true
```

Note: the change from 1.5 s to 2.5 s and `restamp_tf` were made by a teammate on Dec 8. They are not committed yet.

### 6.3 Final Nav2 settings applied by `navigation_params.py`

| Setting | Value |
|---|---|
| Costmaps | `robot_radius` 0.35 m (no footprint), `transform_tolerance` 0.6 s |
| Local costmap | `obstacle_layer` from `/scan` instead of `voxel_layer` (one scan plane) |
| Collision monitor | `base_frame_id` `base_link`, `transform_tolerance` 0.8 s |
| Velocity smoother | ±0.25 m/s, ±0.8 rad/s |
| Controller | MPPI at 10 Hz, `batch_size` 500, `model_dt` 0.1, `time_steps` 28, `vx_min` −0.25, `vx_max` 0.25, `wz_max` 0.8 |
| Goal checker | `xy_goal_tolerance` 0.2 m, `yaw_goal_tolerance` 0.5 rad |
| Progress checker | `required_movement_radius` 0.01 m (see Section 12) |

### 6.4 Navigation results

- Dec 5: Home through W6 on a live map. Some goals needed 2–3 clicks.
- Dec 8, 11 p.m. (operator at the base PC): Home through W7, a route of about 7 m. All 7 waypoints succeeded at the first attempt. One earlier test goal, 8 cm from Home, ended with status 6 (aborted).

---

## 7. Docking

### 7.1 The target

A hanging board in an aluminium frame:

- The face is wood-grain brown, about 0.41 m wide. The brown area is about 0.25 m tall, with black tape bands above and below.
- Metal frame legs stand on each side. A robot that is a few centimetres off-centre hits a leg with a wheel.
- A shelf strip about 6 cm behind the board is also brown.

### 7.2 Earlier approaches, and why they were replaced

| Approach | How it worked | Problem |
|---|---|---|
| Week 11 detector (`week11_hw/`) | Yellow tape border, a white corner patch and a depth plane fit | Needs tape and a patch on the target; the real board has neither |
| Teammates' `camera_dock.py`, `dock_panel.py` | Depth only: the depth at the image centre and the panel size | Needs all four panel edges in view, so it stopped about 0.65 m from the board. With the minimum drive, the requested 0.035 m/s ran at about 0.16 m/s. No return to the start pose |
| `camera_dock_v2.py` v1–v3 (Dec 8 evening) | Brown colour mask, plane fit, align, approach, odometry final leg, recorded moves | Failed on the robot: "no measured rotation" turn stall, dark exposure, brown desk edges in the mask |

### 7.3 Final algorithm (`coursework/week11_hw/camera_dock_v2.py`)

**1. Perception: `panel()`**

1. Make a colour mask in HSV, with `BROWN_LOW = (8, 80, 65)` and `BROWN_HIGH = (27, 255, 230)`.
2. Take depth points of the brown region within a 0.20 m depth band.
3. Fit a plane with a trimmed SVD fit on a sample of about 2000 points. This gives the face normal, so the face angle.
4. Keep only the **plane inliers** (within `PLANE_BAND = 0.02` m). This removes the brown shelf strip 6 cm behind the board.
5. Find the left and right edges from the 0.5 and 99.5 percentiles of the inlier columns, corrected by the erosion pad.
6. Find the centre:
   - If both edges are more than `EDGE_MARGIN = 30` px from the image sides, the centre is the midpoint of the two edges.
   - If one edge touches a side, use the edge with more room plus half the image width.
   - If the board fills the full width, raise "Panel fills the image width".
7. Convert to the robot frame with the calibrated mount (Section 7.6). The outputs are the camera depth, the sideways offset, the bearing, the face angle and the robot's distance from the board's centre line.

**2. Search.** If no board is visible, turn in 20° steps, alternating left and right, up to 60° each side.

**3. Align.** If the face is turned more than 4°, or the robot is more than 4 cm off the centre line, drive to a point 0.9 m straight out from the board centre, then turn square to the face (up to 2 passes).

**4. Approach in converging legs.** Each leg (up to 0.6 m) ends **on the centre line** at a target depth, and then the robot turns to face the board square-on. After each leg the robot measures again.

**5. Hand-off check.** At the hand-off depth, the program predicts where the robot centre will arrive after the straight final leg:

```text
final  = depth + BUMPER_OFFSET − gap
arrive = |out_y·(bx − final) − out_x·by|      (distance from the centre line at arrival)
centred = arrive ≤ 3 cm and |face angle| ≤ 4°
```

- If centred: save the camera view to `~/dock_handoff.png` and drive the final leg.
- If not centred: back up 0.25 m and do the leg again (up to 6 tries). The robot is too close to move sideways without a risk of hitting the legs.

**6. Final leg.** Drive blind on `/odom` for `depth + 0.028 − gap` metres. The camera is too close to measure reliably.

**7. Return.** Every move is a pure turn or a straight drive, measured on `/odom`. Each move is saved to `~/.fridgebot_dock_moves.json` as it finishes, with the start heading. After a 3 s pause the moves are replayed in reverse. Then the robot turns back to the start heading if the error is below 20°. A move that misses by more than 3° or 3 cm is corrected up to 3 times.

### 7.4 Motion control

`Robot.rotate()` and `Robot.drive()` close the loop on `/odom`:

| Feature | Setting | Why |
|---|---|---|
| Turn speed | `TURN_SPEED = 0.60` rad/s, stop `TURN_LEAD = 3°` early, accept within 1.5° | Overshoot from coasting |
| Drive speed | `DRIVE_SPEED = 0.06` m/s, stop `DRIVE_LEAD = 1.5` cm early | The robot coasts about 1.5 cm |
| **Breakaway boost** | If the robot does not move for 0.5 s, add 0.15 rad/s (to 0.9) or 0.05 m/s (to 0.25) | When a turn reverses direction, the casters swing round and the robot sticks, then snaps free |
| Stall limit | Stop after 3 s with no motion at full boost | |
| Drift check | Stop a drive that drifts sideways or turns | Before the hand-off, a drift only ends the leg early, and vision plans the next one (`drive_replan`) |
| Odometry guard | Pause if `/odom` is older than 0.5 s; stop after 3 s (10 s for the first message) | ICP publishes null poses when lost |
| Partial moves | A stopped move records the part that was done | So the return is still correct after an error |

### 7.5 Experiment log: what failed and what fixed it

| # | Observation on the robot | Cause | Fix |
|---|---|---|---|
| 1 | "Turn stopped: no measured rotation" | At low command the robot sticks on caster reversal | Breakaway boost; record partial moves |
| 2 | Wheels did not move at all | Arduino silent (`avrdude: not in sync`) | Restarted the robot PC; Arduino replied `READY` |
| 3 | `ros2 topic pub` right turn did nothing | It published before discovery finished | Test publisher that waits for a subscriber |
| 4 | "No brown face" at close range | Auto white balance changed colours when the board filled the view | Wider HSV range; **lock white balance** (auto for 2 s on the far view, then fixed) |
| 5 | Operator: "too much to the left" | The centroid of the mask is biased by uneven colour | Centre from the two edges, not the centroid |
| 6 | Centre still biased | Brown shelf strip 6 cm behind the board was in the mask | Edges from plane inliers only (`PLANE_BAND` 0.02 m) |
| 7 | **Wheel hit a metal leg.** Operator: align perfectly | Approach ended off the centre line | Converging legs that end on the centre line; hand-off check with back-up; camera mount calibration (Section 7.6) |
| 8 | Operator asked to check the camera images | — | `~/dock_handoff.png` saved before every final leg, and checked by eye for centring |
| 9 | Hand-off check rejected good positions | It measured the off-line at the current position, so a small angle over a 0.7 m lever looked large | Check the off-line at the **arrival** point |
| 10 | Right edge jumped when it touched the image side | Clipped edges read wrong | `EDGE_MARGIN` 30 px; use the edge with more room |
| 11 | Start failed sometimes | Race for the first `/odom` message | Wait up to 10 s for the first message |
| 12 | Bad return after a snapping turn | ICP lost track in the snap (match ratio about 0.2) | `TURN_MAX` 0.9 rad/s; retries in the return |
| 13 | Long drives stopped for drift | Casters swing a few degrees | `drive_replan`: drift ends the leg, vision replans |
| 14 | Hand-off loops | One-edge and two-edge estimates differ by about 2 cm | `LINE_TOLERANCE` 2 → 3 cm |
| 15 | LiDAR cable dropped (`NO-CARRIER`); ICP stayed lost after it came back | ICP had no valid reference | Reset ICP to the last good pose: `/icp_odometry/reset_odom_to_pose` |

### 7.6 Camera mount calibration

The original mount values (`CAM_X = 0.2286`, `CAM_Y = 0.1397`, from the Week 11 README) put the robot about **9 cm left** of the board centre.

| Step | Method | Result |
|---|---|---|
| Camera yaw | Drive straight backward. Measure how the board bearing changes against the distance | `CAM_YAW = +1.6°` (the camera points slightly left) |
| Camera position | Turn in place with the yaw fixed. Fit the camera offset that keeps the board position constant around a fixed rotation centre | `CAM_X = 0.30` m forward, `CAM_Y = 0.05` m left |
| Check | Look at `~/dock_handoff.png` before the final leg | Board edges symmetric in the image |

### 7.7 Docking results (standalone, Dec 8, Verified)

- Successful dockings with no contact: runs 2, 3, 9, 10, 12, 13 and 14.
- Bumper gap 0.09–0.10 m (requested 0.10 m). The final leg overshoots about 1 cm. Option: `--gap 0.11` or `DRIVE_LEAD` 0.02.
- Hand-off within 0.5–2.7 cm of the centre line.
- Return to the start pose within a few cm and 1–3°.

---

## 8. Integration: waypoints, docking and return

### 8.1 The `dock_mission` node

`fridgebot/navigation/dock_mission.py` joins docking to the waypoint mission. The operator triggers docking by hand at the last waypoint, as the team decided.

| Interface | Type | Function |
|---|---|---|
| `/route/dock_and_return` | Service, `std_srvs/Trigger` | Lock white balance, start docking. On success, back out and call `/route/return` |
| `/route/dock_cancel` | Service, Trigger | Send SIGINT to the docking process. The robot stops where it is |
| `/route/dock_undo` | Service, Trigger | Reverse the recorded moves after a stopped dock. No return is started |
| `/route/dock_status` | Topic, `std_msgs/String`, latched | Every progress line from the docking program |
| Parameters | `gap` 0.10, `pause` 3.0, `auto_return` true | Set from `navigation.launch.xml` (`dock_gap`, `dock_pause`) |

Design choices:

- **Docking runs as a separate process.** A crash or Ctrl+C in docking cannot take down Nav2.
- **Start refusals:** already running; the robot moved in the last 2 s; a stopped dock is still recorded (call `/route/dock_undo` first).
- **White balance:** auto on for 2 s while the board is far, then locked through the camera's `set_parameters` service.

### 8.2 Changes to other files

| File | Change |
|---|---|
| `launch/navigation.launch.xml` | Starts `dock_mission` and the RealSense camera (640×480×15, aligned depth). Arguments `camera`, `dock_gap`, `dock_pause` |
| `scripts/start_navigation.sh` | Passes extra arguments to the launch file |
| `fridgebot/navigation/waypoint_mission.py` | After "Home reached", keeps Home and clears the route, so the next click starts a new mission without a restart |
| `coursework/week11_hw/camera_dock_v2.py` | Ctrl+C keeps ROS running, so the program can still send zero velocity (`SignalHandlerOptions.NO`) |

### 8.3 Integration tests (Dec 8, robot with Nav2, SLAM and the camera, Verified)

The base PC was simulated on the robot with scripts that send the same messages: a PoseStamped on `/route/waypoint` and Trigger calls.

| Test | Result |
|---|---|
| `dock_mission` alone | Docked and backed out; reported that `/route/return` was unavailable (expected, no Nav2) |
| Full mission 1 | Waypoint 0.35 m ahead → docked 1.3 cm off the centre line → backed out → returned to Home |
| Cancel and undo | Cancel during the first drive → undo backed out → `/route/return` reached Home. Passed two times |
| Mission with a near start (0.77 m) | **Failed:** a leg overshot to 0.35 m; the board filled the image ("Panel fills the image width") |
| After the fix (stop legs further out; back up if the board fills the view) | Missions 2 and 3 passed: 2.2 cm and 1.3 cm off the centre line; both in one launch, with no restart |

### 8.4 Operator test from the base PC (Dec 8, about 11 p.m.)

| Event | What happened | Cause (from the robot logs) |
|---|---|---|
| Dock 1 | "Could not line up with the panel centre" | At 0.42 m the board touches the image side. The one-edge estimate said 3.6 cm off; the two-edge view at 0.69 m said 0.6 cm. The robot backed up and drove forward three times with the same result |
| Undo 1 | "motor_interface is not subscribed to /cmd_vel" | Discovery of the motor node took more than 3 s on the busy CPU |
| Restart | The operator restarted T1 | This resets `/odom` |
| Undo 2 | The robot replayed 11 old moves blind, from a different place. End message: "heading is +104.8 deg off" | The move file had no check against the new odometry frame |
| Dock 2 | **Passed**: from 0.44 m off the centre line, docked 2.4 cm off the centre line, backed out | — |
| Return | Robot moved forward and backward toward W6 until the operator stopped it | W6 was 0.37 m away. Inside 0.5 m, MPPI's `PreferForwardCritic` is off and `GoalAngleCritic` is on (`threshold_to_consider` 0.5). The goal heading was the **outbound** heading, which pointed back toward the board. The progress checker (1 cm) never stopped the goal |

### 8.5 Fixes from the operator test (**Untested** on the robot)

| Problem | Fix | File |
|---|---|---|
| One-edge estimate at the hand-off | Hand-off depth `AIM_DEPTH = 0.55` m, where both edges are visible. The view is about 1.04 × depth wide, so at 0.55 m it is about 0.57 m for a 0.41 m board | `camera_dock_v2.py` |
| Slow motor discovery | Wait 10 s instead of 3 s | `camera_dock_v2.py` |
| Blind replay of old moves | The move file stores the robot pose. The undo refuses if the robot is more than 10 cm or 10° away, and renames the file to `.stale` | `camera_dock_v2.py` (offline test passed) |
| Return heading fight | Each return goal faces the direction from the robot to the waypoint. An intermediate waypoint less than 0.5 m away is skipped | `waypoint_mission.py` |

---

## 9. Base station setup

1. Install ROS 2 Jazzy Desktop and `ros-jazzy-rqt-service-caller ros-jazzy-rqt-topic`.
2. Clone the repository; the base needs only `scripts/ros_env.sh` and `config/live_navigation.rviz`.
3. Connect the base PC to the robot Wi-Fi.
4. **Fix the subnet conflict on the robot (one time).** The robot Wi-Fi (192.168.1.131/24) and the LiDAR Ethernet (192.168.1.100/24, metric 100) use the same subnet, so the robot sends base PC traffic out the LiDAR cable. Narrow the LiDAR route while all ROS programs are stopped:

   ```bash
   nmcli con mod lidar-direct ipv4.addresses 192.168.1.100/32 ipv4.routes "192.168.1.103/32"
   nmcli con up lidar-direct
   ```

   This is safe for the LiDAR, because it sends to the broadcast address 255.255.255.255.
5. Synchronise the clocks before ROS starts (`sudo timedatectl set-ntp true` on both computers, or the SSH method in Section 6.2).
6. Run `source scripts/ros_env.sh`, then `rviz2 -d config/live_navigation.rviz` and `rqt` (**Plugins → Services → Service Caller**).

---

## 10. Results summary (for slides)

| Metric | Value |
|---|---|
| Grid search | 100 trials; voxel 0.05 and 0.10 m failed 20/20; SLAM data age 1688 ms at 0.20 m vs 209 ms at 0.25 m; timeout only post-dates the stamp |
| Navigation | Home → W7 (about 7 m) on a live map; 7 of 7 waypoints at the first attempt |
| Docking alone | 7 contact-free docks; gap 0.09–0.10 m; centred within 0.5–2.7 cm |
| Joined mission | 3 of 3 full missions passed after the near-start fix; 1.3–2.4 cm off the centre line |
| Return to start pose after docking | within a few cm and 1–3° |
| CPU with everything running | 77 % idle; `/odom` age < 0.35 s; depth 13 fps |

---

## 11. Lessons learned

1. **Source the ROS environment in every terminal.** Most "topic not published" reports were terminals on domain 0.
2. **Clocks matter across computers.** A 5.85 s offset made every goal fail.
3. **CPU decides odometry quality.** A finer ICP voxel is not better if the CPU cannot keep up.
4. **Test on the robot, and look at the images.** The 9 cm centring error came from a mount constant and was found by looking at the hand-off images.
5. **An open-loop drive needs closed-loop moves.** Minimum drive, breakaway boost and measured moves on `/odom` together made turns reliable.
6. **Measure from where the decision applies.** The hand-off check became correct when it predicted the arrival point.
7. **Keep two estimates consistent, or use only the better one.** The one-edge and two-edge centre estimates differ by 2–4 cm.
8. **Recorded moves are valid only in the odometry frame where they were recorded.**
9. **Nav2 critics have distance thresholds.** Close goals behave differently from far goals.

---

## 12. Open issues and next steps

| # | Item | Priority |
|---|---|---|
| 1 | Test the four fixes in Section 8.5 on the robot with a long route | High |
| 2 | Test voxel 0.25 m on a turn-heavy route (Section 4.3); feed `/scan_low` to the costmaps and `collision_monitor` (Section 5.2) | High |
| 3 | `required_movement_radius = 0.01` lets a robot that only shakes in place run with no end. Consider 0.05–0.10 m | Medium |
| 4 | The first approach leg often ends 4–5 cm left of the centre line (the hand-off check corrects it) | Medium |
| 5 | Final gap overshoots about 1 cm (`--gap 0.11` or `DRIVE_LEAD` 0.02) | Low |
| 6 | Nothing from Dec 8–9 is committed. Commit the changes; keep `fridge_token.txt` out of git | High |
| 7 | Push the robot's Week 13 tuning so GitHub matches the robot | Medium |

---

## 13. Suggested presentation outline

| Slide | Title | Content | Figure |
|---|---|---|---|
| 1 | FridgeBot | Team, task in one line | Robot photo |
| 2 | Mission | Waypoints → dock → return | Section 3.6 sequence diagram |
| 3 | Hardware | VLP-16 at 0.96 m, D435i, open-loop drive, ThinkPad | Labelled robot photo |
| 4 | Software architecture | Three terminals; node and topic graph | Section 3.2 diagram |
| 5 | Transforms and command chain | TF tree; one `/cmd_vel` source at a time | Sections 3.3 and 3.5 |
| 6 | LiDAR odometry problem | `/odom` froze up to 30 s; goals aborted | Log excerpt |
| 7 | Grid search | 10 × 10 grid, method, metrics, real age vs stamp age | `docs/grid_search/grid_heatmaps.png` |
| 8 | Grid result | 0.05/0.10 m fail; SLAM keeps up from 0.25 m; timeout only post-dates the stamp | `grid_voxel_effect.png`, `grid_timeout_effect.png` |
| 9 | LiDAR scan levels | One ring at 0.96 m vs every height 0.10–1.0 m (`/scan_low`) | RViz: `/scan` and `/scan_low` together |
| 10 | Navigation timing fixes | Clock offset 5.85 s; `transform_timeout` 0.5 → 1.5 → 2.5 s; `restamp_tf` | Section 6.2 table |
| 11 | Motion fixes | Minimum drive; speed cap; MPPI at 10 Hz | Floor-test numbers |
| 12 | Docking target and challenge | Brown board, metal legs, shelf strip | Camera image of the board |
| 13 | Perception pipeline | Mask → plane fit → inlier edges → centre | `dock_view.png`, `dock_mask.png` |
| 14 | Docking strategy | Search, align, converging legs, hand-off check, blind final leg, reverse moves | Flow diagram |
| 15 | Experiments | Selected rows of Section 7.5 | Before and after hand-off images |
| 16 | Camera calibration | CAM_Y 0.14 → 0.05 m, yaw 1.6°; 9 cm error removed | `~/dock_handoff.png` |
| 17 | Docking results | 7 clean docks; gap and centring numbers | Section 7.7 |
| 18 | Integration | `dock_mission` services; rqt trigger | Section 8.1 table |
| 19 | Full mission results | Section 8.3 and 8.4 | Video stills |
| 20 | Lessons and next steps | Sections 11 and 12 | — |

---

## 14. File index

| Path | Purpose |
|---|---|
| `launch/robot_interfaces.launch.xml` | T1: motors, LiDAR, mount transform, ICP odometry |
| `launch/navigation.launch.xml` | T2: Nav2, `waypoint_mission`, `dock_mission`, camera |
| `scripts/start_navigation.sh` | Builds the Nav2 parameter file, starts T2 |
| `scripts/ros_env.sh` | ROS environment (Jazzy, domain 3, subnet discovery) |
| `scripts/vlp16.sh` | LiDAR, mapping and ICP odometry commands |
| `scripts/fridgebot-grid.sh` | Odometry and transform timing grid search |
| `config/slam.yaml` | SLAM Toolbox settings |
| `config/live_navigation.rviz` | Base PC RViz view with the `/route/waypoint` goal tool |
| `fridgebot/navigation/navigation_params.py` | Robot-specific Nav2 settings |
| `fridgebot/navigation/waypoint_mission.py` | Waypoints, Home, route return |
| `fridgebot/navigation/route_display.py` | Route markers for RViz |
| `fridgebot/navigation/dock_mission.py` | Docking trigger, status, cancel, undo, return |
| `fridgebot/drive/motor_interface.py` | `/cmd_vel` to Arduino serial, minimum drive |
| `coursework/week11_hw/camera_dock_v2.py` | Vision docking and return |
| `docs/grid_search/` | Grid search results (100 and 16 trials) and the three figures |
| `robopc_commands.txt` | The four robot terminal commands, including the height scan |
| `~/tf-sweep-*/` | Raw grid search logs and per-trial SLAM settings (robot PC) |
| `~/dock_handoff.png`, `~/dock_fail.png` | Last hand-off view; last failed detection view (robot PC) |
| `~/.fridgebot_dock_moves.json` | Recorded docking moves while a dock is open (robot PC) |
| `FridgeBot_Project_Log.md` | Detailed log, Dec 3–8 |
| `PROJECT_MEMORY.md` (GitHub `refactored-main`) | Team handoff of Dec 7, including the grid search description |
