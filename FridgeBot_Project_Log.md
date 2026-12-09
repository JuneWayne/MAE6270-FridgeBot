# FridgeBot — Project Log (Weeks 12–13 and Docking)

**Course:** MAE 4270/6270 Experimental Robotics, University of Virginia (Prof. Tomonari Furukawa)
**Team:** Ethan Cao, Eric He (GitHub `no5eddie`), Ray Fang, Katherine "Katie" Craig
**Repository:** <https://github.com/JuneWayne/MAE6270-FridgeBot> (owner `JuneWayne`)
**Covers:** December 3–8, 2026
**Last updated:** December 8, 2026, 8:50 p.m.

This log records what the team set up, what broke, how each problem was diagnosed and fixed, and what is still open. It is written for a teammate joining partway through.

---

## Contents

1. [Systems and network](#1-systems-and-network)
2. [Repository history and branches](#2-repository-history-and-branches)
3. [Week 13: live-SLAM navigation with autonomous return](#3-week-13-live-slam-navigation-with-autonomous-return)
4. [Docking: analysis of the existing code](#4-docking-analysis-of-the-existing-code)
5. [Docking: camera_dock_v2.py](#5-docking-camera_dock_v2py)
6. [Docking: on-robot testing (December 8)](#6-docking-on-robot-testing-december-8)
7. [Git and repository incidents](#7-git-and-repository-incidents)
8. [Current state of every machine](#8-current-state-of-every-machine)
9. [Open issues and next steps](#9-open-issues-and-next-steps)
10. [Command reference](#10-command-reference)
11. [Lessons learned](#11-lessons-learned)

---

## 1. Systems and network

| Item | Value |
|---|---|
| ROS 2 | Jazzy, on Ubuntu (both computers) |
| ROS domain | `ROS_DOMAIN_ID=3`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` |
| Robot PC | ThinkPad X280, user `victor`, Wi-Fi IP `172.16.0.5`, repo at `~/MAE6270-FridgeBot` |
| Base PC | Eric's ROG Zephyrus G16, user `eriche`, repo at `~/MAE6270-FridgeBot` |
| Robot Wi-Fi | Local network only, no internet (internet was available on the robot on Dec 8 evening) |
| LiDAR | Velodyne VLP-16 at `192.168.1.103` (not the default `.201`), robot Ethernet `192.168.1.100`, about 9.9 Hz |
| Depth camera | Intel RealSense D435i, colour optical frame `camera_color_optical_frame` |
| Motor controller | Arduino on `/dev/ttyACM0`, driven by `motor_interface` over USB serial |
| Odometry | RTAB-Map ICP odometry on the VLP-16 point cloud, publishes `/odom` and `odom → base_link` |

**Environment setup.** Every terminal must source the team script before any `ros2` or `python3` command. A terminal without it sits on domain 0 and sees no robot topics. This caused several false "topic missing" failures.

- Robot PC (refactored layout): `cd ~/MAE6270-FridgeBot && source scripts/ros_env.sh`
- Base PC: `export ROS_DOMAIN_ID=3` is now in `~/.bashrc`; the older base checkout has `ros_env.sh` at the repo root

---

## 2. Repository history and branches

### 2.1 `main` (flat layout, last commit `677696d`, December 1)

The original layout, with everything at the repository root:

- `ros_env.sh`, `start_robot.sh`, `start_base.sh`, `vlp16.sh`, `d435i.sh`, `nav13.sh`, `export_grid.sh`, `monitor_cmd_vel.sh`
- `robot_motor.py` and `wheel_control/` (motor interface and GUI), `week7_*`, `week8_*` scripts
- `week11_hw/`: the original Week 11 perception homework (see §4.1)
- `config/`, including `week13_nav.rviz` and `week8_joystick.yaml`
- `docs/`, including `docs/navigation/HANDOFF.md`, which on Nov 30 recorded an unresolved turn stall

Week 13 on `main` was built for the **original** homework: navigate on a **saved** RTAB-Map grid (`~/slam_hw/lab3/lab3.yaml`) with AMCL localisation (`nav13.sh manual`, `localize`, `navigate`).

### 2.2 `refactored-main` (package layout)

A reorganisation into:

| Folder | Contents |
|---|---|
| `fridgebot/` | Python package: `drive/` (motor interface, teleop), `navigation/` (`navigation_params.py`, `waypoint_mission.py`, `route_display.py`) |
| `scripts/` | `ros_env.sh`, `start_navigation.sh`, `vlp16.sh`, `d435i.sh`, `monitor_cmd_vel.sh` and others |
| `launch/` | `robot_interfaces.launch.xml` (motors, VLP-16, LiDAR mount TF, ICP odometry), `navigation.launch.xml` |
| `config/` | `slam.yaml` (SLAM Toolbox), `live_navigation.rviz` |
| `coursework/week11_hw/` | Week 11 code plus the docking scripts |
| `hardware/`, `docs/`, `tests/` | Arduino firmware, guides, tests |

Known commits on this branch:

| Commit | Author | Date | Change |
|---|---|---|---|
| `7a3c88b` | (team) | before Dec 8 | Refactor FridgeBot and add live SLAM waypoint navigation |
| `c49321e` | Katie | Dec 8, 5:25 p.m. | `camera_dock.py`: increased tolerance and consecutive bad frames needed to stop |
| `7548f4a` | (team) | Dec 8 | Latest teammate commit fetched by the robot that evening |
| (cherry-pick of `204c83a`) | Eric | Dec 8, ~7:20 p.m. | Add `coursework/week11_hw/camera_dock_v2.py` (first version) |

The **revised Week 13 homework** (live SLAM, no prior map, autonomous return) is implemented on this branch: SLAM Toolbox builds the map, Nav2 runs with `use_localization:=False`, and `waypoint_mission.py` records reached waypoints and serves `/route/return`.

### 2.3 The robot PC's copy diverges from GitHub

The robot's checkout is on a local `refactored-main` with an unpushed commit **`0ae8c84 "update files"`**. It holds the Week 13 tuning (motor minimum drive, Nav2 speed cap and controller settings). According to the team, **the robot's non-docking files are the current ones, and GitHub's are older.** A plain `git pull` on the robot therefore produces conflicts. Only docking files should be brought over from GitHub (§10.4).

**Note:** the robot's repo folder contains an untracked `fridge_token.txt`. If it is a GitHub token, it must never be committed; move it out of the repository.

---

## 3. Week 13: live-SLAM navigation with autonomous return

### 3.1 Assignment (revised, slide 15)

1. Map-based teleoperation with SLAM and Nav2: click waypoints one at a time to reach a destination. **No map created beforehand.**
2. Autonomous return to the start by following the waypoints in reverse order.
3. Submit a report, a screenshot of waypoints and trajectory on the 2D occupancy grid, a teleoperation video and a return video (faces and robot ID at the start).

Week 13 depends on Week 12's software (VLP-16, ICP odometry), not on Week 12's saved maps.

### 3.2 Final working setup (robot PC)

| Terminal | Command |
|---|---|
| 1 | `ros2 launch ./launch/robot_interfaces.launch.xml` |
| 2 | `bash scripts/start_navigation.sh 2>&1 \| tee ~/nav_log.txt` |
| 3 | `ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PWD/config/slam.yaml" use_sim_time:=false` (start right after terminal 2) |
| 4 | Checks, `ros2 service call /route/return std_srvs/srv/Trigger '{}'` for the return |

Base PC: `rviz2 -d config/live_navigation.rviz`. Its **2D Goal Pose** tool publishes to `/route/waypoint`, which the mission node records. Plain RViz2 publishes to `/goal_pose`, which the mission node does not record.

### 3.3 Problems found and fixed (December 4–5)

| # | Symptom | Cause | Fix |
|---|---|---|---|
| 1 | Every goal aborted: "extrapolation into the future" | Base PC clock 5.85 s ahead of the robot; RViz2 goals stamped in the robot's future | Base clock set from the robot: `sudo timedatectl set-ntp false; sudo date -s "@$(ssh victor@172.16.0.5 'date +%s.%N')"` (chrony could not be installed without internet) |
| 2 | RViz2: "No map received", "No tf data" | Base PC had no `ROS_DOMAIN_ID` (domain 0 vs 3) | `export ROS_DOMAIN_ID=3` in `~/.bashrc` |
| 3 | Wrong commands and files on each computer | GitHub `main` used saved map + AMCL; robot had the newer live-SLAM version; base lacked `live_navigation.rviz` | Used the robot's live-SLAM version; copied the RViz2 view to the base |
| 4 | Controller aborted each goal after about 0.5 s (`map → odom` extrapolation) | SLAM Toolbox's `map → odom` arrived 0.1–0.3 s late | `transform_timeout: 0.5`, later `1.5`, in `config/slam.yaml` |
| 5 | No map; "Failed to compute odom pose"; Nav2 spin–wait–backup loop | Typo in the SLAM launch path (`PWD/config/slam/yaml`), so defaults expecting `base_footprint` were used | Correct path `"$PWD/config/slam.yaml"` |
| 6 | Robot stalled on turns | Open-loop drive mapping: Nav2's 0.14 rad/s turn gave about 38/340 drive. Test: 0.3 rad/s no turn, 0.5 slow, 1.0 fast | Minimum drive in `motor_interface.py`: 85 turning in place, 50 otherwise |
| 7 | Sprinting, overshoot, loops, growing lag, CPU overload | Nav2 used the joystick top speed (0.88 m/s, 1.88 rad/s); Nav2 process at 103% CPU | Speed cap 0.25 m/s and 0.8 rad/s; controller 20 → 10 Hz; MPPI `batch_size` 1000 → 500; `model_dt` 0.1, `time_steps` 28; goal tolerance 0.2 m / 0.5 rad |
| 8 | Some clicks fail; 2–3 clicks per waypoint | ICP odometry stops publishing for up to 30 s while the VLP-16 keeps sending packets | **Open** (see §9) |

Side lesson: lowering the controller to 10 Hz first stopped Nav2 from starting ("Controller period more then model dt"). MPPI needs `model_dt` of at least the controller period, so `model_dt=0.1` was required.

### 3.4 Results

- Best run: Home through W6 on a live map. Screenshot captured.
- Teleoperation video recorded on Dec 5, but it shows failed clicks and stalls.
- Autonomous return not yet demonstrated.
- Report: Claude Doc "FridgeBot Week 13 Navigation Report" (<https://claude.ai/artifact/FzJkSruTLLnda52nRAH96m>).
- PDF summary of robot code changes: "FridgeBot Week 13 Robot Code Changes.pdf".

### 3.5 Week 13 file changes on the robot (committed locally in `0ae8c84`)

| File | Change |
|---|---|
| `config/slam.yaml` | `transform_timeout: 1.5` (teammate replaced this file on Dec 8; check the setting is still there) |
| `fridgebot/drive/motor_interface.py` | `min_drive = 85 if raw_left * raw_right < 0 else 50` (backup `.bak`) |
| `fridgebot/navigation/navigation_params.py` | Speed cap, 10 Hz, `batch_size=500`, `model_dt=0.1`, `time_steps=28`, goal tolerance 0.2 m / 0.5 rad (backups `.bak`, `.bak2`) |

GitHub's `refactored-main` has a similar but different motor rule (`minimum_drive = 85 if v == 0.0 else 50`) and the same speed cap written as constants.

---

## 4. Docking: analysis of the existing code

### 4.1 Original Week 11 detector (`week11_hw/`, unchanged on both branches)

| File | Purpose |
|---|---|
| `yellow_detector_2d.py` | Finds the yellow tape border in the colour image |
| `box_detector_3d.py` | Yellow border centroid plus aligned depth → 3D point |
| `box_pose_rgbd.py` | Yellow border, a white corner patch and a plane fit on depth → full 6-DoF box pose and RViz2 marker |
| `robot_point_transform.py` | Transforms the point to `base_link` |

Strength: full pose, including which way the face points. Weakness: needs the whole yellow border **and** the corner patch in view, and tape on the target.

### 4.2 Teammates' docking scripts (`coursework/week11_hw/` on `refactored-main`)

| File | Strategy |
|---|---|
| `camera_dock.py` | **Depth only** (no colour). Finds the panel from the depth at the image centre, measures its size, rotates to centre it, drives at a requested 0.035 m/s until camera depth 0.30 m, optional blind odometry leg (`--final-travel`) |
| `dock_panel.py` | Centre depth until 0.60 m, then odometry to a 0.10 m bumper gap. Calibrated offset from `--cal-depth`/`--cal-gap` |
| `hanging_panel_test.py` | Measures the panel, then calls `dock_panel.py`. Calibration: camera depth 1.770 m ↔ bumper gap 1.79832 m (camera about 2.8 cm ahead of the bumper) |

Despite the team's description, these scripts are **depth-based, not RGB-based**.

### 4.3 Why docking stopped about 0.65 m from the board (inferred from the code)

`camera_dock.py` requires all four panel edges in the depth image. The D435i colour view is about 69° wide and 42° tall. The panel is 0.42 m wide and 0.32 m tall, so its top or bottom edge leaves the frame at around 0.6–0.7 m unless the camera is aimed at the panel's vertical centre. The size check then fails three times and the script stops.

### 4.4 Other findings

- With the committed minimum drive (50), the scripts' requested 0.035 m/s actually runs at about 0.16 m/s, about 4.5× faster than they assume.
- None of the scripts records the start pose or reverses, which the rubric requires.

### 4.5 The docking target

A hanging board in an aluminium frame. Its face is **wood-grain brown**, about 0.42 m wide; the brown area is about 0.25 m tall, with black tape bands top and bottom. The surroundings are mostly grey, white and black, with brown desk and bench edges in places.

Colour measured on the robot camera (Dec 8, 6:30 p.m., normal exposure), as HSV on OpenCV's 0–180 hue scale:

| Region | Hue | Saturation | Value |
|---|---|---|---|
| Brown face | 19–22 | 214–255 | 85–134 |
| Wall | 33–38 | 75–160 | 170–226 |
| Black tape | 31–35 | 149–241 | 34–49 |
| Desk (grey) | 25–38 | 184–255 | 8–18 |
| Bench top (brown) | 19–35 | 85–255 | 45–247 |

Threshold chosen: **H 14–27, S ≥ 150, V 65–220**. On the 6:30 p.m. frame the face was segmented as one block of 385 × 229 px at about 1 m; the next-largest brown region was 70× smaller.

---

## 5. Docking: `camera_dock_v2.py`

**Location:** `coursework/week11_hw/camera_dock_v2.py`, added alongside the teammates' scripts (their files are untouched).

### 5.1 Requirements

Recognise the board from about 2 m, possibly 45° to the left or right; turn to align; drive in; stop about 10 cm from the board; return to the starting position and heading.

### 5.2 How it works

1. **Recognise.** Brown colour mask → largest region → depth points inside it (eroded) → trimmed plane fit (SVD, same method as `box_pose_rgbd.py`). Gives camera depth, sideways offset, bearing and the panel face angle. If the panel isn't visible, turns 20° at a time, alternating left and right, up to 60° each side.
2. **Align.** If the face is turned more than 4° or the robot is more than 4 cm off the panel's centre line: turn, drive to a point 0.9 m straight out from the panel centre, turn to face it square-on. Up to two passes.
3. **Approach.** Legs of up to 0.6 m, re-measuring and correcting heading after each, until camera depth 0.40 m.
4. **Final leg.** Blind on `/odom`: `camera depth + 0.028 − gap`.
5. **Return.** Every move is a pure turn or straight drive measured on `/odom`, saved to `~/.fridgebot_dock_moves.json` as it finishes. After a 3 s pause the moves are replayed in reverse. `--undock` completes an interrupted return.

### 5.3 Command line

| Option | Effect |
|---|---|
| `--preview` | Measure only (default) |
| `--drive` | Full mission |
| `--undock` | Reverse the recorded moves |
| `--image FILE` | Offline check of the colour mask |
| `--gap M` | Final bumper gap, default 0.10 m |
| `--standoff M` | Alignment point distance, default 0.90 m |
| `--pause S` | Seconds docked before returning, default 3 |
| `--no-return` | Stay docked |

### 5.4 Key constants (top of the file)

`CAM_X = 0.2286`, `CAM_Y = 0.1397` (camera mount from the Week 11 README), `BUMPER_OFFSET = 0.028`, `HANDOFF_DEPTH = 0.40`, `DRIVE_SPEED = 0.06`, `TURN_SPEED = 0.40`, `DRIVE_LEAD = 0.03`, `ODOM_MAX_AGE = 0.50`, `ODOM_WAIT = 3.0`, `STRIP_PX = 41`, `MIN_FILL = 0.60`.

### 5.5 Safety checks (carried over from the teammates' code)

Refuses to move unless it is the only `/cmd_vel` publisher and the motor interface is subscribed; rejects stale or mismatched camera frames; stops a drive if the robot drifts more than 4 cm sideways or 5° in heading, or makes no measured progress for 2 s.

### 5.6 Versions

| Version | Change | Status |
|---|---|---|
| v1 | Initial | Pushed to GitHub (`refactored-main`) |
| v2 | Holds still and waits up to 3 s for `/odom` instead of stopping after 0.3 s; reports when ICP publishes null poses (lost) | Copied to robot by `scp`; **not pushed** |
| v3 | Removes thin brown strips (desk edges) with a vertical opening; ignores brown pixels more than 20 cm from the face's median depth; robust width (1st–99th percentile); saves `~/dock_fail.png` when detection fails | Sent Dec 8, 8:10 p.m.; **not yet confirmed on the robot, not pushed** |

### 5.7 Offline testing

- Real robot frame: face detected cleanly.
- Synthetic depth scenes: depth within 1 cm and face angle within 1° at 2 m, including faces turned 45°; still correct with a brown desk strip touching the panel at 0.45–2 m (v3).
- 15 simulated missions with motion and sensor noise (panel ahead; 45° left out of view; 45° right out of view; face turned 45°): docked at 9–11 cm, within 3 cm of centre, returned within about 3 cm of the start.

---

## 6. Docking: on-robot testing (December 8)

| Time | Observation | Cause | Action |
|---|---|---|---|
| ~6:30 p.m. | Camera frame captured at about 1 m | — | Used to tune the brown threshold |
| ~7:45 p.m. | `--preview`: "Brown region is not panel-shaped"; image very dark (face V ≈ 17 vs 112 earlier) | Camera auto-exposure stuck dark (lighting unchanged) | Restarting the camera fixed it |
| ~7:50 p.m. | `--preview` OK: bumper gap 1.275 m, 11 cm left, 4.4° bearing, face 2.5°, width 0.39 m | — | — |
| ~7:51 p.m. | `--drive`: stopped before moving, "/odom is stale or missing" | Odometry not running; later the checking terminal was also unsourced | Restart robot interfaces |
| ~7:53 p.m. | Robot interfaces launch shut itself down | "Could not exclusively lock port /dev/ttyACM0": an old motor process held the Arduino | Find with `pgrep -af "robot_motor\|motor_interface"`, stop it, relaunch |
| ~8:00 p.m. | `ros2 topic hz /odom`: "not published" | Terminal not sourced (`ROS_DOMAIN_ID` empty) | `source scripts/ros_env.sh` |
| ~8:04 p.m. | `--drive`: turned +9.1°, then "/odom is stale" | v1 gave up after 0.3 s without odometry | v2 (wait up to 3 s) |
| ~8:08 p.m. | Alignment worked (turn +12.2°, drive 0.516 m, turn −7.9°), then "Brown region is not panel-shaped" at about 26.5 in (0.67 m) | Inferred: brown desk edge behind the panel merging into the mask at close range | v3 (strip and depth filtering, failure snapshot) |
| ~8:11 p.m. | `--undock`: "Need a motor subscriber…"; `/cmd_vel` unknown | Motor interface not running | Restart robot interfaces |
| ~8:40 p.m. | Camera at 1280×720, 30 fps; aligned depth missing | Comma format in profile arguments was ignored | `rgb_camera.color_profile:=640x480x15 depth_module.depth_profile:=640x480x15` |
| ~8:45 p.m. | Odometry 9.7 Hz (gaps ≤ 0.21 s), up from about 7 Hz | Lower camera load frees CPU for ICP | — |
| ~8:47 p.m. | Odometry 7.7 Hz (gaps ≤ 0.26 s); aligned depth 13.8 Hz; `/cmd_vel` 0 publishers / 1 subscriber | Possibly leftover processes using CPU | Pre-flight checks passed; ready for v3 run |

---

## 7. Git and repository incidents

### 7.1 Pushing from the base PC (December 8)

1. **Commit failed:** "unable to auto-detect email address". Fix: `git config --global user.name "no5eddie"` and `user.email` (use the GitHub account's email).
2. **Push failed:** "Password authentication is not supported". GitHub requires a token. Fix: `sudo apt install gh && gh auth login` (GitHub.com → HTTPS → authenticate Git → browser; the one-time code is shown in the terminal).
3. **Push rejected (non-fast-forward):** the local `refactored-main` was built on an old state and had no upstream. Fix: back up, `git reset --hard origin/refactored-main`, `git cherry-pick 204c83a`, push, `git branch --set-upstream-to=origin/refactored-main`.
4. **Decision:** keep Katie's `camera_dock.py` and add the new script as `camera_dock_v2.py`.

### 7.2 Pulling on the robot PC (December 8)

1. `git pull` refused: untracked hand-copied `camera_dock.py`, `dock_panel.py`, `hanging_panel_test.py` would be overwritten. They were moved to `~/dock_backup/`. `camera_dock.py` and `hanging_panel_test.py` matched GitHub; **`dock_panel.py` on the robot had unpushed edits** (kept in `~/dock_backup/dock_panel.py`).
2. The next pull produced conflicts in `motor_interface.py` and `navigation_params.py`, because of the robot's local commit `0ae8c84`.
3. The team clarified that **only docking is new on GitHub**. The merge was aborted (`git merge --abort`), the teammate's freshly edited `config/slam.yaml` was preserved via `~/slam_latest.yaml`, and only the docking scripts were copied in with `git show origin/refactored-main:<path> > <path>`.
4. Final robot state: only `config/slam.yaml` modified (teammate's edit), docking scripts as new files, all other tracked files identical to the robot's own commit.
5. A stash with last week's `slam.yaml` edit is still kept (`git stash list`).

---

## 8. Current state of every machine

### GitHub `refactored-main`
- Teammates' docking scripts and Week 11 code
- `camera_dock_v2.py` **v1 only**
- Non-docking files older than the robot's (per the team)

### Robot PC (`~/MAE6270-FridgeBot`, local branch `refactored-main`, HEAD `0ae8c84`)
- Week 13 tuning committed locally, not pushed
- `config/slam.yaml`: teammate's Dec 8 version (uncommitted). Check it still contains `transform_timeout`.
- `coursework/week11_hw/`: `camera_dock_v2.py` (latest copy sent by `scp`), plus the teammates' scripts as untracked files
- Backups: `~/dock_backup/`, `~/slam_latest.yaml`, a git stash, `*.bak` files
- Move log (if a run was interrupted): `~/.fridgebot_dock_moves.json`
- Failure snapshot (v3): `~/dock_fail.png`

### Base PC (Eric)
- `gh` installed and logged in as `no5eddie`; git identity set
- Automatic time sync off (`sudo timedatectl set-ntp true` to restore once the assignment is done)
- `ROS_DOMAIN_ID=3` in `~/.bashrc`

---

## 9. Open issues and next steps

1. **Confirm v3 of `camera_dock_v2.py` on the robot.** If detection fails, inspect `~/dock_fail.png`.
2. **Calibrate the final gap.** Run `--gap 0.15 --no-return`, measure, adjust `--gap` or `DRIVE_LEAD`.
3. **ICP odometry reliability.** Test whether it loses track on turns (orientation all zeros on `/odom`, low `ratio=` in terminal 1) or slows under CPU load. Candidate fixes: `Odom/ResetCountdown 1`, gentler turns, lower camera load (already at 640×480, 15 fps).
4. **Camera exposure** sometimes starts dark. Restarting the camera fixes it; manual exposure is an alternative (`rgb_camera.enable_auto_exposure:=false rgb_camera.exposure:=400 rgb_camera.gain:=80`).
5. **Push** the latest `camera_dock_v2.py` from the base PC.
6. **Reconcile GitHub with the robot.** Push the robot's current Week 13 files so the repo matches what actually runs; resolve the `dock_panel.py` edits; decide on the stash.
7. **Week 13 deliverables:** autonomous-return video, final screenshot with both trajectories, re-recorded teleoperation video once odometry is reliable.
8. **Security:** move `fridge_token.txt` out of the repository folder; never commit it.

---

## 10. Command reference

### 10.1 Docking test (robot PC)

```bash
# Terminal 1: motors, LiDAR, odometry
cd ~/MAE6270-FridgeBot && source scripts/ros_env.sh
pgrep -af "robot_motor|motor_interface"     # must print nothing
ros2 launch ./launch/robot_interfaces.launch.xml

# Terminal 2: camera at low resolution
cd ~/MAE6270-FridgeBot && source scripts/ros_env.sh
ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=true align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x15 depth_module.depth_profile:=640x480x15

# Terminal 3: checks
cd ~/MAE6270-FridgeBot && source scripts/ros_env.sh
ros2 topic hz /odom                                            # ~8-10 Hz
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw  # ~14-15 Hz
ros2 topic info /cmd_vel                                       # 0 publishers, 1 subscriber

# Terminal 4: docking
cd ~/MAE6270-FridgeBot && source scripts/ros_env.sh && cd coursework/week11_hw
python3 camera_dock_v2.py --undock          # clear any recorded moves
python3 camera_dock_v2.py --preview
python3 camera_dock_v2.py --drive --gap 0.15
```

### 10.2 Week 13 navigation (robot PC)

```bash
ros2 launch ./launch/robot_interfaces.launch.xml                         # T1
bash scripts/start_navigation.sh 2>&1 | tee ~/nav_log.txt                # T2
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$PWD/config/slam.yaml" use_sim_time:=false          # T3
ros2 service call /route/return std_srvs/srv/Trigger '{}'                # T4, at the destination
grep -iE "progress|extrapol|fail|abort|collision" ~/nav_log.txt | tail   # diagnosis
```

### 10.3 Clock sync (base PC, when no internet)

```bash
sudo timedatectl set-ntp false
sudo date -s "@$(ssh victor@172.16.0.5 'date +%s.%N')"
ssh victor@172.16.0.5 'date +%s.%N'; date +%s.%N      # difference should be < 0.1 s
```

### 10.4 Bring only the docking folder from GitHub to the robot

```bash
cd ~/MAE6270-FridgeBot
git fetch origin
git checkout origin/refactored-main -- coursework/week11_hw/
```

### 10.5 Push from the base PC

```bash
git pull --rebase
git add <file>
git commit -m "message"
git push
```

### 10.6 Copy a file to the robot without git

```bash
scp ~/Downloads/camera_dock_v2.py victor@172.16.0.5:~/MAE6270-FridgeBot/coursework/week11_hw/
```

---

## 11. Lessons learned

- **Source the environment in every terminal.** Most "topic not published" errors were unsourced terminals on domain 0.
- **A working ping does not mean ROS discovery works.** Check the domain, the discovery range and the firewall.
- **Keep the two computers' clocks within 0.1 s.** Cross-machine timestamps (RViz2 goals) are checked against the robot's clock.
- **Read the first error, not the last.** The log that mattered was usually one line (`extrapolation`, `Failed to compute odom pose`, `Could not exclusively lock port`).
- **`ros2 topic hz` can mislead.** ICP keeps publishing null poses when lost, and a stationary test hides turn-related failures.
- **CPU is the shared constraint** on the ThinkPad: camera resolution, controller rate and MPPI batch size all compete with ICP odometry.
- **Open-loop motors need a minimum drive.** Small velocity commands do not overcome static friction, especially when turning in place.
- **One change at a time, with a log line deciding the next step,** avoids going back and forth on the same setting.
- **Keep GitHub in sync with the robot,** or every pull becomes a merge problem.
