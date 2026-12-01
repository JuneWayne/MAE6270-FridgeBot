# Map VICTOR Lab with RTAB-Map

[FridgeBot start menu](../../README.md)

Make two runs. Use the Velodyne VLP-16 for the first map. Use the Intel RealSense D435i for the second map. The **robot computer** runs the sensor, odometry, RTAB-Map, and motor interface. The **base computer** runs the gamepad and RViz. The dashboard can show the operator a live color image.

## 1. Prepare both computers

Complete the [computer and package setup](../setup/README.md) on the indicated computers. Use the [dashboard packages](../sensors/README.md#install-the-sensor-display-packages-once) for the driving image. Run each command from the repository root.

## 2. Start gamepad control

Use a separate terminal for each process. Keep the motor and gamepad terminals open through both runs.

1. **Robot** — Connect the Arduino through USB.
2. **Robot** — Switch on motor power.
3. **Robot, motor terminal** — Run `bash start_robot.sh`. Check for `Arduino: READY` or `Arduino: OK`. For a different USB port, see [Start the robot computer](../control/README.md#start-the-robot-computer).
4. **Base** — Connect the gamepad with the stick in the center position.
5. **Base, control terminal** — Run `bash start_base.sh`. The default device ID is `0`. The joystick node publishes `/joy`. The control program sends `/cmd_vel` to the motor interface.

Use one mapper at a time. Stop any previous mapping, standalone odometry, or Nav2 launch before each run. Each `map` command below starts its own odometry node. Use a new run name for each new map. The examples use `lab1`.

## 3. Make the Velodyne map

1. **Robot** — Connect the VLP-16 Ethernet cable to the robot computer. Set the wired interface to an unused address on the LiDAR subnet. Keep Wi-Fi for the base connection.
2. **Robot** — Switch on LiDAR power.
3. **Robot, sensor terminal** — Run `bash vlp16.sh lidar`. The driver receives the packets. The transform node publishes each scan on `/velodyne_points`.
4. **Robot, mapping terminal** — Check for one scan before launch.

   ```bash
   ros2 topic echo /velodyne_points --once --field header --qos-reliability best_effort
   ```

   Look for a timestamp and `frame_id: velodyne`. A quiet driver terminal is normal after startup.
5. **Robot, mapping terminal** — Start the mapper with the default ICP distance settings.

   ```bash
   bash vlp16.sh map lab1
   ```

   The launcher connects the official RTAB-Map nodes to `/velodyne_points`. The `icp_odometry` node estimates motion. The `rtabmap` node uses each accepted estimate to place the scan. The distance options are optional.

   To repeat the team's **0.8 m trial**, add `--max-translation 0.8` to the map command at startup. This sets the largest correction ICP can accept for one alignment. It does not set the total distance the robot can travel. The separate option `--match-distance` sets the search distance for pairs of points. Keep both defaults for the first run.
6. **Robot, driving camera terminal** — Start the [color camera](../sensors/README.md#robot-computer-start-the-camera) with `bash start_camera.sh`. This stream gives the operator a view while LiDAR supplies the mapping data.
7. **Base, dashboard terminal** — Run `python3 fridgebot_dashboard.py`. Check that the live color image changes.
8. **Base, RViz terminal** — Run `bash vlp16.sh view`.
9. Complete [Drive and check the map](#5-drive-and-check-the-map).
10. Complete [Save the results](#6-save-the-results) for the Velodyne run.
11. Stop the Velodyne sensor with **Ctrl+C** in its terminal.
12. Stop `start_camera.sh` with **Ctrl+C** before the D435i run. This releases the camera.

## 4. Make the D435i map

1. **Robot** — Connect the D435i to a USB 3 port. Close any viewer or capture program that opens this camera directly.
2. **Robot, sensor terminal** — Run `bash d435i.sh camera`. Wait for `RealSense Node Is Up!`. Keep this terminal open.
3. **Robot, mapping terminal** — Run `bash d435i.sh map lab1`.

   The launcher checks the raw depth and color streams. It enables depth alignment and waits for `/camera/camera/aligned_depth_to_color/image_raw` and `/camera/camera/color/camera_info`. The `rgbd_odometry` node uses the color and depth images to estimate motion. RTAB-Map records a separate camera database.
4. **Base, RViz terminal** — Run `bash d435i.sh view`. Close the previous RViz window first if it is still open.
5. **Base, RViz** — Click **Add** in **Displays**.
6. Select **Image** under **By display type**.
7. Click **OK**.
8. Set the **Image** topic to `/camera/camera/color/image_raw`.
9. Set the topic's **Reliability Policy** to **Best Effort**. Keep the color image visible beside the map.
10. Complete [Drive and check the map](#5-drive-and-check-the-map).
11. Complete [Save the results](#6-save-the-results) for the D435i run.

## 5. Drive and check the map

1. **Base, RViz** — Check **Displays → Global Options → Fixed Frame**. The preset uses `map`.
2. Expand **Occupancy map**. Check for **Map received** on `/rtabmap/map`. One received message confirms an initial grid.
3. Select the checkbox for **Accumulated 3D cloud** in **Displays**. This **PointCloud2** display uses `/rtabmap/cloud_map`. The preset starts with this display off.
4. **Base, gamepad** — Drive slowly past a corner or doorway. For the D435i, keep objects with visible texture in view. Make gradual turns so successive scans or images overlap.
5. **Base, RViz** — Watch the new area appear on the grid. Check that the mapped surfaces stay in place as the robot moves. The dashboard's `/velodyne_points` shows only the current scan.
6. **Base, gamepad** — Drive through the rest of the lab. Return through a mapped area so the mapper can recognize it again.
7. Release the stick at the end of the run.

## 6. Save the results

1. **Base, RViz** — Save several PNG screenshots of **Accumulated 3D cloud** before stopping the mapper. Clear the **Occupancy map** checkbox for an unobstructed view. Drag with the left mouse button in the central map view to change the angle. Use the base computer's screenshot tool for each view.
2. **Robot, mapping terminal** — Press **Ctrl+C** once.
3. Wait for the shell prompt. RTAB-Map writes the database before it exits.
4. **Robot, mapping terminal** — Export the run that just ended. Use the block for that sensor. The second command converts the exported grid to the homework PNG.

   **Velodyne VLP-16**

   ```bash
   bash vlp16.sh export lab1
   pnmtopng ~/slam_hw/lab1/lab1.pgm > ~/slam_hw/lab1/lab1.png
   ```

   **Intel D435i**

   ```bash
   bash d435i.sh export lab1
   pnmtopng ~/slam_hw/d435i_lab1/d435i.pgm > ~/slam_hw/d435i_lab1/d435i.png
   ```

5. Open the exported PNG in an image viewer. Check that the grid covers the lab. Keep the database for each sensor. Keep each YAML beside its PGM for Week 13 navigation.

   | Robot run folder | RTAB-Map database | Navigation map | Report image |
   |---|---|---|---|
   | `~/slam_hw/lab1/` | `lab1.db` | `lab1.yaml`, `lab1.pgm` | `lab1.png` |
   | `~/slam_hw/d435i_lab1/` | `d435i.db` | `d435i.yaml`, `d435i.pgm` | `d435i.png` |

   For a live D435i grid copy, use `bash d435i.sh save` in another robot terminal **before** step 2. It writes `d435i.png` and `d435i.yaml`. A later offline export updates the YAML to reference the PGM.
6. After the Velodyne run, return to step 11 of [Make the Velodyne map](#3-make-the-velodyne-map). After the D435i run, stop the camera driver with **Ctrl+C**. Follow [Stop the system](../control/README.md#stop-the-system).

**Week 12 submission.** Record one continuous video per sensor. Show the team members' faces and the robot ID at the start. Show the operator at the base station with the robot outside the operator's view. Show gamepad control, the live color image, and the changing 2D map together. For each sensor, submit the full 2D grid PNG and several 3D point cloud PNGs. Include the images, package installation, and a comparison of both maps in the 2–3 page report.

## If the map stops updating

| Symptom | Action |
|---|---|
| The robot receives scans, but the base sees no topics | Start RViz from the same base terminal that received the scans. If the lab uses static peers, set `export ROS_STATIC_PEERS=172.16.0.5` with the actual robot Wi-Fi address in place of the example before starting RViz. Use the base Wi-Fi address on the robot if needed. |
| RViz shows **No map received** | Run `ros2 node list` on the robot. Look for `/rtabmap/rtabmap` and the odometry node. If only odometry is present, check the mapping terminal for a startup error. Use the sensor's `map` command with a fresh run name. |
| RViz reports a missing transform | In a robot terminal, run `ros2 run tf2_ros tf2_echo map velodyne` for LiDAR or `ros2 run tf2_ros tf2_echo map camera_link` for RGB-D. Wait for a transform. If none arrives, check odometry and the mapper on the robot first. |
| ICP reports `limit out of bounds` or `No matches available` | Stop driving. Read `tr: value/limit` and the correspondence ratio in the odometry log. If the ratio is below its threshold, a larger translation limit alone cannot restore the missing matches. Return slowly toward the last tracked view. If tracking stays lost, save the run and start a new run near distinct surfaces. |
| The camera reports `VIDIOC_S_FMT` or stops before publishing | Stop the D435i launch. Close other camera drivers, including `start_camera.sh`. Reconnect the camera to a USB 3 port. Retry with a supported profile, for example `bash d435i.sh camera --profile 640x480x15`. Start the mapper after the camera stays up. |

For other options, run `bash vlp16.sh --help` or `bash d435i.sh --help`. Both mapping launchers use the sensor frame by default. Use `--frame base_link` only when the robot publishes the measured transform to the sensor. Use `--planar` for a level floor. Use `odom` alone only for a separate odometry test or navigation.

To use the exported grid, follow [Navigate with a saved map](../navigation/README.md).
