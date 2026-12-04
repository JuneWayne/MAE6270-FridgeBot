# Week 12 mapping with RTAB-Map

Make one Velodyne map and one RealSense D435i map. Use a new run name for each map. The examples use `lab1`. To drive by selecting waypoints, use the [live navigation procedure](../navigation/README.md).

## Prepare both computers

1. Install the mapping and sensor packages. [Computer setup](../setup/README.md#install-packages-once) · [Dashboard packages](../sensors/README.md#install-the-sensor-display-packages-once)
2. Prepare each terminal in the project folder. [Terminal setup](../setup/README.md#prepare-each-terminal)
3. Stop previous Nav2, mapping, and odometry programs.
4. Start the robot motor interface. [Motor startup](../control/README.md#start-the-robot-computer)
5. Start joystick control on the base. [Joystick startup](../control/README.md#drive-with-the-joystick)

Keep both control terminals open. Each mapper starts its own odometry. Use one mapper at a time.

## Make the Velodyne map

Connect the VLP-16 to the robot Ethernet port. Switch on LiDAR power. Run each command in a separate terminal.

| Step | Computer | Command |
|---|---|---|
| 1 | Robot | `bash scripts/vlp16.sh lidar` |
| 2 | Robot | `ros2 topic echo /velodyne_points --once --field header --qos-reliability best_effort` |
| 3 | Robot | `bash scripts/vlp16.sh map lab1` |
| 4 | Robot | `bash scripts/start_camera.sh` |
| 5 | Base | `python3 -m fridgebot.sensors.fridgebot_dashboard` |
| 6 | Base | `bash scripts/vlp16.sh view` |

At step 2, check for `frame_id: velodyne`. Step 3 uses the default ICP distance settings. For the earlier 0.8 m trial, add `--max-translation 0.8` to step 3. This limits one scan correction.

Complete the drive and export steps below before changing sensors. Stop the Velodyne driver after export. Stop the USB camera program before starting the D435i driver.

## Make the D435i map

Connect the D435i to a USB 3 port. Close other programs that use this camera. Run each command in a separate terminal.

| Step | Computer | Command |
|---|---|---|
| 1 | Robot | `bash scripts/d435i.sh camera` |
| 2 | Robot | `bash scripts/d435i.sh map lab1` |
| 3 | Base | `bash scripts/d435i.sh view` |

Wait for `RealSense Node Is Up!` before step 2. The mapping script enables depth alignment. In RViz, add an **Image** display. Set its topic to `/camera/camera/color/image_raw`. Set **Reliability Policy** to **Best Effort**.

## Drive and record each run

1. Start one continuous video per sensor. Show the team members' faces and the robot ID at the start.
2. Keep the robot outside the operator's view at the base station.
3. In RViz, set **Fixed Frame** to `map`.
4. Wait for **Occupancy map** to show a grid on `/rtabmap/map`.
5. Drive slowly past a corner or doorway. Keep visible surface detail in the D435i image.
6. Show the joystick, live color image, and changing map together.
7. Return through a mapped area.
8. Release the joystick.
9. Enable **Accumulated 3D cloud**.
10. Save several PNG screenshots from different angles before stopping the mapper.

## Save the map

1. Press **Ctrl+C** in the mapping terminal.
2. Wait for the shell prompt while RTAB-Map saves the database.
3. Run the export command for the sensor on the robot.
4. Run the PNG command for the same sensor.

| Sensor | Export command | PNG command |
|---|---|---|
| Velodyne | `bash scripts/vlp16.sh export lab1` | `pnmtopng ~/slam_hw/lab1/lab1.pgm > ~/slam_hw/lab1/lab1.png` |
| D435i | `bash scripts/d435i.sh export lab1` | `pnmtopng ~/slam_hw/d435i_lab1/d435i.pgm > ~/slam_hw/d435i_lab1/d435i.png` |

Replace `lab1` in commands and paths with the run name. Check that each PNG covers the lab. Keep each database and its YAML and PGM files. For a live D435i grid, run `bash scripts/d435i.sh save` before stopping the mapper.

After both runs, stop the sensors and [stop the motors](../control/README.md#stop-the-system). Submit both videos, both grid PNGs, and the 3D screenshots. Include the images, installation steps, and map comparison in the 2–3 page report.

## Find a fault

| Indication | Check |
|---|---|
| No map | Run `ros2 node list` on the robot. Check for `/rtabmap/rtabmap` and the odometry node. |
| Missing transform | Run `ros2 run tf2_ros tf2_echo map velodyne` for LiDAR. Use `camera_link` for the D435i. |
| ICP loses scan matches | Stop driving. Check the odometry log. If tracking stays lost, save the run. Start a new run near distinct surfaces. |
| D435i format error | Close other camera programs. Check the USB connection. Try a supported profile, such as `bash scripts/d435i.sh camera --profile 640x480x15`. |
| Topics appear only on the robot | Check [network discovery](../setup/README.md#check-the-network). |

For other options, run `bash scripts/vlp16.sh --help` or `bash scripts/d435i.sh --help`.
