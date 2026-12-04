# Manual motor control

Use one control program at a time. Stop Nav2 before manual control. Start each terminal in the project folder. [Computer setup](../setup/README.md#prepare-each-terminal)

## Prepare the Arduino

Upload the firmware before first use, after a firmware change, or after board replacement.

1. Stop the motor interface.
2. Close **Serial Monitor** and **Serial Plotter**.
3. In Arduino IDE, install the `DualVNH5019MotorShield` library.
4. Open `hardware/week7_motor_control/week7_motor_control.ino`.
5. Select **Arduino Uno**.
6. Select the board 0 port, `/dev/ttyACM0`.
7. Click **Upload**.
8. After the upload succeeds, close Arduino IDE.

## Start the robot computer

1. Switch on motor power.
2. Run `bash scripts/start_robot.sh`.
3. Wait for `Arduino: READY` or `Arduino: OK (serial link confirmed)`.

Keep this terminal open. The message `Ready on /dev/ttyACM0; waiting for /cmd_vel` confirms that the serial port opened.

## Drive with the joystick

1. Connect the joystick to the base computer. For WSL, attach the USB device to Ubuntu.
2. Centre the joystick.
3. On the base, run `bash scripts/start_base.sh`.
4. Move the joystick to drive.
5. Release the joystick to stop.

The default joystick ID is 0. To list devices, run `ros2 run joy joy_enumerate_devices`. For ID 1, run `bash scripts/start_base.sh 1`. [Joystick settings](../../config/week8_joystick.yaml)

## Drive with a command sequence

1. Stop joystick control with **Ctrl+C**.
2. On the base, run `python3 -m fridgebot.drive.motion_command`.
3. At the `motion>` prompt, enter one movement per line.
4. Enter `start` to execute the sequence.

| Command | Action |
|---|---|
| `forward 0.1` or `backward 0.1` | Add a movement of 0.1 m |
| `left 10` or `right 10` | Add a turn of 10° |
| `cancel` | Clear the sequence before execution |
| `help` | Show the available commands |

The program estimates motion from elapsed time. Calibrate speed before distance tests. The program exits after the sequence. Press **Ctrl+C** to interrupt it.

## Check a fault

| Indication | Check |
|---|---|
| No motion | Run `bash scripts/monitor_cmd_vel.sh`. For forward motion, `linear.x` must be positive. At rest, the command must return to zero. |
| Missing port | Run `python3 -m serial.tools.list_ports -v` on the robot. Check the Arduino USB connection. |
| `Permission denied` | On the robot, run `sudo usermod -aG dialout "$USER"`. Log out. Log in again. |
| `Arduino: FAULT` or `Arduino: ERR` | Check the motor shield for a fault or the serial command for an error. |
| `Arduino: TIMEOUT` | Check the serial command stream. |
| `ROS command timeout; both commands are zero` | Check the velocity command source. |

## Stop the system

1. Stop the robot with the active control program.
2. Check that the wheels have stopped.
3. Press **Ctrl+C** in the base control terminal.
4. Press **Ctrl+C** in the motor interface terminal.
5. Stop any sensor programs.
6. Switch off motor power.
