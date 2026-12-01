# Start the motors and manual controls

[FridgeBot start menu](../../README.md)

Run all commands from the repository root. Complete the [computer setup](../setup/README.md) first. Use one motion command source at a time.

## Prepare the Arduino

Upload the program once. Upload again only after a code change or board replacement.

1. Stop `start_robot.sh` before an upload.
2. Close **Serial Monitor**.
3. Close **Serial Plotter**.
4. Install `DualVNH5019MotorShield` through Arduino IDE Library Manager, if necessary.
5. Open `week7_motor_control/week7_motor_control.ino`.
6. Select **Arduino Uno**.
7. Select the Arduino USB port.
8. Click **Upload**.
9. Wait for a successful upload.
10. Close Arduino IDE.

The Arduino runs its saved program without Arduino IDE.

## Start the robot computer

Use this command for either control mode.
Switch on the motor power before you start the interface.

```bash
cd ~/MAE6270-FridgeBot
bash start_robot.sh
```

Keep this terminal running.
Wait for these messages:

```text
Ready on /dev/ttyACM0; waiting for /cmd_vel
Arduino: READY
```

If the Uno is already running, the first command reply can appear as
`Arduino: OK (serial link confirmed)` instead of the startup message.
The `Ready on` line alone confirms only that the computer opened the serial port.

The default port is `/dev/ttyACM0`.
To find the actual port, run in another terminal:

```bash
python3 -m serial.tools.list_ports -v
```

For a different port, use `bash start_robot.sh /dev/ttyACM1`.
Keep Serial Monitor closed while the motor interface runs.

## Base computer: joystick control

1. Connect the joystick to the base computer.
2. Set the stick to its centre position.
3. Stop `motion_command.py` if it is running.

For WSL, attach the joystick USB device to Ubuntu first.
To find the joystick device ID, run:

```bash
cd ~/MAE6270-FridgeBot
source ros_env.sh
ros2 run joy joy_enumerate_devices
```

Start joystick control:

```bash
cd ~/MAE6270-FridgeBot
bash start_base.sh
```

Keep this terminal running.
The default joystick ID is `0`.
For joystick ID `1`, use `bash start_base.sh 1`.

The script starts both base programs:

| Program | Function |
|---|---|
| `joy_node` | Publish joystick input on `/joy` with a 20 Hz repeat rate |
| `week8_joystick_teleop.py` | Send changed stick commands immediately on `/cmd_vel` and repeat the current command at 5 Hz |

The axis and speed settings are in `config/week8_joystick.yaml`.
Move the stick to request movement.
Release the stick to request a stop.
Press **Ctrl+C** to stop both joystick programs.

## Base computer: motion commands

1. Stop `start_base.sh` with **Ctrl+C** if it is running.
2. Keep `start_robot.sh` running on the robot computer.
3. Open a terminal on the base computer.
4. Run:

```bash
cd ~/MAE6270-FridgeBot
source ros_env.sh
python3 -m wheel_control.motion_command
```

Enter commands at the `motion>` prompt.
Distances use metres. Turn angles use degrees.

| Command | Function |
|---|---|
| `forward 0.1` | Add a forward movement request of 0.1 m |
| `backward 0.1` | Add a backward movement request of 0.1 m |
| `left 10` | Add a left turn request of 10 degrees |
| `right 10` | Add a right turn request of 10 degrees |
| `start` | Execute the queued sequence |
| `cancel` | Clear the queue before execution |
| `help` | Display the command instructions |

For example, enter:

```text
forward 0.1
start
```

Adding a movement only puts it in the queue. Type `start` to begin execution.
The program exits after the sequence. Run it again to enter another sequence.
Press **Ctrl+C** to stop the motion program.

This program estimates distance and angle from elapsed time.
Calibrate the motor speed before distance tests.
The requested RPM does not confirm the actual wheel RPM.

## Optional: display velocity commands

Open another terminal on either computer:

```bash
cd ~/MAE6270-FridgeBot
bash monitor_cmd_vel.sh
```

This script displays `/cmd_vel` continuously.
It is not required for motor control.
During forward movement, `linear.x` must be greater than zero.
After the movement ends, the velocity values must return to zero.
Press **Ctrl+C** to stop the display.

## Check the robot connection

Keep the motor interface open on the robot. In a second terminal, run `bash monitor_cmd_vel.sh`. Compare the velocity command with the Arduino reply in the motor terminal.

| Message | Meaning |
|---|---|
| `Arduino: READY` | The board started its motor program |
| `Arduino: OK (serial link confirmed)` | The board acknowledged a serial command |
| `Arduino: FAULT` | The motor shield reported a fault |
| `Arduino: ERR` | The board rejected the command |
| `Arduino: TIMEOUT` | The board stopped drive after a gap in serial commands |
| `ROS command timeout; both commands are zero` | The motor interface stopped receiving fresh velocity commands |

If the port is missing, use `python3 -m serial.tools.list_ports -v`. Select the device that appears when you connect the Uno. Close Serial Monitor before opening that port. The motor interface accepts the port as its first argument.

If the Arduino port gives `Permission denied`, run on the **robot computer**:

```bash
sudo usermod -aG dialout "$USER"
```

Log out of the robot computer. Log in again before you start the interface.

## Stop the system

1. Release the joystick or stop the motion program.
2. Check that the robot stops.
3. Press **Ctrl+C** in the base control terminal if it is still running.
4. Press **Ctrl+C** in the robot interface terminal.
5. Stop any camera or message display scripts with **Ctrl+C**.
6. Switch off the motor power.
