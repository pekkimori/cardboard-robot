# Four-servo webcam robot arm

The base servo turns the arm left and right. The elbow and wrist bend servos move in the same vertical plane. The last wrist servo swivels the LED around an axis that points up when the wrist is level.

| Servo or output | Arduino Uno pin | Default commands |
| --- | --- | --- |
| Base rotation | D9 | 80–100° |
| Elbow bend | D3 | 80–100° |
| Wrist bend | D5 | 80–100° |
| Wrist rotation | D6 | 75–105° |
| Tip LED | D8 | On or off |

Connect the servo signal wires to the pins above. Power the four servos from a regulated supply rated for their combined current and connect its ground to Arduino GND. Wire the tip LED with a series resistor. All servos start at command 90 unless you change the home values in [robot_arm.ino](robot_arm/robot_arm.ino).

## Hand controls

Show one hand and press **Space** to capture its neutral position at the current arm pose. Press **Space** again to pause. **Q** or **Esc** quits. Losing hand tracking pauses the arm. Pinch thumb and index finger to turn on the LED.

| Gesture | 3D IK (`--ik-3d`) | Direct control |
| --- | --- | --- |
| Move sideways | Move the tip along X | Bend the wrist |
| Move up or down | Move the tip along Y | Move the elbow |
| Move toward or away from the camera | Move the tip along Z | |
| Tilt the palm in the image | Rotate the wrist | Rotate the wrist |
| Pinch thumb and middle finger, keep the index finger extended, and move sideways | | Turn the base while holding the other joint commands |

In 3D IK, the base and both bend joints work together to position the LED. Wrist rotation follows palm tilt, and the solver accounts for the resulting movement of the LED. If the requested tip and wrist rotation have no solution within the joint limits, the controller holds the last reachable commands. Keep your palm facing the camera because the depth gesture uses apparent palm size.

In direct control, release the middle-finger pinch to keep the new base angle and resume control of the elbow and wrist from your hand's current pose.

## Run the preview

Use a Python version and platform with a compatible [MediaPipe wheel](https://pypi.org/project/mediapipe/#files).

On macOS or Linux:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python vision_controller.py --preview --ik-3d --calibration arm_calibration.json
```

On Windows:

```powershell
py -3 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe vision_controller.py --preview --ik-3d --calibration arm_calibration.json
```

The first run downloads Google's Hand Landmarker model. Use `--camera 1` to select a second camera. Click the preview window to give it keyboard focus. The green dot in the front and top views shows the LED position calculated from the commanded angles. The orange cross shows the hand's requested position. Omit `--ik-3d` to try direct control.

## Arm geometry and servo calibration

The measured pose in [arm_calibration.json](arm_calibration.json) is shown below. The drawing uses X forward, Y sideways, and Z up, with coordinates in centimeters. The controller reports lateral X, vertical Y, and forward Z in millimeters relative to the rotating base. Convert drawing coordinates `(x, y, z)` to controller coordinates `(10 × (y − 5), 10 × z, 10 × x)`.

| Point | Drawing `(x, y, z)` in cm | Offset from previous point in cm |
| --- | --- | --- |
| Base rotation center | `(0, 5, 0)` | |
| Bottom of elbow support | `(0, 0, 0)` | 5 sideways toward −Y |
| Elbow bend pivot | `(0, 0, 11)` | 11 up |
| Wrist bend pivot | `(12, 0, 11)` | 12 forward |
| Top of wrist drop | `(17, 0, 11)` | 5 forward |
| Wrist rotation pivot | `(17, 0, 8)` | 3 down |
| LED | `(22, 0, 8)` | 5 forward |

The wrist rotation pivot is 5.83 cm from the wrist bend pivot along a line angled 31.0° below horizontal. In this pose the wrist-to-LED diagonal is 10.44 cm at 16.7° below horizontal. The LED arm is perpendicular to the wrist rotation axis. The controller's reference tip position is `(-50, 80, 220)` mm.

| Field | Meaning |
| --- | --- |
| `elbow_to_wrist_mm` | Elbow pivot to wrist bend pivot. |
| `elbow.angle_at_90_deg` | Angle of the elbow-to-wrist link above horizontal at elbow command 90. |
| `wrist.angle_at_90_deg` | Angle of the wrist's forward segment relative to the elbow-to-wrist link at wrist bend command 90. |
| `base.angle_at_90_deg` | Yaw at base command 90. Positive yaw turns drawing +X toward +Y. |
| `base_to_elbow_forward_mm`, `led_side_offset_mm`, `base_to_elbow_up_mm` | Forward, sideways, and vertical offsets from the base rotation center to the elbow pivot at zero yaw. |
| `wrist_swivel.reference_command` | Wrist rotation command at which the LED extends straight forward from the rotation pivot. |
| `wrist_swivel.wrist_to_swivel_forward_mm`, `wrist_swivel.wrist_to_swivel_up_mm` | Forward and vertical offsets from wrist bend pivot to wrist rotation pivot with the wrist frame level. |
| `wrist_swivel.swivel_to_led_mm` | Distance from the wrist rotation axis to the LED. Positive wrist rotation turns the LED from drawing +X toward +Y when the wrist is level. |
| Each `degrees_per_command` | Signed change in physical joint angle per servo command degree. Positive elbow and wrist bend raise their forward links. |
| `hand_gain_mm` | Tip travel for one short frame dimension of hand movement. Start at 80. |
| `depth_gain_mm` | Depth sensitivity to apparent palm size. Start at 60. A positive value moves the tip along +Z as the hand approaches the camera. |

The supplied calibration treats the measured pose as command 90 on all four servos and starts with `degrees_per_command` set to +1. Check the physical home angles and the direction and scale of a small command change on each servo. Enter a negative scale if a servo moves opposite to the direction described above.

Existing calibrations with a forward-facing roll shaft can still use `wrist_to_led_mm` for the projection along that shaft and `roll.led_up_mm` and `roll.led_side_mm` for the perpendicular offsets at `roll.reference_command`. Calibrations using `fixed_roll_command` still hold wrist rotation at that command. Both formats default to an elbow-height origin when `base_to_elbow_up_mm` is omitted.

### Jog and measure the joints

Upload the current [robot_arm.ino](robot_arm/robot_arm.ino) once. Then run [arm_serial.py](arm_serial.py) on the computer connected to the Uno. The script requires Python and `pyserial`. Close the webcam controller and Arduino Serial Monitor first.

```sh
python3 -m pip install pyserial
python3 -m serial.tools.list_ports
python3 arm_serial.py --port /dev/cu.usbmodem1101
```

Use the port shown by `list_ports`. On Windows, open PowerShell in the repo folder and run `py arm_serial.py --port COM4`, replacing `COM4` with the listed port. Enter the jog commands in the same PowerShell window. If you already installed the controller dependencies in `.venv`, use its Python to run the script.

1. Support the arm and give the links clearance. The jogger opens without enabling the servos, so you can edit their startup positions before moving. The first jog enables every servo at its saved home command.
2. Enter `1` for elbow bend, `2` for wrist bend, `3` for wrist rotation, or `4` for base yaw. Enter `+` or `-` for a single command-degree step, or `+5` or `-5` for five. The prompt shows the selected joint's command and firmware limits. Use a protractor or reference marks to measure the physical angle.
3. Enter a command like `1+5 2-3` to move the elbow and wrist bend together. The jogger displays all four commands after the move. Start with small changes and leave clearance before the cardboard folds or strains. For individual joint limits, return each joint to home before measuring the next one and record the comfortable low and high commands. Press Ctrl+C to interrupt a move or enter `q` to quit at the prompt. The board holds the last position while powered.
4. Select a joint and enter `limits 75 100` to save a minimum of 75 and a maximum of 100. Enter `limits 75 100 88` to also set its startup command to 88. The limits must contain the home command and, once the servos have been enabled, the current command. Move inside the new range before narrowing it. The Uno saves the settings in EEPROM and uses them after a reset, including in webcam control. The `JOINTS` table in the sketch supplies defaults before the first save.
5. For 3D IK, measure the signed angle at two distinct commands within that range. Set `degrees_per_command` to the physical angle change divided by the command change. For elbow, wrist bend, and base, use the measured angle at command 90 for `angle_at_90_deg`. If neither measurement is at 90, project to it using the measured scale. For wrist rotation, record the command where the LED extends straight forward as `wrist_swivel.reference_command`.

### Test servo pulses at the end of travel

Select a joint and jog it to the end you want to test. To test beyond command `180`, set that joint's maximum to `180` with `limits` and jog there while checking clearance. To test below command `0`, set its minimum to `0` and jog there.

Enter `pulse` to switch the selected joint to pulse testing. Each `+` or `-` changes its pulse by 10 µs. The jogger shows the pulse and the test window, which extends up to 100 µs from your starting point within 500–2500 µs. A joint limit inside the normal command range still bounds the test on that side. Back off as soon as the link stops moving freely or the servo buzzes, since SG90 variants can reach their mechanical stops at different pulse widths.

Enter `back` to restore the starting pulse and resume normal jogging. The Uno also restores it when you quit, press Ctrl+C, or go 10 seconds without a pulse step.

## Run with the arm

1. Upload [robot_arm.ino](robot_arm/robot_arm.ino) to the Uno using the Arduino IDE with the **Servo** library. Check the home positions and joint clearances. The servos move to their home commands on first enable.
2. Close the Arduino IDE's Serial Monitor, then use the board's port in the command below. On Linux the port may be `/dev/ttyACM0`. On Windows use `.venv\Scripts\python.exe` and a port such as `COM4`.
3. Press **Space** in the webcam window and test each motion in small steps.

```sh
.venv/bin/python vision_controller.py --port /dev/cu.usbmodem1101 --ik-3d --calibration arm_calibration.json
```

For direct control, pass only `--port` and the port name. Set the travel limits in the jogger. The controller reads those limits when it enables the arm. The sketch moves each servo toward its target in one-degree steps and holds the last commanded position if valid moves stop arriving.

The Python controller and Arduino sketch use the same serial order. A move is `M <elbow> <wrist bend> <wrist roll> <base yaw> <LED bit>`. The `ARMED` reply reports current command, minimum, and maximum for each servo in that order.
