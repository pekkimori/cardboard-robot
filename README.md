# Four-servo webcam robot arm

The base servo turns the arm left and right. The elbow and wrist bend servos move in the same vertical plane, and the wrist roll servo twists the tip around the wrist shaft.

| Servo or output | Arduino Uno pin | Default commands |
| --- | --- | --- |
| Base rotation | D9 | 80–100° |
| Elbow bend | D3 | 80–100° |
| Wrist bend | D5 | 80–100° |
| Wrist rotation (roll) | D6 | 75–105° |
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

In 3D IK, the base and both bend joints work together to position the LED. Wrist roll follows palm tilt, and the solver accounts for any movement of the LED around the roll axis. If the requested tip and roll have no solution within the joint limits, the controller holds the last reachable commands. Keep your palm facing the camera because the depth gesture uses apparent palm size.

In direct control, release the middle-finger pinch to keep the new base angle and resume control of the elbow and wrist from your hand's current pose.

## Run the preview

Use a Python version and platform with a compatible [MediaPipe wheel](https://pypi.org/project/mediapipe/#files).

On macOS or Linux:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python vision_controller.py --preview --ik-3d
```

On Windows:

```powershell
py -3 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe vision_controller.py --preview --ik-3d
```

The first run downloads Google's Hand Landmarker model. Use `--camera 1` to select a second camera. Click the preview window to give it keyboard focus. The green dot in the front and top views shows the LED position calculated from the commanded angles. The orange cross shows the hand's requested position. Omit `--ik-3d` to try direct control.

## Calibrate 3D IK

Fill in [arm_calibration.json](arm_calibration.json) with measurements from your arm. The model assumes a vertical base shaft, parallel elbow and wrist bend axes, and a roll shaft extending forward from the wrist bend pivot in the bend plane.

At base command 90, face in the same direction as the arm. Set +Z straight ahead in the bend plane, +X to your right, and +Y up. Use the base shaft as the horizontal origin and the elbow pivot as the height origin.

| Field | What to measure |
| --- | --- |
| `elbow_to_wrist_mm` | Elbow pivot to wrist bend pivot, measured in the bend plane. |
| `wrist_to_led_mm` | Distance from the wrist bend pivot to the LED measured **along** the roll shaft. Project the LED center onto the shaft to take this measurement. |
| `elbow.angle_at_90_deg` | Angle of the elbow-to-wrist link above horizontal when the elbow command is 90. |
| `wrist.angle_at_90_deg` | Angle of the roll shaft above horizontal when the wrist bend command is 90, minus the elbow-to-wrist link's angle above horizontal at that pose. |
| `base.angle_at_90_deg` | Yaw at base command 90. Use 0 for the coordinate convention above. Positive yaw turns +Z toward +X. |
| `base_to_elbow_forward_mm` | Signed distance along Z from the base shaft to the elbow pivot at zero yaw. Positive is forward. |
| `led_side_offset_mm` | Fixed lateral offset of the bend plane from the base shaft at zero yaw. Positive is to the right. |
| `roll.reference_command` | Wrist roll command used to measure the two LED offsets below. Start at 90. |
| `roll.led_up_mm` | LED offset perpendicular to the roll shaft and in the bend plane, measured at the roll reference. Positive points up with the roll shaft horizontal and facing forward. |
| `roll.led_side_mm` | LED offset from the roll shaft perpendicular to the bend plane, measured at the roll reference. Positive is to the right at zero base yaw. |
| Each `degrees_per_command` | Signed change in the joint's physical angle divided by the change in servo command. Positive roll turns an upward offset toward the right with the shaft facing forward. |
| `hand_gain_mm` | Tip travel for one short frame dimension of hand movement. Start at 80. |
| `depth_gain_mm` | Depth sensitivity to apparent palm size. Start at 60. A positive value moves the tip along +Z as the hand approaches the camera. |

Enter 0 for measured offsets that are zero. For example, an LED centered on the roll shaft has both `roll.led_up_mm` and `roll.led_side_mm` set to 0. An existing spatial calibration with `fixed_roll_command` still supports 3D IK at that command. To enable active wrist roll, replace that field with the `roll` object and remeasure the wrist geometry and offsets using the table.

Check the model with `--preview --ik-3d --calibration arm_calibration.json` before connecting the arm.

## Run with the arm

1. Upload [robot_arm.ino](robot_arm/robot_arm.ino) to the Uno using the Arduino IDE with the **Servo** library. Check the home positions and joint clearances. The servos move to their home commands on first enable.
2. Close the Arduino IDE's Serial Monitor, then use the board's port in the command below. On Linux the port may be `/dev/ttyACM0`. On Windows use `.venv\Scripts\python.exe` and a port such as `COM4`.
3. Press **Space** in the webcam window and test each motion in small steps.

```sh
.venv/bin/python vision_controller.py --port /dev/cu.usbmodem1101 --ik-3d --calibration arm_calibration.json
```

For direct control, pass only `--port` and the port name. Adjust the travel limits in the sketch's `JOINTS` table. The controller reads those limits when it enables the arm. The sketch moves each servo toward its target in one-degree steps and holds the last commanded position if valid moves stop arriving.

The Python controller and Arduino sketch use the same serial order. A move is `M <elbow> <wrist bend> <wrist roll> <base yaw> <LED bit>`. The `ARMED` reply reports current command, minimum, and maximum for each servo in that order.
