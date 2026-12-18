# Webcam inverse kinematics for the Arduino robot arm

In IK mode, hand movement starts from the arm's current pose. Move your hand right or left to change the LED target's X coordinate and up or down to change Y. The computer solves the elbow and wrist bend commands together. The elbow is the fixed origin. X and Y are in the elbow and wrist bend plane, with X right and Y up when you view that plane from the calibration side.

This model assumes the **elbow and wrist bend axes are parallel**. The Z-axis wrist rotator moves in a separate plane. The supplied calibration holds Z at servo command 90 so an off-center LED stays in the same depth plane. The pin assignments are D3 for elbow, D5 for wrist bend, D6 for Z rotation, and D8 for the original small LED circuit.

## Wiring and calibration drawings

- [SG90, Arduino Uno and LED wiring](docs/sg90_wiring.png)
- [Calibration sketch with all three motors marked](docs/ik_calibration_three_motors.png)
- [Distance and angle reference](docs/ik_calibration_annotated.png)

The downloadable packages are in [releases](releases/).

## Run the preview

1. In a terminal, open the extracted `robot_arm_ik` folder. Install Python 3.12 if you need a Python version that works with a [supported MediaPipe platform](https://pypi.org/project/mediapipe/#files).
2. On macOS or Linux, run:

   ```sh
   python3 -m venv .venv
   .venv/bin/python -m pip install -r requirements.txt
   .venv/bin/python vision_controller.py --preview --ik
   ```

   On Windows, run:

   ```powershell
   py -3 -m venv .venv
   .venv\Scripts\python.exe -m pip install -r requirements.txt
   .venv\Scripts\python.exe vision_controller.py --preview --ik
   ```

3. Click the webcam window, show one upright hand, and press **Space**. This sets the hand origin and enables control. Press Space again to pause. **Q** or **Esc** quits. Pinch thumb and index finger to switch the LED on while pinched.

The first run downloads Google's vision model. Use `--camera 1` if you need to select a second camera. The preview uses example geometry until you supply a calibration. In its diagram the green dot is the LED position calculated from the commanded angles. The orange cross is the hand's requested target. When the target exceeds reach or joint limits, the controller holds its last reachable planar command while you bring your hand back. The Arduino also pauses if USB commands stop.

## Measure the arm

Set the rotator to the position you'll use during IK. With the current Arduino sketch, all three servos home at command **90**. You can open the webcam controller without `--ik` to use the original direct controls. On first enable the board can move to its home angles immediately. Support the arm, keep wires clear, and verify the starting pose and clearances before testing.

Look straight at the bend plane from the side. Measure the center of the first output shaft, the center of the second output shaft, and the center of the LED as projected into that plane. If the LED is off the Z axis, keep Z at its chosen command throughout the measurements. Set the values in `arm_calibration.json`.

| Field | What to enter |
| --- | --- |
| `elbow_to_wrist_mm` | Center of the elbow pivot to center of the wrist bend pivot, in millimeters. |
| `wrist_to_led_mm` | Center of the wrist bend pivot to the LED center, measured in the side view at the fixed Z angle, in millimeters. |
| `elbow.angle_at_90_deg` | With the elbow servo commanded to 90, measure the elbow-to-wrist link angle from horizontal right. Counterclockwise is positive. |
| `wrist.angle_at_90_deg` | With the wrist bend servo commanded to 90 and Z fixed, measure the wrist-to-LED line angle from horizontal right, then subtract the elbow-to-wrist line angle. Use the equivalent angle between −180° and 180°. |
| Each `degrees_per_command` | Start at `1.0` if increasing the servo command makes that joint's physical angle more positive, or `-1.0` if it makes it more negative. For a closer fit, divide the signed change in physical angle by the change in command measured across two known positions. |
| `hand_gain_mm` | Tip travel for one short camera-frame dimension of hand movement. Start at 80 and lower it for finer control. |
| `fixed_roll_command` | The Arduino's Z home command used for measuring, usually 90. The LED center must lie on the rotation shaft to use the independent palm-tilt option, enabled by setting this value to `null`. |

Example of the angle convention only. If the elbow-to-wrist link points 25° above horizontal and the wrist-to-LED line points 30° below horizontal when the command for each bend joint is 90, enter `25` for the elbow and `-55` for the wrist. Use your own measurements. A slightly bent starting pose gives the solver a well-defined bend direction.

## Run with the arm

The original sketch uses the same serial protocol. If it is already uploaded, keep it. If you need it, open [robot_arm.ino](robot_arm/robot_arm.ino) in the Arduino IDE. It uses the Arduino **Servo** library.

Close the Arduino IDE's Serial Monitor. Quit any preview session, then run with your board's port and your calibration. Test **Preview** with your measurements first by adding `--calibration arm_calibration.json` to the preview command.

```sh
.venv/bin/python vision_controller.py --port /dev/cu.usbmodem1101 --ik --calibration arm_calibration.json
```

Use the port listed in Arduino IDE. On Linux this may be `/dev/ttyACM0`. On Windows use `.venv\Scripts\python.exe` and a port such as `COM4`.

The Uno enforces the joint limits in the sketch's `JOINTS` table. Factory file defaults are 80–100° for the elbow and wrist bend, and 75–105° for the Z rotator. Start with small gestures and check clearance as both bend joints move together. The preview shows the commanded model pose, so allow for servo lag and calibration error on the physical arm.

The analytic solution uses the two-link law of cosines and retains the current bend direction during a session. [Two-link inverse kinematics reference](https://motion.cs.illinois.edu/RoboticSystems/InverseKinematics.html)
