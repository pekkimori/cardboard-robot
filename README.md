# Webcam-controlled cardboard robot arm

A webcam tracks one hand and Python turns its movements into servo commands. An Arduino Uno moves the arm and switches the LED at its tip. In direct mode each gesture controls a joint. In 3D inverse kinematics (IK) mode Python calculates the joint angles needed to move the LED to a requested position.

| Part | Arduino pin | Default command range |
| --- | --- | --- |
| Elbow bend | D3 | 80–100° |
| Wrist bend | D5 | 80–100° |
| Wrist rotation | D6 | 75–105° |
| Base rotation | D9 | 80–100° |
| Tip LED | D8 | On or off |

Power the servos from a regulated supply rated for their combined current. Connect the supply ground to Arduino GND and wire the LED with a series resistor. The default startup command is 90° for each servo.

## Run the controller

Use Python 3.10 or newer with a compatible [MediaPipe wheel](https://pypi.org/project/mediapipe/#files). On macOS or Linux, run:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python vision_controller.py --preview --ik-3d --calibration arm_calibration.json
```

On Windows, create the environment with `py -3 -m venv .venv` and use `.venv\Scripts\python.exe` for the other commands.

The first run downloads the Hand Landmarker model. Use `--camera 1` for a second camera. Omit `--ik-3d --calibration arm_calibration.json` for direct control.

To move the physical arm, upload [robot_arm.ino](robot_arm/robot_arm.ino) to the Uno with the Arduino IDE and the Servo library. Close the Serial Monitor and replace `--preview` with `--port YOUR_PORT`. Find the port with `.venv/bin/python -m serial.tools.list_ports`. Check joint clearance before enabling movement.

## Hand controls

Show one hand and press **Space** to set its neutral position. Press **Space** again to pause or **Q** or **Esc** to quit. Losing hand tracking pauses movement. Pinch your thumb and index finger to turn on the LED.

| Gesture | Direct control | 3D IK control |
| --- | --- | --- |
| Move sideways | Bend the wrist | Move the tip along X |
| Move up or down | Bend the elbow | Move the tip along Y |
| Move toward or away from the camera | | Move the tip along Z |
| Tilt the palm | Rotate the wrist | Rotate the wrist |
| Pinch thumb and middle finger, then move sideways with the index finger extended | Turn the base | |

Keep your palm facing the camera for depth control, which uses apparent palm size. In the IK preview, the green dot shows the calculated tip position and the orange cross shows the requested position. The arm holds the last reachable position when a target is out of reach.

## Geometry and calibration

[arm_calibration.json](arm_calibration.json) stores the measured geometry in millimeters. At command 90°, the elbow pivot is 50 mm to the side and 110 mm above the base rotation center. The horizontal elbow link is 120 mm long. From the wrist bend pivot, the wrist rotation pivot is 50 mm forward and 30 mm down. The LED extends another 50 mm forward.

The model uses X for sideways, Y for up, and Z for forward. The measured home tip is `(-50, 80, 220)` mm. Forward kinematics calculates the tip position from the joint angles. IK accounts for wrist rotation, calculates the base angle, and uses the law of cosines to solve the two bend angles. It accepts only commands within the joint limits.

To measure or adjust the servo commands, close the webcam controller and Serial Monitor. Run the jogger with the board's port.

```sh
.venv/bin/python arm_serial.py --port YOUR_PORT
```

1. Support the arm and clear its travel. The first jog enables all four servos at their saved startup commands.
2. Select `1` for elbow, `2` for wrist bend, `3` for wrist rotation, or `4` for base. Enter `+` or `-` for a one-degree step, `+5` for five, or `1+5 2-3` to move two joints together. Enter `q` to quit or press **Ctrl+C** to stop a move.
3. Use `limits MIN MAX` to save the selected joint's range, or `limits MIN MAX HOME` to set its startup command too. The range must include home and the current command if the servos are enabled. The Uno saves these settings in EEPROM.
4. Measure the physical joint angle at two servo commands. Set `degrees_per_command` to the signed angle change divided by the command change. Positive bend raises the link, and positive rotation turns it toward +X from its forward position. For the base and bend joints, set `angle_at_90_deg` to the angle at command 90. For wrist rotation, set `reference_command` to the command that points the LED straight forward.

`hand_gain_mm` and `depth_gain_mm` set how far the tip moves per unit of hand motion. Older calibrations can still use `wrist_to_led_mm` with either `roll` or `fixed_roll_command`.

## Code and tests

| File | Role |
| --- | --- |
| [vision_controller.py](vision_controller.py) | Tracks the hand, maps gestures to commands, and draws the preview. |
| [spatial_ik.py](spatial_ik.py) | Calculates the LED position and solves IK. |
| [arm_serial.py](arm_serial.py) | Sends commands to the Uno and provides an interactive joint jogger. |
| [robot_arm.ino](robot_arm/robot_arm.ino) | Enforces joint limits, steps the servos toward their targets, and holds position if commands stop. |

Python sends `M <elbow> <wrist bend> <wrist rotation> <base yaw> <LED bit>`. The Arduino reports current commands and limits in the same joint order.

Run `python3 -m unittest` to check the kinematics without a camera or an Arduino.
