"""Move an Arduino servo arm with one hand in a webcam preview."""

import argparse
from contextlib import nullcontext, suppress
from dataclasses import dataclass, replace
from hashlib import sha256
import math
from pathlib import Path
import time
from urllib.request import urlopen

import cv2
import mediapipe as mp
import serial

from spatial_ik import Joint, PREVIEW_GEOMETRY, read_geometry

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
)
MODEL_SHA256 = "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1"
DEFAULT_MODEL = Path(__file__).with_name("hand_landmarker.task")
WINDOW = "Robot Arm Controller"
UPDATE_INTERVAL = 0.05  # Up to 20 commands/sec.

# Directions in serial order: elbow, wrist bend, wrist rotation, base rotation.
# Use -1 to reverse a joint's movement.
DIRECTION = (1, 1, 1, 1)
BASE_GAIN = 100.0  # Servo degrees per shorter image dimension.
PREVIEW_LIMITS = ((80, 100), (80, 100), (75, 105), (80, 100))
TRANSLATION_GAIN = 100.0  # Servo degrees per shorter image dimension.
ROTATION_GAIN = 0.6  # Servo degrees per degree of palm tilt.
TRANSLATION_DEAD_ZONE = 0.02
DEPTH_DEAD_ZONE = 0.04  # Ignore small apparent changes in palm size.
ROTATION_DEAD_ZONE = 4.0
PINCH_ON = 0.32
PINCH_OFF = 0.45


@dataclass(frozen=True)
class HandPose:
    x: float
    y: float
    tilt: float
    index_pinch: float
    middle_pinch: float
    palm_length: float


@dataclass(frozen=True)
class JointState:
    angle: int
    minimum: int
    maximum: int

    def limit(self, command):
        return max(self.minimum, min(self.maximum, command))


def tip_target(pose, neutral, origin, geometry):
    dx = dead_zone(pose.x - neutral.x, TRANSLATION_DEAD_ZONE)
    # Image Y grows downward while the arm's Y axis points up.
    dy = dead_zone(neutral.y - pose.y, TRANSLATION_DEAD_ZONE)
    # Use the change in apparent palm size as a depth proxy.
    size_change = math.log(pose.palm_length / neutral.palm_length)
    dz = dead_zone(size_change, DEPTH_DEAD_ZONE) * geometry.depth_gain_mm
    x, y, z = origin
    return x + geometry.hand_gain_mm * dx, y + geometry.hand_gain_mm * dy, z + dz


def load_model(custom_path):
    if custom_path is not None:
        if not custom_path.is_file():
            raise RuntimeError(f"Model file not found: {custom_path}")
        return custom_path
    if not DEFAULT_MODEL.is_file():
        print("Downloading Google's Hand Landmarker model (7.5 MB)...", flush=True)
        with urlopen(MODEL_URL, timeout=30) as response:
            data = response.read(10 * 1024 * 1024)
        if sha256(data).hexdigest() != MODEL_SHA256:
            raise RuntimeError("Model download failed its checksum. Try again.")
        DEFAULT_MODEL.write_bytes(data)
    return DEFAULT_MODEL


def hand_pose(landmarks, width, height):
    # MediaPipe landmark indices for the wrist, fingertips, and middle-finger knuckle.
    wrist, thumb, index, knuckle, middle = (landmarks[i] for i in (0, 4, 8, 9, 12))
    if not all(0.0 <= p.x <= 1.0 and 0.0 <= p.y <= 1.0
               for p in (wrist, thumb, index, knuckle, middle)):
        return None

    # Use equal units on both axes so the image aspect ratio cannot skew tilt.
    scale = min(width, height)
    dx = (knuckle.x - wrist.x) * width / scale
    dy = (knuckle.y - wrist.y) * height / scale
    palm_length = math.hypot(dx, dy)
    if palm_length < 0.065:
        return None

    # Express pinch distance in palm lengths so thresholds scale with hand size in the image.
    def pinch_ratio(fingertip):
        return math.hypot(
            (thumb.x - fingertip.x) * width / scale,
            (thumb.y - fingertip.y) * height / scale,
        ) / palm_length

    return HandPose(
        wrist.x * width / scale,
        wrist.y * height / scale,
        math.degrees(math.atan2(dx, -dy)),
        pinch_ratio(index),
        pinch_ratio(middle),
        palm_length,
    )


def dead_zone(offset, threshold):
    return math.copysign(max(0.0, abs(offset) - threshold), offset)


def smooth(old, new):
    return old + 0.35 * (new - old)


def roll_target(pose, neutral, joint):
    # Wrap tilt change to the shortest signed angle across the ±180° boundary.
    tilt = (pose.tilt - neutral.tilt + 180) % 360 - 180
    offset = dead_zone(tilt, ROTATION_DEAD_ZONE) * ROTATION_GAIN
    return joint.limit(joint.angle + DIRECTION[Joint.ROLL] * offset)


def joint_targets(pose, neutral, joints):
    elbow, wrist, roll, base = joints
    dy = dead_zone(neutral.y - pose.y, TRANSLATION_DEAD_ZONE) * TRANSLATION_GAIN
    dx = dead_zone(pose.x - neutral.x, TRANSLATION_DEAD_ZONE) * TRANSLATION_GAIN
    return [
        elbow.limit(elbow.angle + DIRECTION[Joint.ELBOW] * dy),
        wrist.limit(wrist.angle + DIRECTION[Joint.WRIST] * dx),
        roll_target(pose, neutral, roll),
        base.angle,
    ]


def board_reply(port):
    reply = port.read_until(b"\n", size=64)
    if not reply.endswith(b"\n"):
        raise RuntimeError("Arduino did not respond. Check the port and uploaded sketch.")
    return reply.split()


def arm_board(port, preview_angles):
    if port is None:
        # A legacy calibration can specify a fixed roll outside the stock preview travel.
        return [JointState(angle, min(angle, low), max(angle, high))
                for angle, (low, high) in zip(preview_angles, PREVIEW_LIMITS)]

    port.write(b"ARM\n")
    fields = board_reply(port)
    # The firmware reports its current command, minimum, and maximum for each joint.
    expected_fields = 1 + 3 * len(Joint)
    if len(fields) != expected_fields or fields[0] != b"ARMED":
        raise RuntimeError("Unexpected Arduino response. Upload the four-servo robot_arm.ino.")
    joints = [JointState(*map(int, fields[i:i + 3])) for i in range(1, expected_fields, 3)]
    if not all(0 <= j.minimum <= j.angle <= j.maximum <= 180 for j in joints):
        raise RuntimeError("Check the joint angles in the Arduino JOINTS table.")
    return joints


def move_board(port, angles, led):
    if port is None:
        return True
    commands = " ".join(map(str, angles))
    port.write(f"M {commands} {int(led)}\n".encode("ascii"))
    reply = board_reply(port)
    if reply == [b"PAUSED"]:
        return False
    if reply != [b"OK"]:
        raise RuntimeError("Unexpected Arduino response while moving.")
    return True


def stop_board(port):
    if port is not None:
        port.write(b"STOP\n")


def draw_preview(frame, landmarks, title, angles, led, geometry, turning_base, requested_tip=None):
    if geometry is not None:
        x, y, z = geometry.forward(angles)
        front_target = requested_tip[:2] if requested_tip is not None else None
        top_target = (requested_tip[0], requested_tip[2]) if requested_tip is not None else None
        reach = geometry.reach_bound_mm
        draw_projection(frame, (x, y), reach, front_target, "Front  X / Y", 1)
        draw_projection(frame, (x, z), reach, top_target, "Top  X / Z", 0)

    if landmarks:
        height, width = frame.shape[:2]
        points = [
            (round(landmarks[i].x * width), round(landmarks[i].y * height))
            for i in (0, 9, 4, 12 if turning_base else 8)
        ]
        cv2.line(frame, points[0], points[1], (80, 220, 255), 2, cv2.LINE_AA)
        cv2.line(frame, points[2], points[3], (80, 220, 255), 2, cv2.LINE_AA)
        for point in points:
            cv2.circle(frame, point, 5, (80, 220, 255), -1, cv2.LINE_AA)

    elbow, wrist, rotation, base = angles
    if geometry is None:
        gesture_hint = "Base  Pinch thumb + middle finger and move sideways"
    elif geometry.fixed_roll_command is not None:
        gesture_hint = "Depth  Change palm distance | Roll held by calibration"
    else:
        gesture_hint = "Depth  Change palm distance | Roll  Tilt palm"
    lines = [
        title,
        f"Target  Elbow {elbow}   Wrist {wrist}   Roll {rotation}   Base {base}   LED {'ON' if led else 'OFF'}",
        gesture_hint,
        "Space  Enable / pause     Q or Esc  Quit",
    ]
    if geometry is not None:
        lines.append(f"Model tip  X {x:.1f}   Y {y:.1f}   Z {z:.1f} mm")
    for index, line in enumerate(lines):
        y = 27 + index * 26
        cv2.putText(frame, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)


def draw_projection(frame, tip, reach, requested_tip, label, panel_index):
    height, width = frame.shape[:2]
    size = min(174, height // 2, (width - 30) // 2)
    left = width - (panel_index + 1) * (size + 10)
    top = height - size - 10
    panel = frame[top:top + size, left:left + size]
    panel[:] = (32, 27, 21)
    origin = size // 2
    scale = (origin - 10) / reach

    def pixel(point):
        return round(origin + point[0] * scale), round(origin - point[1] * scale)

    cv2.line(panel, (origin, 6), (origin, size - 6), (90, 80, 65), 1, cv2.LINE_AA)
    cv2.line(panel, (6, origin), (size - 6, origin), (90, 80, 65), 1, cv2.LINE_AA)
    cv2.circle(panel, pixel(tip), 5, (133, 235, 95), -1, cv2.LINE_AA)
    if requested_tip is not None:
        x, y = pixel(requested_tip)
        # Pin off-panel requests to the edge so their direction remains visible.
        marker = (max(6, min(size - 7, x)), max(6, min(size - 7, y)))
        cv2.drawMarker(panel, marker, (65, 190, 255), cv2.MARKER_CROSS, 11, 2, cv2.LINE_AA)
    cv2.putText(panel, label, (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (255, 255, 255), 1, cv2.LINE_AA)


def run_camera(camera, model, port, geometry):
    vision = mp.tasks.vision
    options = vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(model)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.6,
        min_tracking_confidence=0.6,
    )
    with vision.HandLandmarker.create_from_options(options) as tracker:
        capture = cv2.VideoCapture(camera)
        try:
            if not capture.isOpened():
                raise RuntimeError(f"Cannot open camera {camera}. Check camera permissions or --camera.")
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
            control_loop(capture, tracker, port, geometry)
        finally:
            capture.release()
            cv2.destroyAllWindows()


def control_loop(capture, tracker, port, geometry=None):
    # A captured neutral pose marks enabled control and anchors hand movement.
    neutral = None
    angles = [90] * len(Joint)
    base_anchor = None
    fixed_roll = geometry.fixed_roll_command if geometry is not None else None
    if port is None and fixed_roll is not None:
        angles[Joint.ROLL] = fixed_roll
    led = False
    last_update = 0.0
    last_timestamp = -1
    start_ns = time.monotonic_ns()
    mode = "Preview" if port is None else "Arduino"
    mode += " 3D IK" if geometry is not None else " Direct"

    while True:
        ok, frame = capture.read()
        if not ok:
            raise RuntimeError("Camera stopped sending frames.")

        frame = cv2.flip(frame, 1)
        # MediaPipe video timestamps must increase even for frames captured in the same millisecond.
        timestamp = max(last_timestamp + 1, (time.monotonic_ns() - start_ns) // 1_000_000)
        last_timestamp = timestamp
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        hands = tracker.detect_for_video(image, timestamp).hand_landmarks
        # Require exactly one hand so control never switches between detections.
        landmarks = hands[0] if len(hands) == 1 else []
        pose = hand_pose(landmarks, frame.shape[1], frame.shape[0]) if landmarks else None
        now = time.monotonic()

        if pose is None and neutral is not None:
            stop_board(port)
            neutral = None
            led = False
        elif neutral is not None and now - last_update >= UPDATE_INTERVAL:
            if geometry is not None:
                requested_tip = tip_target(pose, neutral, origin_tip, geometry)
                # Smooth from the last reachable tip so a failed solve leaves the arm at that pose.
                candidate = tuple(smooth(old, new) for old, new in zip(accepted_tip, requested_tip))
                roll = fixed_roll
                if roll is None:
                    target = roll_target(pose, neutral, joints[Joint.ROLL])
                    roll = smooth(filtered[Joint.ROLL], target)
                solution = geometry.solve(candidate, joints, filtered, branch, roll)
                limited = solution is None
                if solution is not None:
                    filtered = solution
                    accepted_tip = candidate
            else:
                if base_anchor is not None and pose.middle_pinch >= PINCH_OFF:
                    base_anchor = None
                    # Resume arm control from the held commands and the hand's new location.
                    neutral = pose
                    joints = [replace(joint, angle=angle) for joint, angle in zip(joints, angles)]
                    filtered = list(angles)
                elif (base_anchor is None and pose.middle_pinch < PINCH_ON
                      and pose.index_pinch >= PINCH_OFF):
                    # Record the hand position and base command when the turn gesture begins.
                    base_anchor = (pose.x, filtered[Joint.BASE])

                if base_anchor is not None:
                    start_x, start_angle = base_anchor
                    offset = dead_zone(pose.x - start_x, TRANSLATION_DEAD_ZONE) * BASE_GAIN
                    target = joints[Joint.BASE].limit(start_angle + DIRECTION[Joint.BASE] * offset)
                    filtered[Joint.BASE] = smooth(filtered[Joint.BASE], target)
                else:
                    targets = joint_targets(pose, neutral, joints)
                    filtered = [smooth(old, new) for old, new in zip(filtered, targets)]
            angles = [round(angle) for angle in filtered]
            # Separate engagement and release thresholds prevent LED flicker near the pinch point.
            led = base_anchor is None and pose.index_pinch < (PINCH_OFF if led else PINCH_ON)
            if not move_board(port, angles, led):
                neutral = None
                led = False
            last_update = now

        turning_base = neutral is not None and base_anchor is not None
        if turning_base:
            status = "Turning base. Release pinch to resume arm control."
        elif neutral is not None:
            status = "At reach limit. Move hand back." if limited else "Enabled"
        elif pose is None:
            status = "Paused. Show one hand, fingers up."
        else:
            status = "Paused. Press Space to set neutral."
        request = requested_tip if neutral is not None else None
        draw_preview(frame, landmarks, f"{mode}  |  {status}", angles, led, geometry, turning_base, request)
        cv2.imshow(WINDOW, frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q"), ord("Q")):
            return
        try:
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return
        except cv2.error:  # Some OpenCV backends throw when the window has closed.
            return

        if key == ord(" "):
            if neutral is not None:
                stop_board(port)
                neutral = None
                led = False
            elif pose is not None:
                # Re-anchor to the board's held commands and the hand's current pose on enable.
                joints = arm_board(port, angles)
                angles = [joint.angle for joint in joints]
                requested_tip = None
                limited = False
                if geometry is not None:
                    if fixed_roll is not None and angles[Joint.ROLL] != fixed_roll:
                        stop_board(port)
                        raise RuntimeError(
                            f"Wrist roll is at {angles[Joint.ROLL]}. This calibration requires "
                            f"roll command {fixed_roll}. Set the roll home in the sketch and reset the Uno."
                        )
                    requested_tip = origin_tip = accepted_tip = geometry.forward(angles)
                    branch = geometry.branch(joints[Joint.WRIST], angles[Joint.ROLL])
                filtered = list(angles)
                base_anchor = None
                neutral = pose
                last_update = 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    connection = parser.add_mutually_exclusive_group(required=True)
    connection.add_argument("--port", help="Arduino USB serial port, e.g. /dev/cu.usbmodem1101 or COM4")
    connection.add_argument("--preview", action="store_true", help="Show gestures without connecting")
    parser.add_argument("--camera", type=int, default=0, help="OpenCV camera index (default 0)")
    parser.add_argument("--model", type=Path, help="Path to an existing Hand Landmarker .task file")
    parser.add_argument("--ik-3d", action="store_true", help="Position the tip with coordinated 3D IK")
    parser.add_argument("--calibration", type=Path, help="Arm geometry JSON file for --ik-3d")
    args = parser.parse_args()
    if args.calibration is not None and not args.ik_3d:
        parser.error("--calibration requires --ik-3d")
    if args.ik_3d and args.port and args.calibration is None:
        parser.error("live 3D IK requires --calibration arm_calibration.json with your measurements")

    try:
        geometry = None
        if args.ik_3d:
            geometry = read_geometry(args.calibration) if args.calibration else PREVIEW_GEOMETRY
        model = load_model(args.model)
        serial_port = (serial.Serial(args.port, 115200, timeout=0.25, write_timeout=0.25)
                       if args.port else nullcontext())
        with serial_port as port:
            if port is not None:
                time.sleep(2)  # Opening the port can reset an Uno.
            try:
                run_camera(args.camera, model, port, geometry)
            finally:
                with suppress(serial.SerialException):
                    stop_board(port)
    except KeyboardInterrupt:
        return
    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
