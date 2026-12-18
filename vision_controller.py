"""Move an Arduino servo arm with one hand in a webcam preview."""

import argparse
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from hashlib import sha256
import math
from pathlib import Path
import time
from urllib.request import urlopen

import cv2
import mediapipe as mp
import serial

from planar_ik import PREVIEW_GEOMETRY, read_geometry

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
)
MODEL_SHA256 = "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1"
DEFAULT_MODEL = Path(__file__).with_name("hand_landmarker.task")
WINDOW = "Robot Arm Controller"
UPDATE_INTERVAL = 0.05  # Up to 20 commands/sec.

# Joint order: elbow, wrist bend, wrist rotation. Use -1 to reverse a joint.
DIRECTION = (1, 1, 1)
TRANSLATION_GAIN = 100.0  # Servo degrees per shorter image dimension.
ROTATION_GAIN = 0.6  # Servo degrees per degree of palm tilt.
TRANSLATION_DEAD_ZONE = 0.02
ROTATION_DEAD_ZONE = 4.0
PINCH_ON = 0.32
PINCH_OFF = 0.45


@dataclass(frozen=True)
class HandPose:
    x: float
    y: float
    tilt: float
    pinch: float


@dataclass(frozen=True)
class JointState:
    angle: int
    minimum: int
    maximum: int


class CartesianControl:
    def __init__(self, geometry, joints):
        self.geometry = geometry
        self.joints = joints[:2]
        self.commands = tuple(joint.angle for joint in self.joints)
        _, self.origin = geometry.forward(self.commands)
        self.accepted_tip = self.origin
        self.requested_tip = self.origin
        self.branch = geometry.branch(joints[1])
        self.limited = False

    def update(self, pose, neutral):
        dx = dead_zone(pose.x - neutral.x, TRANSLATION_DEAD_ZONE)
        dy = dead_zone(neutral.y - pose.y, TRANSLATION_DEAD_ZONE)
        gain = self.geometry.hand_gain_mm
        self.requested_tip = (self.origin[0] + gain * dx, self.origin[1] + gain * dy)
        candidate = tuple(smooth(a, b) for a, b in zip(self.accepted_tip, self.requested_tip))
        solution = self.geometry.solve(candidate, self.joints, self.commands, self.branch)
        self.limited = solution is None
        if solution is not None:
            self.commands = solution
            self.accepted_tip = candidate
        return self.commands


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
    wrist, thumb, index, knuckle = (landmarks[i] for i in (0, 4, 8, 9))
    if not all(0.0 <= p.x <= 1.0 and 0.0 <= p.y <= 1.0
               for p in (wrist, thumb, index, knuckle)):
        return None

    # Use equal units on both axes so the image aspect ratio cannot skew tilt.
    scale = min(width, height)
    dx = (knuckle.x - wrist.x) * width / scale
    dy = (knuckle.y - wrist.y) * height / scale
    palm_length = math.hypot(dx, dy)
    if palm_length < 0.065:
        return None

    pinch_distance = math.hypot(
        (thumb.x - index.x) * width / scale,
        (thumb.y - index.y) * height / scale,
    )
    return HandPose(
        wrist.x * width / scale,
        wrist.y * height / scale,
        math.degrees(math.atan2(dx, -dy)),
        pinch_distance / palm_length,
    )


def dead_zone(offset, threshold):
    return math.copysign(max(0.0, abs(offset) - threshold), offset)


def smooth(old, new):
    return old + 0.35 * (new - old)


def roll_target(pose, neutral, joint):
    tilt = (pose.tilt - neutral.tilt + 180) % 360 - 180
    offset = dead_zone(tilt, ROTATION_DEAD_ZONE) * ROTATION_GAIN
    target = joint.angle + DIRECTION[2] * offset
    return max(joint.minimum, min(joint.maximum, target))


def joint_targets(pose, neutral, joints):
    offsets = (
        dead_zone(neutral.y - pose.y, TRANSLATION_DEAD_ZONE) * TRANSLATION_GAIN,
        dead_zone(pose.x - neutral.x, TRANSLATION_DEAD_ZONE) * TRANSLATION_GAIN,
    )
    targets = []
    for joint, offset, direction in zip(joints, offsets, DIRECTION):
        target = joint.angle + direction * offset
        targets.append(max(joint.minimum, min(joint.maximum, target)))
    targets.append(roll_target(pose, neutral, joints[2]))
    return targets


def board_reply(port):
    reply = port.read_until(b"\n", size=64)
    if not reply.endswith(b"\n"):
        raise RuntimeError("Arduino did not respond. Check the port and uploaded sketch.")
    return reply.split()


def arm_board(port, preview_angles):
    if port is None:
        limits = ((80, 100), (80, 100), (75, 105))
        return [JointState(angle, *bounds) for angle, bounds in zip(preview_angles, limits)]

    port.write(b"ARM\n")
    fields = board_reply(port)
    if len(fields) != 10 or fields[0] != b"ARMED":
        raise RuntimeError("Unexpected Arduino response. Upload robot_arm.ino.")
    joints = [JointState(*map(int, fields[i:i + 3])) for i in (1, 4, 7)]
    if not all(0 <= j.minimum <= j.angle <= j.maximum <= 180 for j in joints):
        raise RuntimeError("Check the joint angles in the Arduino JOINTS table.")
    return joints


def move_board(port, angles, led):
    if port is None:
        return True
    elbow, wrist, rotation = angles
    port.write(f"M {elbow} {wrist} {rotation} {int(led)}\n".encode("ascii"))
    reply = board_reply(port)
    if reply == [b"PAUSED"]:
        return False
    if reply != [b"OK"]:
        raise RuntimeError("Unexpected Arduino response while moving.")
    return True


def stop_board(port):
    if port is not None:
        port.write(b"STOP\n")


def draw_preview(frame, landmarks, title, angles, led, geometry):
    if landmarks:
        height, width = frame.shape[:2]
        points = [
            (round(landmarks[i].x * width), round(landmarks[i].y * height))
            for i in (0, 9, 4, 8)
        ]
        cv2.line(frame, points[0], points[1], (80, 220, 255), 2, cv2.LINE_AA)
        cv2.line(frame, points[2], points[3], (80, 220, 255), 2, cv2.LINE_AA)
        for point in points:
            cv2.circle(frame, point, 5, (80, 220, 255), -1, cv2.LINE_AA)

    elbow, wrist, rotation = angles
    lines = [
        title,
        f"Target  Elbow {elbow}   Wrist {wrist}   Rotation {rotation}   LED {'ON' if led else 'OFF'}",
        "Space  Enable / pause      Q or Esc  Quit",
    ]
    if geometry is not None:
        _, (x, y) = geometry.forward(angles)
        roll = "Z fixed" if geometry.fixed_roll_command is not None else "Z on palm tilt"
        lines.append(f"Model tip  X {x:.1f}   Y {y:.1f} mm   |   {roll}")
    for index, line in enumerate(lines):
        y = 27 + index * 26
        cv2.putText(frame, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)


def draw_arm(frame, geometry, angles, requested_tip):
    height, width = frame.shape[:2]
    size = min(174, height // 2, width // 2)
    left, top = width - size - 10, height - size - 10
    panel = frame[top:top + size, left:left + size]
    panel[:] = (32, 27, 21)
    origin = size // 2
    reach = geometry.elbow_to_wrist_mm + geometry.wrist_to_led_mm
    scale = (origin - 10) / reach

    def pixel(point):
        return round(origin + point[0] * scale), round(origin - point[1] * scale)

    cv2.line(panel, (origin, 6), (origin, size - 6), (90, 80, 65), 1, cv2.LINE_AA)
    cv2.line(panel, (6, origin), (size - 6, origin), (90, 80, 65), 1, cv2.LINE_AA)
    wrist, tip = geometry.forward(angles)
    points = ((origin, origin), pixel(wrist), pixel(tip))
    for start, end in zip(points, points[1:]):
        cv2.line(panel, start, end, (234, 228, 208), 3, cv2.LINE_AA)
    for point in points[:2]:
        cv2.circle(panel, point, 4, (234, 228, 208), -1, cv2.LINE_AA)
    cv2.circle(panel, points[-1], 5, (133, 235, 95), -1, cv2.LINE_AA)
    if requested_tip is not None:
        x, y = pixel(requested_tip)
        marker = (max(6, min(size - 7, x)), max(6, min(size - 7, y)))
        cv2.drawMarker(panel, marker, (65, 190, 255), cv2.MARKER_CROSS, 11, 2, cv2.LINE_AA)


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
    neutral = None
    joints = []
    filtered = [90.0, 90.0, 90.0]
    angles = [90, 90, 90]
    if port is None and geometry is not None and geometry.fixed_roll_command is not None:
        angles[2] = geometry.fixed_roll_command
    cartesian = None
    led = False
    last_update = 0.0
    last_timestamp = -1
    start_ns = time.monotonic_ns()
    mode = "Preview" if port is None else "Arduino"
    if geometry is not None:
        mode += " IK"

    while True:
        ok, frame = capture.read()
        if not ok:
            raise RuntimeError("Camera stopped sending frames.")

        frame = cv2.flip(frame, 1)
        timestamp = max(last_timestamp + 1, (time.monotonic_ns() - start_ns) // 1_000_000)
        last_timestamp = timestamp
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        hands = tracker.detect_for_video(image, timestamp).hand_landmarks
        landmarks = hands[0] if len(hands) == 1 else []
        pose = hand_pose(landmarks, frame.shape[1], frame.shape[0]) if landmarks else None
        now = time.monotonic()

        if pose is None and neutral is not None:
            stop_board(port)
            neutral = None
            led = False
        elif neutral is not None and now - last_update >= UPDATE_INTERVAL:
            if cartesian is None:
                targets = joint_targets(pose, neutral, joints)
                filtered = [smooth(old, new) for old, new in zip(filtered, targets)]
            else:
                elbow, wrist = cartesian.update(pose, neutral)
                fixed_roll = geometry.fixed_roll_command
                roll = (fixed_roll if fixed_roll is not None
                        else smooth(filtered[2], roll_target(pose, neutral, joints[2])))
                filtered = [elbow, wrist, roll]
            angles = [round(angle) for angle in filtered]
            led = pose.pinch < (PINCH_OFF if led else PINCH_ON)
            if not move_board(port, angles, led):
                neutral = None
                led = False
            last_update = now

        if neutral is not None:
            status = ("At reach limit. Move hand back."
                      if cartesian is not None and cartesian.limited else "Enabled")
        elif pose is None:
            status = "Paused. Show one hand, fingers up."
        else:
            status = "Paused. Press Space to set neutral."
        if geometry is not None:
            request = cartesian.requested_tip if neutral is not None and cartesian else None
            draw_arm(frame, geometry, angles, request)
        draw_preview(frame, landmarks, f"{mode}  |  {status}", angles, led, geometry)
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
                joints = arm_board(port, angles)
                angles = [joint.angle for joint in joints]
                if geometry is not None:
                    fixed_roll = geometry.fixed_roll_command
                    if fixed_roll is not None and joints[2].angle != fixed_roll:
                        stop_board(port)
                        raise RuntimeError(
                            f"Arduino reports Z={joints[2].angle}, but calibration expects {fixed_roll}. "
                            "Reset the Uno to the calibrated roll home or correct the calibration."
                        )
                    cartesian = CartesianControl(geometry, joints)
                filtered = [float(angle) for angle in angles]
                neutral = pose
                last_update = 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    connection = parser.add_mutually_exclusive_group(required=True)
    connection.add_argument("--port", help="Arduino USB serial port, e.g. /dev/cu.usbmodem1101 or COM4")
    connection.add_argument("--preview", action="store_true", help="Show gestures without connecting")
    parser.add_argument("--camera", type=int, default=0, help="OpenCV camera index (default 0)")
    parser.add_argument("--model", type=Path, help="Path to an existing Hand Landmarker .task file")
    parser.add_argument("--ik", action="store_true", help="Position the tip with planar inverse kinematics")
    parser.add_argument("--calibration", type=Path, help="Arm geometry JSON file for --ik")
    args = parser.parse_args()
    if args.calibration is not None and not args.ik:
        parser.error("--calibration requires --ik")
    if args.ik and args.port and args.calibration is None:
        parser.error("live IK requires --calibration arm_calibration.json with your measurements")

    try:
        geometry = None
        if args.ik:
            geometry = read_geometry(args.calibration) if args.calibration else PREVIEW_GEOMETRY
        model = load_model(args.model)
        with ExitStack() as stack:
            port = None
            if args.port:
                port = stack.enter_context(serial.Serial(
                    args.port, 115200, timeout=0.25, write_timeout=0.25,
                ))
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
