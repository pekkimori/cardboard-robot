"""Communicate with the Arduino and jog its joints from a terminal.

Python sends one ASCII command per line. The Arduino applies the joint
limits and steps toward each target. Its angle reports give the last servo
commands sent by the firmware. The arm has no joint angle feedback.
"""

import argparse
from contextlib import contextmanager, suppress
from dataclasses import dataclass
from enum import IntEnum
import re
import time
from typing import Optional


class Joint(IntEnum):
    # Order shared by the model, controller, and Arduino serial protocol.
    ELBOW = 0
    WRIST = 1
    ROLL = 2
    BASE = 3


JOINT_NAMES = ("Elbow bend", "Wrist bend", "Wrist rotation", "Base yaw")
JOINT_CHOICES = {str(joint + 1): joint for joint in Joint}
STEP_INTERVAL = 0.025  # Firmware advances all moving joints once per interval.
KEEPALIVE_INTERVAL = 0.15  # Firmware pauses after 0.5 s without a move.


@dataclass(frozen=True)
class JointState:
    """One joint's last servo command, allowed range, and optional startup command."""

    angle: int
    minimum: int
    maximum: int
    home: Optional[int] = None

    def limit(self, command):
        """Clamp a command to the joint's calibrated range."""
        return max(self.minimum, min(self.maximum, command))


def ask_board(port, command):
    port.write(f"{command}\n".encode("ascii"))
    reply = port.read_until(b"\n", size=80)
    if not reply.endswith(b"\n"):
        raise RuntimeError("Arduino did not respond. Check the port and upload the current robot_arm.ino.")
    return reply.split()


def joint_reply(fields, label, width):
    # ARM replies list angle, minimum, and maximum per joint. STATUS also
    # includes home. Each group follows the shared joint order.
    expected_fields = 1 + width * len(Joint)
    if len(fields) != expected_fields or fields[0] != label:
        raise RuntimeError("Unexpected Arduino response. Upload the current robot_arm.ino.")
    joints = []
    for start in range(1, expected_fields, width):
        joints.append(JointState(*map(int, fields[start:start + width])))

    for joint in joints:
        angle_in_range = 0 <= joint.minimum <= joint.angle <= joint.maximum <= 180
        home_in_range = joint.home is None or joint.minimum <= joint.home <= joint.maximum
        if not angle_in_range or not home_in_range:
            raise RuntimeError("The Arduino reported joint commands outside their limits.")
    return joints


def arm_board(port):
    return joint_reply(ask_board(port, "ARM"), b"ARMED", 3)


def board_status(port):
    return joint_reply(ask_board(port, "STATUS"), b"STATUS", 4)


@contextmanager
def open_arm(port_name):
    try:
        import serial
    except ModuleNotFoundError as error:
        raise RuntimeError("Install pyserial with python -m pip install pyserial.") from error

    with serial.Serial(port_name, 115200, timeout=0.25, write_timeout=0.25) as port:
        try:
            time.sleep(2)  # Opening the port can reset an Uno.
            yield port
        finally:
            # Cancel motion on exit, including after Ctrl+C or a camera error.
            with suppress(serial.SerialException):
                stop_board(port)


def set_limits(port, selected, joint, arguments):
    if len(arguments) not in (2, 3) or not all(re.fullmatch(r"[0-9]{1,3}", arg) for arg in arguments):
        raise ValueError("Enter limits MIN MAX or limits MIN MAX HOME.")
    minimum, maximum = map(int, arguments[:2])
    home = int(arguments[2]) if len(arguments) == 3 else joint.home
    if not 0 <= minimum <= home <= maximum <= 180:
        raise ValueError("Use 0 <= minimum <= home <= maximum <= 180.")

    # The prompt takes MIN MAX HOME. The firmware expects MIN HOME MAX.
    # Limits can be saved only while the Arduino is paused.
    stop_board(port)
    fields = ask_board(port, f"LIMITS {selected + 1} {minimum} {home} {maximum}")
    if fields[:1] == [b"ERR"]:
        raise ValueError(b" ".join(fields[1:]).decode("ascii"))
    joints = joint_reply(fields, b"STATUS", 4)
    saved = joints[selected]
    if (saved.minimum, saved.maximum, saved.home) != (minimum, maximum, home):
        raise RuntimeError("The Arduino reported different limits after saving.")
    return joints


def move_board(port, angles, led):
    """Send a target. The board acknowledges receipt before arriving there."""
    if port is None:
        return True
    commands = " ".join(map(str, angles))
    reply = ask_board(port, f"M {commands} {int(led)}")
    if reply == [b"PAUSED"]:
        return False
    if reply != [b"OK"]:
        raise RuntimeError("Unexpected Arduino response while moving.")
    return True


def stop_board(port):
    if port is not None:
        port.write(b"STOP\n")


def jog_offsets(action, selected):
    offsets = {}
    for token in action.split():
        # Each move has an optional joint number, a sign, and optional degrees.
        # For example, 2-3 means subtract three command degrees from joint 2.
        match = re.fullmatch(r"([1-4])?([+-])([0-9]{1,3})?", token)
        if match is None:
            raise ValueError("Enter a move like +, -5, or 1+5 2-3.")
        number, direction, degrees = match.groups()
        joint = JOINT_CHOICES.get(number, selected)
        amount = int(degrees or 1)
        if joint in offsets or not 1 <= amount <= 180:
            raise ValueError("Use each joint once per move and enter a step from 1 to 180.")
        offsets[joint] = amount if direction == "+" else -amount
    return offsets


def jog_to(port, angles, step_count):
    if not move_board(port, angles, False):
        raise RuntimeError("Arduino paused before the jog.")
    # Joints step in parallel, so the largest change determines the wait.
    # Allow two extra ticks and refresh the target before the watchdog expires.
    deadline = time.monotonic() + (step_count + 2) * STEP_INTERVAL
    remaining = deadline - time.monotonic()
    while remaining > KEEPALIVE_INTERVAL:
        time.sleep(KEEPALIVE_INTERVAL)
        if not move_board(port, angles, False):
            raise RuntimeError("Arduino paused during the jog.")
        remaining = deadline - time.monotonic()
    time.sleep(max(0, remaining))

    stop_board(port)
    joints = board_status(port)
    reported = [joint.angle for joint in joints]
    if reported != angles:
        raise RuntimeError(f"Arduino reported {reported} after jogging toward {angles}.")
    return joints


def jog_joints(port):
    selected = Joint.ELBOW
    stop_board(port)
    joints = board_status(port)
    print("  |  ".join(f"{number} {JOINT_NAMES[joint]}" for number, joint in JOINT_CHOICES.items()))
    print("Enter + or - for one degree, +5 for five, or 1+5 2-3 to move two joints together.")
    print("Enter limits MIN MAX to save new limits. Add HOME after MAX to set the startup command.")
    print("Enter q to quit or press Ctrl+C to stop a move.")
    while True:
        joint = joints[selected]
        prompt = (
            f"{JOINT_NAMES[selected]} at {joint.angle} [{joint.minimum}–{joint.maximum}], "
            f"home {joint.home} > "
        )
        action = input(prompt)
        action = action.strip().lower()
        if action == "q":
            return
        if action in JOINT_CHOICES:
            selected = JOINT_CHOICES[action]
            continue
        if not action:
            continue
        command, *arguments = action.split()
        if command == "limits":
            try:
                joints = set_limits(port, selected, joint, arguments)
            except ValueError as error:
                print(error)
            else:
                print(f"Saved {JOINT_NAMES[selected].lower()} limits on the Uno.")
            continue
        try:
            offsets = jog_offsets(action, selected)
        except ValueError as error:
            print(error)
            continue

        # Apply each offset to the board's latest command. An unselected joint
        # receives its current command so it stays in place.
        joints = board_status(port)
        angles = []
        limited = []
        for key, joint in zip(Joint, joints):
            requested = joint.angle + offsets.get(key, 0)
            target = joint.limit(requested)
            angles.append(target)
            if target != requested:
                limited.append(JOINT_NAMES[key])
        if limited:
            print(f"Firmware limit on {', '.join(limited)}.")
        step_count = max(abs(target - joint.angle) for target, joint in zip(angles, joints))
        if step_count == 0:
            continue

        arm_board(port)
        joints = jog_to(port, angles, step_count)
        print("  |  ".join(f"{name} {joint.angle}" for name, joint in zip(JOINT_NAMES, joints)))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", required=True, help="Arduino serial port, e.g. /dev/cu.usbmodem1101 or COM4")
    args = parser.parse_args()

    try:
        print("Support the arm and clear the joints. The Uno will command their home positions on first enable.",
              flush=True)
        with open_arm(args.port) as port:
            jog_joints(port)
    except EOFError:
        parser.exit(1, "Input closed. Run this command inside PowerShell or another interactive terminal.\n")
    except KeyboardInterrupt:
        return
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
