"""Jog one or more Arduino arm joints without a camera."""

import argparse
from contextlib import suppress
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
    angle: int
    minimum: int
    maximum: int
    home: Optional[int] = None

    def limit(self, command):
        return max(self.minimum, min(self.maximum, command))


def board_reply(port):
    reply = port.read_until(b"\n", size=80)
    if not reply.endswith(b"\n"):
        raise RuntimeError("Arduino did not respond. Check the port and upload the current robot_arm.ino.")
    return reply.split()


def joint_reply(fields, label, width):
    expected_fields = 1 + width * len(Joint)
    if len(fields) != expected_fields or fields[0] != label:
        raise RuntimeError("Unexpected Arduino response. Upload the current robot_arm.ino.")
    joints = [JointState(*map(int, fields[i:i + width])) for i in range(1, expected_fields, width)]
    if not all(0 <= j.minimum <= j.angle <= j.maximum <= 180
               and (j.home is None or j.minimum <= j.home <= j.maximum) for j in joints):
        raise RuntimeError("The Arduino reported joint commands outside their limits.")
    return joints


def arm_board(port):
    port.write(b"ARM\n")
    return joint_reply(board_reply(port), b"ARMED", 3)


def board_status(port):
    port.write(b"STATUS\n")
    return joint_reply(board_reply(port), b"STATUS", 4)


def set_limits(port, selected, joint, arguments):
    if len(arguments) not in (2, 3) or not all(re.fullmatch(r"[0-9]{1,3}", arg) for arg in arguments):
        raise ValueError("Enter limits MIN MAX or limits MIN MAX HOME.")
    minimum, maximum = map(int, arguments[:2])
    home = int(arguments[2]) if len(arguments) == 3 else joint.home
    if not 0 <= minimum <= home <= maximum <= 180:
        raise ValueError("Use 0 <= minimum <= home <= maximum <= 180.")

    stop_board(port)
    port.write(f"LIMITS {selected + 1} {minimum} {home} {maximum}\n".encode("ascii"))
    fields = board_reply(port)
    if fields[:1] == [b"ERR"]:
        raise ValueError(b" ".join(fields[1:]).decode("ascii"))
    joints = joint_reply(fields, b"STATUS", 4)
    saved = joints[selected]
    if (saved.minimum, saved.maximum, saved.home) != (minimum, maximum, home):
        raise RuntimeError("The Arduino reported different limits after saving.")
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


def jog_offsets(action, selected):
    offsets = {}
    for token in action.split():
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
    # Allow an extra two ticks for the initial step and the final readback.
    deadline = time.monotonic() + (step_count + 2) * STEP_INTERVAL
    while (remaining := deadline - time.monotonic()) > KEEPALIVE_INTERVAL:
        time.sleep(KEEPALIVE_INTERVAL)
        if not move_board(port, angles, False):
            raise RuntimeError("Arduino paused during the jog.")
    time.sleep(max(0, remaining))

    stop_board(port)
    joints = board_status(port)
    actual = [joint.angle for joint in joints]
    if actual != angles:
        raise RuntimeError(f"Arduino reported {actual} after jogging toward {angles}.")
    return joints


def pulse_test(port, selected):
    stop_board(port)
    port.write(f"PULSE {selected + 1}\n".encode("ascii"))
    fields = board_reply(port)
    if fields[:1] == [b"ERR"]:
        print(b" ".join(fields[1:]).decode("ascii"))
        return True
    print("Enter + or - to test a 10 µs step, back to restore the starting pulse, or q to quit.")
    print("The board also restores the starting pulse after 10 seconds without a step.")
    while fields != [b"PULSE", b"OFF"]:
        if len(fields) != 4 or fields[0] != b"PULSE":
            raise RuntimeError("Unexpected pulse-test response. Upload the current robot_arm.ino.")
        pulse, minimum, maximum = map(int, fields[1:])
        action = input(f"{JOINT_NAMES[selected]} pulse {pulse} µs [{minimum}–{maximum}] > ").strip().lower()
        if action == "q":
            return False
        if action == "back":
            port.write(b"PEND\n")
        elif action in ("+", "-"):
            port.write(f"P{action}\n".encode("ascii"))
        else:
            continue
        fields = board_reply(port)
    print("Restored the starting pulse.")
    return True


def jog_joints(port):
    selected = Joint.ELBOW
    stop_board(port)
    joints = board_status(port)
    print("1 Elbow bend  |  2 Wrist bend  |  3 Wrist rotation  |  4 Base yaw")
    print("Enter + or - for one degree, +5 for five, or 1+5 2-3 to move two joints together.")
    print("Enter limits MIN MAX to save new limits. Add HOME after MAX to set the startup command.")
    print("Enter pulse to test the selected joint in microseconds.")
    print("Enter q to quit or press Ctrl+C to stop a move.")
    while True:
        joint = joints[selected]
        action = input(f"{JOINT_NAMES[selected]} at {joint.angle} [{joint.minimum}–{joint.maximum}], home {joint.home} > ")
        action = action.strip().lower()
        if action == "q":
            return
        if action in JOINT_CHOICES:
            selected = JOINT_CHOICES[action]
            continue
        if not action:
            continue
        if action == "pulse":
            if not pulse_test(port, selected):
                return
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

        joints = board_status(port)
        requested = [joint.angle + offsets.get(key, 0) for key, joint in zip(Joint, joints)]
        angles = [joint.limit(angle) for joint, angle in zip(joints, requested)]
        limited = [name for name, target, request in zip(JOINT_NAMES, angles, requested) if target != request]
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
        import serial
    except ModuleNotFoundError:
        parser.exit(1, "Install pyserial in this Python environment with python -m pip install pyserial.\n")

    try:
        print("Support the arm and clear the joints. The Uno will command their home positions on first enable.",
              flush=True)
        with serial.Serial(args.port, 115200, timeout=0.25, write_timeout=0.25) as port:
            try:
                time.sleep(2)  # Opening the port can reset an Uno.
                jog_joints(port)
            finally:
                with suppress(serial.SerialException):
                    stop_board(port)
    except EOFError:
        parser.exit(1, "Input closed. Run this command inside PowerShell or another interactive terminal.\n")
    except KeyboardInterrupt:
        return
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
