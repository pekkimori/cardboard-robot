"""Jog one or more Arduino arm joints without a camera."""

import argparse
from contextlib import suppress
from dataclasses import dataclass
from enum import IntEnum
import re
import time


class Joint(IntEnum):
    # Order shared by the model, controller, and Arduino serial protocol.
    ELBOW = 0
    WRIST = 1
    ROLL = 2
    BASE = 3


JOINT_NAMES = ("Elbow bend", "Wrist bend", "Wrist rotation", "Base yaw")
JOINT_CHOICES = {str(joint + 1): joint for joint in Joint}
SIGNED_ZERO_COMMAND = 90
STEP_INTERVAL = 0.025  # Firmware advances all moving joints once per interval.
KEEPALIVE_INTERVAL = 0.15  # Firmware pauses after 0.5 s without a move.


@dataclass(frozen=True)
class JointState:
    angle: int
    minimum: int
    maximum: int

    def limit(self, command):
        return max(self.minimum, min(self.maximum, command))


def board_reply(port):
    reply = port.read_until(b"\n", size=64)
    if not reply.endswith(b"\n"):
        raise RuntimeError("Arduino did not respond. Check the port and uploaded sketch.")
    return reply.split()


def arm_board(port):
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


def parse_jog(action, selected):
    offsets = {}
    targets = {}
    for token in action.split():
        match = re.fullmatch(r"([1-4])?(?:=([+-]?[0-9]{1,3})|([+-])([0-9]{1,3})?)", token)
        if match is None:
            raise ValueError("Enter a move like -5, =-5, or 1+5 2=-3.")
        number, absolute, direction, degrees = match.groups()
        joint = JOINT_CHOICES.get(number, selected)
        if joint in offsets or joint in targets:
            raise ValueError("Use each joint once per move.")
        if absolute is not None:
            command = SIGNED_ZERO_COMMAND + int(absolute)
            if not 0 <= command <= 180:
                raise ValueError("Enter an absolute angle from -90 to 90.")
            targets[joint] = command
            continue
        amount = int(degrees or 1)
        if not 1 <= amount <= 180:
            raise ValueError("Enter a step from 1 to 180.")
        offsets[joint] = amount if direction == "+" else -amount
    return offsets, targets


def jog_position(joint):
    return f"{joint.angle - SIGNED_ZERO_COMMAND:+d}° (command {joint.angle})"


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

    joints = arm_board(port)
    stop_board(port)
    actual = [joint.angle for joint in joints]
    if actual != angles:
        raise RuntimeError(f"Arduino reported {actual} after jogging toward {angles}.")
    return joints


def jog_joints(port):
    selected = Joint.ELBOW
    joints = arm_board(port)
    stop_board(port)
    print("1 Elbow bend  |  2 Wrist bend  |  3 Wrist rotation  |  4 Base yaw")
    print("Enter + or - for one degree, +5 for five, or 1+5 2-3 to move two joints together.")
    print("Enter =-5 to set an absolute signed angle. Servo command 90 is zero.")
    print("Enter q to quit or press Ctrl+C to stop a move.")
    while True:
        joint = joints[selected]
        action = input(f"{JOINT_NAMES[selected]} at {jog_position(joint)} [{joint.minimum}–{joint.maximum}] > ")
        action = action.strip().lower()
        if action == "q":
            return
        if action in JOINT_CHOICES:
            selected = JOINT_CHOICES[action]
            continue
        if not action:
            continue
        try:
            offsets, targets = parse_jog(action, selected)
        except ValueError as error:
            print(error)
            continue

        joints = arm_board(port)
        requested = [targets.get(key, joint.angle + offsets.get(key, 0)) for key, joint in zip(Joint, joints)]
        angles = [joint.limit(angle) for joint, angle in zip(joints, requested)]
        limited = [name for name, target, request in zip(JOINT_NAMES, angles, requested) if target != request]
        if limited:
            print(f"Firmware limit on {', '.join(limited)}.")
        step_count = max(abs(target - joint.angle) for target, joint in zip(angles, joints))
        if step_count:
            joints = jog_to(port, angles, step_count)
        else:
            stop_board(port)
        print("  |  ".join(f"{name} {jog_position(joint)}" for name, joint in zip(JOINT_NAMES, joints)))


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
