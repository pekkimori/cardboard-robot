"""Jog one joint at a time on the Arduino arm, without a camera."""

import argparse
from contextlib import suppress
from dataclasses import dataclass
from enum import IntEnum
import time


class Joint(IntEnum):
    # Order shared by the model, controller, and Arduino serial protocol.
    ELBOW = 0
    WRIST = 1
    ROLL = 2
    BASE = 3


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


def jog_joints(port):
    names = ("Elbow bend", "Wrist bend", "Wrist rotation", "Base yaw")
    choices = {str(joint + 1): joint for joint in Joint}
    selected = Joint.ELBOW
    joints = arm_board(port)
    stop_board(port)
    print("1 Elbow bend  |  2 Wrist bend  |  3 Wrist rotation  |  4 Base yaw")
    print("Enter + or - to jog one command degree, or q to quit.")
    while True:
        joint = joints[selected]
        action = input(f"{names[selected]} at {joint.angle} [{joint.minimum}–{joint.maximum}] > ").strip().lower()
        if action == "q":
            return
        if action in choices:
            selected = choices[action]
            continue
        if action not in ("+", "-"):
            continue

        joints = arm_board(port)
        joint = joints[selected]
        target = joint.limit(joint.angle + (1 if action == "+" else -1))
        if target == joint.angle:
            stop_board(port)
            print("At the firmware limit for this joint.")
            continue

        angles = [joint.angle for joint in joints]
        angles[selected] = target
        if not move_board(port, angles, False):
            raise RuntimeError("Arduino paused before the jog.")
        # The sketch steps every 25 ms. Read back its command after the step.
        time.sleep(0.075)
        joints = arm_board(port)
        stop_board(port)
        if joints[selected].angle != target:
            raise RuntimeError(f"Arduino reported {joints[selected].angle} after jogging to {target}.")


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
