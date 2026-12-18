"""Tip position and wrist roll for a four-servo arm."""

from dataclasses import dataclass
from enum import IntEnum
import json
import math


class Joint(IntEnum):
    # Order shared by the model, controller, and Arduino serial protocol.
    ELBOW = 0
    WRIST = 1
    ROLL = 2
    BASE = 3


@dataclass(frozen=True)
class AxisCalibration:
    # The signed scale accounts for servo orientation and measured travel.
    angle_at_90_deg: float
    degrees_per_command: float

    def angle(self, command):
        return self.angle_at_90_deg + (command - 90) * self.degrees_per_command

    def command(self, angle_deg, reference):
        # Choose the equivalent angle closest to the previous servo command.
        turns = round((self.angle(reference) - angle_deg) / 360)
        return 90 + (angle_deg + 360 * turns - self.angle_at_90_deg) / self.degrees_per_command


@dataclass(frozen=True)
class RollCalibration:
    reference_command: int
    degrees_per_command: float
    led_up_mm: float
    led_side_mm: float


@dataclass(frozen=True)
class ArmGeometry:
    elbow_to_wrist_mm: float
    wrist_to_led_mm: float
    elbow: AxisCalibration
    wrist: AxisCalibration
    hand_gain_mm: float
    base: AxisCalibration
    base_to_elbow_forward_mm: float
    led_side_offset_mm: float
    depth_gain_mm: float
    roll: RollCalibration | None = None
    fixed_roll_command: int | None = None

    @property
    def reach_bound_mm(self):
        tip_length = self.wrist_to_led_mm
        if self.roll is not None:
            tip_length = math.hypot(tip_length, self.roll.led_up_mm, self.roll.led_side_mm)
        return (math.hypot(self.base_to_elbow_forward_mm, self.led_side_offset_mm)
                + self.elbow_to_wrist_mm + tip_length)

    def _tip_link(self, roll_command):
        # Rotate the LED offset around the wrist shaft, then express the tip as an
        # effective link in the bend plane plus a sideways offset from the base.
        if self.roll is None:
            return self.wrist_to_led_mm, 0.0, self.led_side_offset_mm
        roll = self.roll
        angle = math.radians((roll_command - roll.reference_command) * roll.degrees_per_command)
        sine, cosine = math.sin(angle), math.cos(angle)
        up = roll.led_up_mm * cosine - roll.led_side_mm * sine
        side = roll.led_up_mm * sine + roll.led_side_mm * cosine
        length = math.hypot(self.wrist_to_led_mm, up)
        bias = math.atan2(up, self.wrist_to_led_mm)
        return length, bias, self.led_side_offset_mm + side

    def forward(self, commands):
        length, bias, side = self._tip_link(commands[Joint.ROLL])
        elbow = math.radians(self.elbow.angle(commands[Joint.ELBOW]))
        wrist = elbow + math.radians(self.wrist.angle(commands[Joint.WRIST])) + bias
        yaw = math.radians(self.base.angle(commands[Joint.BASE]))
        sine, cosine = math.sin(yaw), math.cos(yaw)
        radial = (self.base_to_elbow_forward_mm
                  + self.elbow_to_wrist_mm * math.cos(elbow)
                  + length * math.cos(wrist))
        y = self.elbow_to_wrist_mm * math.sin(elbow) + length * math.sin(wrist)
        # At zero yaw, forward is +Z and the sideways LED offset is along +X. +Y points up.
        return radial * sine + side * cosine, y, radial * cosine - side * sine

    def branch(self, wrist_joint, roll_command):
        # Preserve the starting wrist bend direction throughout the control session.
        _, bias, _ = self._tip_link(roll_command)
        bend = math.sin(math.radians(self.wrist.angle(wrist_joint.angle)) + bias)
        if abs(bend) < 1e-8:
            # At straight or folded, prefer the side with more permitted travel.
            edge_bends = [
                math.sin(math.radians(self.wrist.angle(command)) + bias)
                for command in (wrist_joint.minimum, wrist_joint.maximum)
            ]
            bend = max(edge_bends, key=abs)
        return -1 if bend < 0 else 1

    def _solve_bend(self, reach, y, reference, branch, second, bias):
        first = self.elbow_to_wrist_mm
        radius = math.hypot(reach, y)
        # The law of cosines yields two wrist bends. Allow roundoff at the reach boundary.
        cosine = (radius ** 2 - first ** 2 - second ** 2) / (2 * first * second)
        if not -1 - 1e-9 <= cosine <= 1 + 1e-9:
            return None
        wrist_angle = branch * math.acos(max(-1, min(1, cosine)))
        if radius <= 1e-9 * max(first, second):
            # Equal-length links can fold tip-to-base at any elbow angle.
            elbow_angle = math.radians(self.elbow.angle(reference[Joint.ELBOW]))
        else:
            elbow_angle = math.atan2(y, reach) - math.atan2(
                second * math.sin(wrist_angle), first + second * math.cos(wrist_angle)
            )
        return (
            self.elbow.command(math.degrees(elbow_angle), reference[Joint.ELBOW]),
            self.wrist.command(math.degrees(wrist_angle - bias), reference[Joint.WRIST]),
        )

    def solve(self, target, bounds, reference, branch, roll_command):
        roll = bounds[Joint.ROLL]
        if not roll.minimum <= roll_command <= roll.maximum:
            return None
        x, y, z = target
        length, bias, side = self._tip_link(roll_command)
        horizontal = math.hypot(x, z)
        if horizontal < abs(side) - 1e-9:
            return None

        # Horizontal distance combines sideways offset and signed forward reach at right angles.
        # Try both signs because either can point at the target with a suitable base yaw.
        radial = math.sqrt(max(0.0, (horizontal - abs(side)) * (horizontal + abs(side))))
        candidates = []
        for reach in (radial, -radial) if radial else (radial,):
            if horizontal <= 1e-9 and side == 0:
                # At the base axis, any yaw gives the same tip position.
                base_command = reference[Joint.BASE]
            else:
                yaw = math.atan2(x, z) - math.atan2(side, reach)
                base_command = self.base.command(math.degrees(yaw), reference[Joint.BASE])
            # Measure forward reach from the elbow pivot for the two-link solve.
            bend = self._solve_bend(
                reach - self.base_to_elbow_forward_mm, y, reference, branch, length, bias,
            )
            if bend is None:
                continue
            commands = (*bend, roll_command, base_command)
            # Allow roundoff at the command limits, then clamp back into range.
            if all(joint.minimum - 1e-6 <= angle <= joint.maximum + 1e-6
                   for angle, joint in zip(commands, bounds)):
                candidates.append(tuple(max(joint.minimum, min(joint.maximum, angle))
                                        for angle, joint in zip(commands, bounds)))
        # Prefer the valid pose with the smallest squared change in servo commands.
        return min(
            candidates,
            key=lambda commands: sum((command - previous) ** 2
                                     for command, previous in zip(commands, reference)),
            default=None,
        )


# Example dimensions for running the webcam preview without a measured arm.
PREVIEW_GEOMETRY = ArmGeometry(
    elbow_to_wrist_mm=100,
    wrist_to_led_mm=70,
    elbow=AxisCalibration(25, 1),
    wrist=AxisCalibration(-55, 1),
    hand_gain_mm=85,
    base=AxisCalibration(0, 1),
    base_to_elbow_forward_mm=12,
    led_side_offset_mm=8,
    depth_gain_mm=60,
    roll=RollCalibration(reference_command=90, degrees_per_command=1, led_up_mm=3, led_side_mm=8),
)


def read_geometry(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as error:
        raise ValueError(f"{path}: invalid JSON on line {error.lineno}") from error
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON object")

    def number(fields, name, group=""):
        value = fields.get(name) if isinstance(fields, dict) else None
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{path}: enter a number for {group}{name}")
        return value

    def axis(name):
        fields = data.get(name)
        reference = number(fields, "angle_at_90_deg", f"{name}.")
        scale = number(fields, "degrees_per_command", f"{name}.")
        if scale == 0:
            raise ValueError(f"{path}: {name}.degrees_per_command must be nonzero")
        return AxisCalibration(reference, scale)

    first = number(data, "elbow_to_wrist_mm")
    second = number(data, "wrist_to_led_mm")
    gain = number(data, "hand_gain_mm")
    if min(first, second, gain) <= 0:
        raise ValueError(f"{path}: both lengths and hand_gain_mm must be positive")
    roll = fixed_roll = None
    if "roll" in data:
        fields = data["roll"]
        command = number(fields, "reference_command", "roll.")
        if type(command) is not int or not 0 <= command <= 180:
            raise ValueError(f"{path}: roll.reference_command must be an integer from 0 to 180")
        scale = number(fields, "degrees_per_command", "roll.")
        if scale == 0:
            raise ValueError(f"{path}: roll.degrees_per_command must be nonzero")
        roll = RollCalibration(
            command, scale, number(fields, "led_up_mm", "roll."), number(fields, "led_side_mm", "roll."),
        )
    else:
        fixed_roll = data.get("fixed_roll_command")
        if type(fixed_roll) is not int or not 0 <= fixed_roll <= 180:
            raise ValueError(f"{path}: include a roll calibration or an integer fixed_roll_command from 0 to 180")
    elbow, wrist = axis("elbow"), axis("wrist")
    base = axis("base")
    forward = number(data, "base_to_elbow_forward_mm")
    side = number(data, "led_side_offset_mm")
    depth = number(data, "depth_gain_mm")
    if depth == 0:
        raise ValueError(f"{path}: depth_gain_mm must be nonzero")
    return ArmGeometry(first, second, elbow, wrist, gain, base, forward, side, depth, roll, fixed_roll)
