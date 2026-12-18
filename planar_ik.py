"""Planar inverse kinematics for the elbow and wrist bend."""

from dataclasses import dataclass
import json
import math


@dataclass(frozen=True)
class AxisCalibration:
    angle_at_90_deg: float
    degrees_per_command: float

    def angle(self, command):
        return self.angle_at_90_deg + (command - 90) * self.degrees_per_command

    def command(self, angle_deg, reference):
        turns = round((self.angle(reference) - angle_deg) / 360)
        return 90 + (angle_deg + 360 * turns - self.angle_at_90_deg) / self.degrees_per_command


@dataclass(frozen=True)
class ArmGeometry:
    elbow_to_wrist_mm: float
    wrist_to_led_mm: float
    elbow: AxisCalibration
    wrist: AxisCalibration
    hand_gain_mm: float
    fixed_roll_command: int | None

    def forward(self, angles):
        elbow = math.radians(self.elbow.angle(angles[0]))
        wrist = elbow + math.radians(self.wrist.angle(angles[1]))
        wx = self.elbow_to_wrist_mm * math.cos(elbow)
        wy = self.elbow_to_wrist_mm * math.sin(elbow)
        return (wx, wy), (
            wx + self.wrist_to_led_mm * math.cos(wrist),
            wy + self.wrist_to_led_mm * math.sin(wrist),
        )

    def branch(self, wrist_joint):
        bend = math.sin(math.radians(self.wrist.angle(wrist_joint.angle)))
        if abs(bend) < 1e-8:
            # At straight or folded, prefer the side with more permitted travel.
            edge_bends = [
                math.sin(math.radians(self.wrist.angle(command)))
                for command in (wrist_joint.minimum, wrist_joint.maximum)
            ]
            bend = max(edge_bends, key=abs)
        return -1 if bend < 0 else 1

    def solve(self, target, bounds, reference, branch):
        x, y = target
        first, second = self.elbow_to_wrist_mm, self.wrist_to_led_mm
        radius = math.hypot(x, y)
        cosine = (radius ** 2 - first ** 2 - second ** 2) / (2 * first * second)
        if not -1 - 1e-9 <= cosine <= 1 + 1e-9:
            return None
        wrist_angle = branch * math.acos(max(-1, min(1, cosine)))
        if radius <= 1e-9 * max(first, second):
            # Equal-length links can fold tip-to-base at any elbow angle.
            elbow_angle = math.radians(self.elbow.angle(reference[0]))
        else:
            elbow_angle = math.atan2(y, x) - math.atan2(
                second * math.sin(wrist_angle), first + second * math.cos(wrist_angle)
            )
        commands = tuple(
            calibration.command(math.degrees(angle), previous)
            for calibration, angle, previous in zip(
                (self.elbow, self.wrist), (elbow_angle, wrist_angle), reference,
            )
        )
        if any(not joint.minimum - 1e-6 <= angle <= joint.maximum + 1e-6
               for angle, joint in zip(commands, bounds)):
            return None
        return tuple(max(joint.minimum, min(joint.maximum, angle))
                     for angle, joint in zip(commands, bounds))


PREVIEW_GEOMETRY = ArmGeometry(
    elbow_to_wrist_mm=100,
    wrist_to_led_mm=70,
    elbow=AxisCalibration(25, 1),
    wrist=AxisCalibration(-55, 1),
    hand_gain_mm=85,
    fixed_roll_command=90,
)


def read_geometry(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as error:
        raise ValueError(f"{path}: invalid JSON on line {error.lineno}") from error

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
    if "fixed_roll_command" not in data:
        raise ValueError(f"{path}: include fixed_roll_command (use 90 to hold the stock home)")
    roll = data["fixed_roll_command"]
    if roll is not None and (type(roll) is not int or not 0 <= roll <= 180):
        raise ValueError(f"{path}: fixed_roll_command must be an integer from 0 to 180 or null")
    return ArmGeometry(first, second, axis("elbow"), axis("wrist"), gain, roll)
