"""Tip position and wrist rotation for a four-servo arm."""

from dataclasses import dataclass
import json
import math

from arm_serial import Joint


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
class WristSwivelCalibration:
    reference_command: int
    degrees_per_command: float
    wrist_to_swivel_forward_mm: float
    wrist_to_swivel_up_mm: float
    swivel_to_led_mm: float


@dataclass(frozen=True)
class ArmGeometry:
    elbow_to_wrist_mm: float
    wrist_to_led_mm: float | None
    elbow: AxisCalibration
    wrist: AxisCalibration
    hand_gain_mm: float
    base: AxisCalibration
    base_to_elbow_forward_mm: float
    led_side_offset_mm: float
    depth_gain_mm: float
    roll: RollCalibration | None = None
    fixed_roll_command: int | None = None
    base_to_elbow_up_mm: float = 0.0
    wrist_swivel: WristSwivelCalibration | None = None

    @property
    def reach_bound_mm(self):
        if self.wrist_swivel is not None:
            swivel = self.wrist_swivel
            tip_length = math.hypot(abs(swivel.wrist_to_swivel_forward_mm) + swivel.swivel_to_led_mm,
                                    swivel.wrist_to_swivel_up_mm)
        else:
            tip_length = self.wrist_to_led_mm
        if self.roll is not None:
            tip_length = math.hypot(tip_length, self.roll.led_up_mm, self.roll.led_side_mm)
        return (math.hypot(self.base_to_elbow_forward_mm, self.led_side_offset_mm,
                           self.base_to_elbow_up_mm)
                + self.elbow_to_wrist_mm + tip_length)

    def _tip_link(self, roll_command):
        rotation = self.wrist_swivel or self.roll
        if rotation is None:
            return self.wrist_to_led_mm, 0.0, self.led_side_offset_mm
        angle = math.radians((roll_command - rotation.reference_command) * rotation.degrees_per_command)
        sine, cosine = math.sin(angle), math.cos(angle)
        if isinstance(rotation, WristSwivelCalibration):
            # The swivel is about the wrist's local up axis. Bend rotates this frame afterward.
            forward = rotation.wrist_to_swivel_forward_mm + rotation.swivel_to_led_mm * cosine
            up = rotation.wrist_to_swivel_up_mm
            side = rotation.swivel_to_led_mm * sine
        else:
            forward = self.wrist_to_led_mm
            up = rotation.led_up_mm * cosine - rotation.led_side_mm * sine
            side = rotation.led_up_mm * sine + rotation.led_side_mm * cosine
        # Express the LED as a link in the bend plane plus a sideways offset.
        return math.hypot(forward, up), math.atan2(up, forward), self.led_side_offset_mm + side

    def forward(self, commands):
        length, bias, side = self._tip_link(commands[Joint.ROLL])
        elbow = math.radians(self.elbow.angle(commands[Joint.ELBOW]))
        wrist = elbow + math.radians(self.wrist.angle(commands[Joint.WRIST])) + bias
        yaw = math.radians(self.base.angle(commands[Joint.BASE]))
        sine, cosine = math.sin(yaw), math.cos(yaw)
        radial = (self.base_to_elbow_forward_mm
                  + self.elbow_to_wrist_mm * math.cos(elbow)
                  + length * math.cos(wrist))
        y = (self.base_to_elbow_up_mm
             + self.elbow_to_wrist_mm * math.sin(elbow) + length * math.sin(wrist))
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
        if second <= 1e-9:
            # The LED projects onto the wrist pivot, so wrist bend cannot move it.
            if not math.isclose(radius, first, rel_tol=0, abs_tol=1e-9):
                return None
            elbow = self.elbow.command(math.degrees(math.atan2(y, reach)), reference[Joint.ELBOW])
            return elbow, reference[Joint.WRIST]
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
            # Measure reach and height from the elbow pivot for the two-link solve.
            bend = self._solve_bend(
                reach - self.base_to_elbow_forward_mm, y - self.base_to_elbow_up_mm,
                reference, branch, length, bias,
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

    def rotation_reference(fields, name):
        command = number(fields, "reference_command", f"{name}.")
        if type(command) is not int or not 0 <= command <= 180:
            raise ValueError(f"{path}: {name}.reference_command must be an integer from 0 to 180")
        scale = number(fields, "degrees_per_command", f"{name}.")
        if scale == 0:
            raise ValueError(f"{path}: {name}.degrees_per_command must be nonzero")
        return command, scale

    first = number(data, "elbow_to_wrist_mm")
    gain = number(data, "hand_gain_mm")
    if min(first, gain) <= 0:
        raise ValueError(f"{path}: elbow_to_wrist_mm and hand_gain_mm must be positive")
    second = roll = fixed_roll = swivel = None
    if "wrist_swivel" in data:
        if "roll" in data or "fixed_roll_command" in data:
            raise ValueError(f"{path}: wrist_swivel, roll and fixed_roll_command are alternative calibrations")
        fields = data["wrist_swivel"]
        command, scale = rotation_reference(fields, "wrist_swivel")
        swivel_to_led = number(fields, "swivel_to_led_mm", "wrist_swivel.")
        if swivel_to_led <= 0:
            raise ValueError(f"{path}: wrist_swivel.swivel_to_led_mm must be positive")
        swivel = WristSwivelCalibration(
            command, scale,
            number(fields, "wrist_to_swivel_forward_mm", "wrist_swivel."),
            number(fields, "wrist_to_swivel_up_mm", "wrist_swivel."),
            swivel_to_led,
        )
    else:
        second = number(data, "wrist_to_led_mm")
        if second <= 0:
            raise ValueError(f"{path}: wrist_to_led_mm must be positive")
        if "roll" in data:
            fields = data["roll"]
            command, scale = rotation_reference(fields, "roll")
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
    up = number(data, "base_to_elbow_up_mm") if "base_to_elbow_up_mm" in data else 0.0
    side = number(data, "led_side_offset_mm")
    depth = number(data, "depth_gain_mm")
    if depth == 0:
        raise ValueError(f"{path}: depth_gain_mm must be nonzero")
    return ArmGeometry(first, second, elbow, wrist, gain, base, forward, side, depth,
                       roll=roll, fixed_roll_command=fixed_roll, base_to_elbow_up_mm=up,
                       wrist_swivel=swivel)
