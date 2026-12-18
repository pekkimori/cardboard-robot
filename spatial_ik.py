"""Forward and inverse kinematics for the LED at the end of the arm.

Use the center of base rotation as the origin. X points sideways, Y points
up, and Z points forward at zero base yaw. Distances are in millimeters.
Calibration converts servo commands to physical angles in degrees. Convert
those angles to radians before using Python's trigonometry functions.
"""

from dataclasses import dataclass
import json
import math

from arm_serial import Joint


@dataclass(frozen=True)
class AxisCalibration:
    """Convert between a servo command and a measured joint angle."""

    angle_at_90_deg: float
    # A negative scale means increasing the command decreases the joint angle.
    degrees_per_command: float

    def angle(self, command):
        return self.angle_at_90_deg + (command - 90) * self.degrees_per_command

    def command(self, angle_deg, reference):
        # Angles one full turn apart represent the same orientation. Use the
        # equivalent angle nearest the physical angle of the previous command.
        turns = round((self.angle(reference) - angle_deg) / 360)
        nearest_angle = angle_deg + 360 * turns
        return 90 + (nearest_angle - self.angle_at_90_deg) / self.degrees_per_command


@dataclass(frozen=True)
class RollCalibration:
    """Wrist rotation about the local forward axis (an older arm layout)."""

    reference_command: int
    degrees_per_command: float
    led_up_mm: float
    led_side_mm: float


@dataclass(frozen=True)
class WristSwivelCalibration:
    """Wrist rotation about the local up axis, which moves with wrist bend."""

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
        """Upper bound on tip distance from the base, for scaling the preview."""
        if self.wrist_swivel is not None:
            swivel = self.wrist_swivel
            tip_length = math.hypot(abs(swivel.wrist_to_swivel_forward_mm) + swivel.swivel_to_led_mm,
                                    swivel.wrist_to_swivel_up_mm)
        else:
            tip_length = self.wrist_to_led_mm
        if self.roll is not None:
            tip_length = math.hypot(tip_length, self.roll.led_up_mm, self.roll.led_side_mm)
        pivot_offset = math.hypot(
            self.base_to_elbow_forward_mm, self.led_side_offset_mm, self.base_to_elbow_up_mm
        )
        return pivot_offset + self.elbow_to_wrist_mm + tip_length

    def _tip_link(self, roll_command):
        """Return the in-plane length (mm), bend offset (rad), and sideways offset (mm)."""
        rotation = self.wrist_swivel or self.roll
        if rotation is None:
            return self.wrist_to_led_mm, 0.0, self.led_side_offset_mm
        command_change = roll_command - rotation.reference_command
        angle = math.radians(command_change * rotation.degrees_per_command)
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
        # Bend rotates the forward/up components together. The sideways
        # component lies along the bend axis and stays the same during bend.
        return math.hypot(forward, up), math.atan2(up, forward), self.led_side_offset_mm + side

    def forward(self, commands):
        """Calculate the LED's (X, Y, Z) position from the four servo commands."""
        tip_length, tip_angle_offset, side = self._tip_link(commands[Joint.ROLL])
        elbow = math.radians(self.elbow.angle(commands[Joint.ELBOW]))
        wrist_bend = math.radians(self.wrist.angle(commands[Joint.WRIST]))
        tip_angle = elbow + wrist_bend + tip_angle_offset

        # Add the elbow pivot offset and both links in the vertical bend plane.
        forward = (
            self.base_to_elbow_forward_mm
            + self.elbow_to_wrist_mm * math.cos(elbow)
            + tip_length * math.cos(tip_angle)
        )
        height = (
            self.base_to_elbow_up_mm
            + self.elbow_to_wrist_mm * math.sin(elbow)
            + tip_length * math.sin(tip_angle)
        )

        # Base yaw turns forward (+Z) toward sideways (+X) and leaves height fixed.
        yaw = math.radians(self.base.angle(commands[Joint.BASE]))
        sine, cosine = math.sin(yaw), math.cos(yaw)
        x = forward * sine + side * cosine
        z = forward * cosine - side * sine
        return x, height, z

    def branch(self, wrist_joint, roll_command):
        """Pick the bend direction to keep for the control session."""
        # Two bends can reach the same tip position. Start on the current side
        # so the arm stays on that side as the target moves.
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

    def _solve_bend(self, forward, height, reference, branch, wrist_link, tip_angle_offset):
        # The triangle joins the elbow pivot, wrist pivot, and projected tip.
        elbow_link = self.elbow_to_wrist_mm
        tip_distance = math.hypot(forward, height)
        if wrist_link <= 1e-9:
            # The LED projects onto the wrist pivot, so wrist bend cannot move it.
            if not math.isclose(tip_distance, elbow_link, rel_tol=0, abs_tol=1e-9):
                return None
            elbow = self.elbow.command(math.degrees(math.atan2(height, forward)), reference[Joint.ELBOW])
            return elbow, reference[Joint.WRIST]
        # The law of cosines gives d² = L₁² + L₂² + 2 L₁ L₂ cos(bend), where
        # d is the tip distance and bend is measured from the straight pose.
        cosine = (
            (tip_distance ** 2 - elbow_link ** 2 - wrist_link ** 2) / (2 * elbow_link * wrist_link)
        )
        # Allow rounding error at full extension or when the links fold back.
        if not -1 - 1e-9 <= cosine <= 1 + 1e-9:
            return None
        wrist_angle = branch * math.acos(max(-1, min(1, cosine)))
        if tip_distance <= 1e-9 * max(elbow_link, wrist_link):
            # Equal-length links can fold tip-to-base at any elbow angle.
            elbow_angle = math.radians(self.elbow.angle(reference[Joint.ELBOW]))
        else:
            # With the elbow level, bending the wrist already points the tip
            # at an angle. Subtract that angle from the target direction.
            tip_direction = math.atan2(height, forward)
            direction_at_zero_elbow = math.atan2(
                wrist_link * math.sin(wrist_angle), elbow_link + wrist_link * math.cos(wrist_angle)
            )
            elbow_angle = tip_direction - direction_at_zero_elbow
        return (
            self.elbow.command(math.degrees(elbow_angle), reference[Joint.ELBOW]),
            self.wrist.command(math.degrees(wrist_angle - tip_angle_offset), reference[Joint.WRIST]),
        )

    def solve(self, target, bounds, reference, branch, roll_command):
        """Find a pose for the target at the given roll, or return None."""
        roll = bounds[Joint.ROLL]
        if not roll.minimum <= roll_command <= roll.maximum:
            return None
        x, y, z = target
        tip_length, tip_angle_offset, side = self._tip_link(roll_command)
        horizontal = math.hypot(x, z)
        if horizontal < abs(side) - 1e-9:
            return None

        # Horizontal distance combines sideways offset and signed forward reach at right angles.
        # Try both signs because either can point at the target with a suitable base yaw.
        forward = math.sqrt(max(0.0, (horizontal - abs(side)) * (horizontal + abs(side))))
        forward_options = (forward, -forward) if forward else (forward,)
        candidates = []
        for reach in forward_options:
            if horizontal <= 1e-9 and side == 0:
                # At the base axis, any yaw gives the same tip position.
                base_command = reference[Joint.BASE]
            else:
                # Subtract the tip's sideways bearing at zero yaw from the
                # target bearing to find how far the base needs to turn.
                yaw = math.atan2(x, z) - math.atan2(side, reach)
                base_command = self.base.command(math.degrees(yaw), reference[Joint.BASE])
            # Measure reach and height from the elbow pivot for the two-link solve.
            bend = self._solve_bend(
                reach - self.base_to_elbow_forward_mm,
                y - self.base_to_elbow_up_mm,
                reference, branch, tip_length, tip_angle_offset,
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

    def number(name, group=None):
        fields = data if group is None else data.get(group)
        value = fields.get(name) if isinstance(fields, dict) else None
        if type(value) not in (int, float) or not math.isfinite(value):
            field = f"{group}.{name}" if group else name
            raise ValueError(f"{path}: enter a number for {field}")
        return value

    def angle_scale(group):
        scale = number("degrees_per_command", group)
        if scale == 0:
            raise ValueError(f"{path}: {group}.degrees_per_command must be nonzero")
        return scale

    def axis(group):
        return AxisCalibration(number("angle_at_90_deg", group), angle_scale(group))

    def rotation_reference(group):
        command = number("reference_command", group)
        if type(command) is not int or not 0 <= command <= 180:
            raise ValueError(f"{path}: {group}.reference_command must be an integer from 0 to 180")
        return command, angle_scale(group)

    elbow_length = number("elbow_to_wrist_mm")
    hand_gain = number("hand_gain_mm")
    if min(elbow_length, hand_gain) <= 0:
        raise ValueError(f"{path}: elbow_to_wrist_mm and hand_gain_mm must be positive")
    # The measured arm uses a swivel.
    wrist_length = None
    roll = None
    fixed_roll = None
    swivel = None
    if "wrist_swivel" in data:
        if "roll" in data or "fixed_roll_command" in data:
            raise ValueError(f"{path}: wrist_swivel, roll and fixed_roll_command are alternative calibrations")
        command, scale = rotation_reference("wrist_swivel")
        swivel_to_led = number("swivel_to_led_mm", "wrist_swivel")
        if swivel_to_led <= 0:
            raise ValueError(f"{path}: wrist_swivel.swivel_to_led_mm must be positive")
        swivel = WristSwivelCalibration(
            command, scale,
            number("wrist_to_swivel_forward_mm", "wrist_swivel"),
            number("wrist_to_swivel_up_mm", "wrist_swivel"),
            swivel_to_led,
        )
    else:
        wrist_length = number("wrist_to_led_mm")
        if wrist_length <= 0:
            raise ValueError(f"{path}: wrist_to_led_mm must be positive")
        if "roll" in data:
            command, scale = rotation_reference("roll")
            roll = RollCalibration(
                command, scale, number("led_up_mm", "roll"), number("led_side_mm", "roll"),
            )
        else:
            fixed_roll = data.get("fixed_roll_command")
            if type(fixed_roll) is not int or not 0 <= fixed_roll <= 180:
                raise ValueError(f"{path}: include a roll calibration or an integer fixed_roll_command from 0 to 180")
    elbow, wrist = axis("elbow"), axis("wrist")
    base = axis("base")
    forward = number("base_to_elbow_forward_mm")
    up = number("base_to_elbow_up_mm") if "base_to_elbow_up_mm" in data else 0.0
    side = number("led_side_offset_mm")
    depth = number("depth_gain_mm")
    if depth == 0:
        raise ValueError(f"{path}: depth_gain_mm must be nonzero")
    return ArmGeometry(
        elbow_to_wrist_mm=elbow_length,
        wrist_to_led_mm=wrist_length,
        elbow=elbow,
        wrist=wrist,
        hand_gain_mm=hand_gain,
        base=base,
        base_to_elbow_forward_mm=forward,
        led_side_offset_mm=side,
        depth_gain_mm=depth,
        roll=roll,
        fixed_roll_command=fixed_roll,
        base_to_elbow_up_mm=up,
        wrist_swivel=swivel,
    )
