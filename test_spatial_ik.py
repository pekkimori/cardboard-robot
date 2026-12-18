import itertools
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

from spatial_ik import read_geometry


class CardboardArmKinematicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.geometry = read_geometry(Path(__file__).with_name("arm_calibration.json"))

    def assertTip(self, commands, expected):
        self.assertLess(math.dist(self.geometry.forward(commands), expected), 1e-7)

    def test_reference_pose(self):
        self.assertTip((90, 90, 90, 90), (-50, 80, 220))

    def test_rotation_axes(self):
        # Quarter turns make the geometry easy to check independently of the travel limits.
        cases = (
            ((90, 90, 90, 180), (220, 80, 50)),  # Base yaw carries the sideways offset.
            ((180, 90, 90, 90), (-50, 330, 30)),  # Elbow bend carries the entire wrist.
            ((90, 90, 180, 90), (0, 80, 170)),  # Level wrist swivels the LED sideways.
            ((90, 180, 180, 90), (0, 160, 150)),  # Wrist bend carries the swivel axis.
            ((90, 180, 90, 90), (-50, 210, 150)),  # A raised wrist swivels in a vertical plane.
        )
        for commands, expected in cases:
            with self.subTest(commands=commands):
                self.assertTip(commands, expected)

    def test_inverse_at_and_inside_joint_limits(self):
        bounds = [SimpleNamespace(angle=90, minimum=low, maximum=high)
                  for low, high in ((80, 100), (80, 100), (75, 105), (80, 100))]
        home = (90, 90, 90, 90)
        branch = self.geometry.branch(bounds[1], home[2])
        # Try every combination of minimum, home, and maximum commands.
        command_values = [(joint.minimum, joint.angle, joint.maximum) for joint in bounds]
        for commands in itertools.product(*command_values):
            with self.subTest(commands=commands):
                target = self.geometry.forward(commands)
                solution = self.geometry.solve(target, bounds, home, branch, commands[2])
                self.assertIsNotNone(solution)
                # Multiple command sets can reach the same tip, so compare positions.
                self.assertTip(solution, target)


if __name__ == "__main__":
    unittest.main()
