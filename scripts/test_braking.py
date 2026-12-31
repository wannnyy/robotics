"""Session 03 exercise 5. Run beside velocity_guidance.py with Python 3.11+."""

import math
import unittest

from velocity_guidance import braking_velocity


class TestBrakingVelocity(unittest.TestCase):
    def check(self, target, expected, current=(0, 0, 0), **kwargs):
        actual = braking_velocity(current, target, **kwargs)
        self.assertEqual(len(actual), 3)
        for value, wanted in zip(actual, expected, strict=True):
            self.assertAlmostEqual(value, wanted, places=7)

    def test_same_position(self):
        self.check((1, 2, -5), (0, 0, 0), current=(1, 2, -5))

    def test_deadband(self):
        for d in (0.09, 0.10):
            with self.subTest(d=d):
                self.check((d, 0, 0), (0, 0, 0))

    def test_just_outside_deadband(self):
        self.check((0.11, 0, 0), (math.sqrt(0.088), 0, 0))

    def test_inside_arrival_radius_before_dwell(self):
        self.check((0.30, 0, 0), (math.sqrt(0.24), 0, 0))

    def test_climb_one_metre(self):
        self.check((2, 1, -5), (0, 0, -math.sqrt(0.8)), current=(2, 1, -4))

    def test_three_four_five(self):
        self.check((3, 4, 0), (1.2, 1.6, 0))

    def test_diagonal_3d_at_cap(self):
        self.check((4, -4, 2), (4 / 3, -4 / 3, 2 / 3))

    def test_custom_parameters(self):
        self.check((0, 1, 0), (0, 1, 0), max_deceleration=0.5)
        self.check((0, 10, 0), (0, 1.5, 0), max_speed=1.5)

    def test_speed_limit_sweep(self):
        for i in range(1, 101):
            d = i / 10
            v = braking_velocity((0, 0, 0), (d, -d, d))
            self.assertLessEqual(math.hypot(*v), 2.0 + 1e-9)


if __name__ == "__main__":
    unittest.main(verbosity=2)
