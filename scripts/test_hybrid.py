"""Exercise 10. Offline only. Run beside velocity_guidance.py and arrival_timer.py."""
import math
import unittest

from arrival_timer import ArrivalTimer
from velocity_guidance import braking_velocity, hybrid_velocity, proportional_velocity


class TestHybrid(unittest.TestCase):
    def check_vector(self, got, expected):
        self.assertEqual(len(got), 3)
        for x, y in zip(got, expected, strict=True):
            self.assertAlmostEqual(x, y, places=7)

    def test_alpha_zero_is_B(self):
        a, b = (1, 2, -5), (2, 0, -4)
        self.check_vector(hybrid_velocity(a, b, alpha=0), proportional_velocity(a, b))

    def test_alpha_one_is_C(self):
        a, b = (1, 2, -5), (2, 0, -4)
        self.check_vector(hybrid_velocity(a, b, alpha=1), braking_velocity(a, b))

    def test_default_half(self):
        self.check_vector(hybrid_velocity((0, 0, 0), (1, 0, 0)),
                          ((0.5 + math.sqrt(0.8)) / 2, 0, 0))

    def test_quarter_weight_three_axes(self):
        # Displacement (1, -2, -2) has length 3 m. C gets 25% of the weight.
        speed = 0.75 * 1.5 + 0.25 * math.sqrt(2.4)
        self.check_vector(hybrid_velocity((1, 2, -3), (2, 0, -5), alpha=0.25),
                          (speed / 3, -2 * speed / 3, -2 * speed / 3))

    def test_deadband(self):
        for d in (0, 0.09, 0.10):
            self.check_vector(hybrid_velocity((0, 0, 0), (d, 0, 0)), (0, 0, 0))

    def test_crossover(self):
        for alpha in (0, 0.25, 0.5, 0.75, 1):
            self.check_vector(hybrid_velocity((0, 0, 0), (0, 0, -3.2), alpha=alpha),
                              (0, 0, -1.6))

    def test_cap(self):
        for alpha in (0, 0.25, 0.5, 0.75, 1):
            for i in range(101):
                d = i / 10
                v = hybrid_velocity((0, 0, 0), (d, -d, d), alpha=alpha)
                self.assertLessEqual(math.hypot(*v), 2 + 1e-9)

    def test_invalid_alpha(self):
        for weight in (-0.01, 1.01, math.nan, math.inf, -math.inf):
            with self.subTest(alpha=weight), self.assertRaises(ValueError):
                hybrid_velocity((0, 0, 0), (1, 0, 0), alpha=weight)

    def test_ideal_square(self):
        # Match the prior ideal model. Carry the actual endpoint into each new leg.
        pos = (0., 0., -5.)
        total = 0
        for target in [(10, 0, -5), (10, 10, -5), (0, 10, -5), (0, 0, -5)]:
            timer = ArrivalTimer(radius=0.5, dwell=1., max_gap=0.5)
            for tick in range(301):
                if timer.update((total + tick) / 10, math.dist(pos, target)):
                    total += tick
                    break
                cmd = hybrid_velocity(pos, target, alpha=0.5)
                pos = tuple(x + v / 10 for x, v in zip(pos, cmd, strict=True))
            else:
                self.fail(f"No arrival at {target}")
        print(f"\nD: 4/4 verified | ideal 10 Hz model {total / 10:.1f} s")
        self.assertAlmostEqual(total / 10, 29.2, delta=0.4)


if __name__ == "__main__":
    unittest.main(verbosity=2)
