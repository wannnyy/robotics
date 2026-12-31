"""Session 03, exercise 4. Offline math only. NED positions in m, velocities in m/s."""

import math
import unittest


# Standalone versions for this exercise. If your navigation module already
# provides these helpers, replace both definitions with imports from it.
def distance(current, target):
    return math.dist(current, target)


def velocity_vector(current, target, speed):
    dist = distance(current, target)
    if dist == 0:
        return (0.0, 0.0, 0.0)
    return tuple((goal - pos) / dist * speed
                 for pos, goal in zip(current, target, strict=True))


def proportional_velocity(current, target, max_speed=2.0, kp=0.5, tolerance=0.1):
    """Return a velocity pointing toward the target. kp is in 1/s."""
    dist = distance(current, target)
    if dist <= tolerance:
        return (0.0, 0.0, 0.0)

    # Limit the magnitude before splitting it into North, East and Down.
    desired_speed = min(max_speed, kp * dist)
    return velocity_vector(current, target, desired_speed)


def braking_velocity(current, target, max_speed=2.0, max_deceleration=0.4, tolerance=0.1):
    """Return a capped NED velocity using the stopping distance d = v² / (2a)."""
    dist = distance(current, target)
    if dist <= tolerance:
        return (0.0, 0.0, 0.0)

    desired_speed = min(max_speed, math.sqrt(2 * max_deceleration * dist))
    return velocity_vector(current, target, desired_speed)
def hybrid_velocity(
    current,
    target,
    alpha=0.5,
    max_speed=2.0
):
    if not 0 <= alpha <= 1:
        raise ValueError("alpha must be between 0 and 1")

    v_b = proportional_velocity(
        current, target, max_speed=max_speed
    )

    v_c = braking_velocity(
        current, target, max_speed=max_speed
    )

    return (
        v_c[0] * alpha + v_b[0] * (1 - alpha),
        v_c[1] * alpha + v_b[1] * (1 - alpha),
        v_c[2] * alpha + v_b[2] * (1 - alpha)
    )
class TestProportionalVelocity(unittest.TestCase):
    def check_vector(self, target, expected, current=(0, 0, 0), **settings):
        actual = proportional_velocity(current, target, **settings)
        self.assertEqual(len(actual), 3)
        for value, wanted in zip(actual, expected, strict=True):
            self.assertAlmostEqual(value, wanted, places=7)

    def test_same_position(self):
        self.check_vector((0, 0, 0), (0, 0, 0))

    def test_at_tolerance(self):
        self.check_vector((0.1, 0, 0), (0, 0, 0))

    def test_just_outside_tolerance(self):
        self.check_vector((0.11, 0, 0), (0.055, 0, 0))

    def test_far_north(self):
        self.check_vector((10, 0, 0), (2, 0, 0))

    def test_near_north(self):
        self.check_vector((1, 0, 0), (0.5, 0, 0))

    def test_diagonal_speed_cap(self):
        self.check_vector((3, 4, 0), (1.2, 1.6, 0))

    def test_climb_is_negative_down(self):
        self.check_vector((0, 0, -2), (0, 0, -1))

    def test_custom_gain_and_origin(self):
        self.check_vector((1, 2, -5), (-0.5, 0, 0), current=(3, 2, -5), kp=0.25)

    def test_custom_speed_cap(self):
        self.check_vector((0, 5, 0), (0, 1, 0), max_speed=1.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
