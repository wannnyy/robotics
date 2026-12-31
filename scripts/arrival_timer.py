"""Exercise 6. Offline only. All test times are synthetic monotonic seconds."""
import math
import unittest


class ArrivalTimer:
    def __init__(self, radius=0.5, dwell=1.0, max_gap=0.35):
        self.radius = radius
        self.dwell = dwell
        self.max_gap = max_gap  # Exercise setting for a nominal 10 Hz stream.
        self.last_sample = None
        self.stable_since = None

    def check_stream(self, now):
        """Call independently even if no new position arrives."""
        if self.last_sample is not None and now - self.last_sample > self.max_gap:
            self.stable_since = None
            raise TimeoutError("Position stream stale")

    def update(self, now, error_m):
        """Call once per fresh sample. Return True only after continuous dwell."""
        if not math.isfinite(now) or not math.isfinite(error_m) or error_m < 0:
            self.stable_since = None
            raise ValueError("Invalid sample")
        if self.last_sample is not None and now <= self.last_sample:
            self.stable_since = None
            raise ValueError("Expected a newer sample")
        self.check_stream(now)
        self.last_sample = now

        # TODO 1: If error_m exceeds the radius, clear stable_since and return False.
        if error_m > self.radius:
            self.stable_since = None
            return False
        # TODO 2: Start the timer only on entry. A timestamp of 0.0 is valid.
        if self.stable_since is None:
            self.stable_since = now
        # TODO 3: Replace this placeholder with the elapsed-time comparison.
        if now - self.stable_since >= self.dwell:
            self.stable_since = None
            return True
        return False


class TestArrival(unittest.TestCase):
    def setUp(self):
        self.timer = ArrivalTimer()

    def test_one_second_including_boundary(self):
        for i in range(10):
            self.assertFalse(self.timer.update(i / 10, 0.5))
        self.assertTrue(self.timer.update(1.0, 0.5))

    def test_one_bad_sample_restarts_dwell(self):
        for i in range(9):
            self.assertFalse(self.timer.update(i / 10, 0.3))
        self.assertFalse(self.timer.update(0.9, 0.51))
        self.assertIsNone(self.timer.stable_since)
        for i in range(10, 20):
            self.assertFalse(self.timer.update(i / 10, 0.3))
        self.assertTrue(self.timer.update(2.0, 0.3))

    def test_silence_without_another_sample(self):
        self.timer.update(0.0, 0.2)
        self.timer.update(0.1, 0.2)
        self.assertEqual(self.timer.stable_since, 0.0)
        with self.assertRaises(TimeoutError):
            self.timer.check_stream(0.5)
        self.assertIsNone(self.timer.stable_since)

    def test_late_sample_cannot_complete_dwell(self):
        for i in range(8):
            self.timer.update(i / 10, 0.2)
        with self.assertRaises(TimeoutError):
            self.timer.update(1.1, 0.2)
        self.assertIsNone(self.timer.stable_since)

    def test_irregular_intervals(self):
        for t in (3.0, 3.2, 3.5, 3.8, 3.99):
            self.assertFalse(self.timer.update(t, 0.4))
        self.assertTrue(self.timer.update(4.0, 0.4))

    def test_duplicate_timestamp(self):
        self.timer.update(0.0, 0.2)
        with self.assertRaises(ValueError):
            self.timer.update(0.0, 0.2)
        self.assertIsNone(self.timer.stable_since)


if __name__ == "__main__":
    unittest.main(verbosity=2)
