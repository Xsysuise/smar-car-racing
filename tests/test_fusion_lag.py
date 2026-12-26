"""Synthetic checks for the offline latency diagnostic."""

import math
from copy import deepcopy
from unittest import TestCase

from fusion.lag import estimate_lag


def track(delay, speed):
    # Vehicle faces north. Signed displacements must use Y and allow reverse.
    result = []
    y = 1.5
    for i in range(201):
        t = i / 20
        if i:
            y += speed(t - 0.025) / 20
        result.append({"t": t, "kind": "imu", "w": 0.0})
        result.append(
            {
                "t": t,
                "kind": "wheel",
                "pose": [0.0, y, math.pi / 2],
                "v": speed(t - delay),
            }
        )
    return result


def maneuver(t):
    if 1 <= t <= 3:
        return 0.2
    return -0.15 if 4.5 <= t <= 6 else 0.0


class Lag(TestCase):
    def test_positive_delay_and_no_mutation(self):
        rows = track(1.25, maneuver)
        original = deepcopy(rows)
        fit = estimate_lag(rows)
        self.assertAlmostEqual(fit["lag_s"], 1.25, delta=0.03)
        self.assertGreater(fit["correlation"], 0.95)
        self.assertLess(fit["zero_lag_correlation"], 0.6)
        self.assertEqual(rows, original)

    def test_zero_lag_and_unidentifiable_motion(self):
        self.assertLess(estimate_lag(track(0, maneuver))["lag_s"], 0.04)
        self.assertIsNone(estimate_lag(track(0, lambda t: 0.1)))
        self.assertIsNone(estimate_lag(track(0, lambda t: math.sin(math.tau * t))))
        self.assertIsNone(estimate_lag(track(2.4, maneuver)))

    def test_invalid_signals_and_short_windows(self):
        rows = track(1.25, maneuver)
        self.assertIsNone(estimate_lag([]))
        self.assertIsNone(estimate_lag(rows[:60]))
        self.assertIsNone(estimate_lag(rows[:60] + rows[100:]))
        rows[1]["v"] = math.nan
        self.assertIsNone(estimate_lag(rows))
