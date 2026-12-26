"""Analytic two-wall scans with known signed vehicle errors."""

import json
import math
import random
from unittest import TestCase

from perception.corridor import estimate_corridor


def scan(offset=0.12, heading=0.10, width=1.3, slope_error=0, noise=0.003):
    rng = random.Random(91)
    points = []
    for sign in (1, -1):
        for i in range(81):
            x = -0.6 + i * 0.02
            # Project a car-frame point onto the corridor's world lateral axis.
            y = (sign * width / 2 - offset - x * math.sin(heading)) / math.cos(heading)
            y += sign * slope_error * x + rng.gauss(0, noise)
            points.append((x, y))
    rng.shuffle(points)
    return points


class Corridor(TestCase):
    def test_signed_pose_despite_scattered_returns(self):
        for offset, heading in [(0.12, 0.10), (-0.17, -0.14)]:
            points = scan(offset, heading)
            points += [(i / 25, 0.19) for i in range(12)] + [(math.nan, 0.1)]
            result = estimate_corridor(points, 1.3)
            self.assertTrue(result["valid"], result)
            self.assertAlmostEqual(result["lateral_m"], offset, delta=0.002)
            self.assertAlmostEqual(result["heading_rad"], heading, delta=0.003)
            self.assertAlmostEqual(result["width_m"], 1.3, delta=0.003)
            self.assertLess(result["quality"]["left"]["inlier_ratio"], 1)
            json.dumps(result, allow_nan=False)

    def test_reject_one_sided_and_partial_scans(self):
        for points in ([], [(x, y) for x, y in scan() if y > 0],
                       [(x, y) for x, y in scan() if y < 0 or abs(x) > 0.21],
                       [(x, y) for x, y in scan() if x > 0]):
            result = estimate_corridor(points, 1.3)
            self.assertFalse(result["valid"], result)
            self.assertIsNone(result["lateral_m"])
            self.assertIsNone(result["heading_rad"])

    def test_reject_parallelism_width_noise_and_outliers(self):
        self.assertEqual(estimate_corridor(scan(slope_error=0.05), 1.3)["reason"],
                         "nonparallel")
        self.assertEqual(estimate_corridor(scan(width=1.1), 1.3)["reason"],
                         "width_mismatch")
        self.assertFalse(estimate_corridor(scan(noise=0.035), 1.3)["valid"])
        clutter = scan() + [(i / 50 - 0.6, -0.2) for i in range(60)]
        self.assertFalse(estimate_corridor(clutter, 1.3)["valid"])
        self.assertFalse(estimate_corridor(scan(), math.nan)["valid"])
        self.assertFalse(estimate_corridor([(1.0,)], 1.3)["valid"])
