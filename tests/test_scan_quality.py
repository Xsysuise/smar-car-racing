"""Offline G6 angular masks and causal RF2O timestamp pairing."""

import math
from types import SimpleNamespace as Obj
from unittest import TestCase

from fusion.coverage import ScanQuality


def scan(n=360, missing=(), **changes):
    ranges = [2.0] * n
    for i in missing:
        ranges[i] = 0.0
    fields = dict(
        ranges=ranges, angle_min=-math.pi, angle_max=math.pi,
        angle_increment=math.tau / (n - 1), range_min=0.1, range_max=16.0,
        scan_time=0.1, time_increment=0.1 / (n - 1),
    )
    return Obj(**dict(fields, **changes))


class ScanQualityTests(TestCase):
    def test_pair_required_and_history_matches_sensor_stamp(self):
        q = ScanQuality()
        self.assertFalse(q.assess(1.0).allowed)
        self.assertFalse(q.observe(1.0, scan()).allowed)
        good = q.observe(1.1, scan())
        self.assertTrue(good.allowed)
        self.assertEqual((good.coverage, good.overlap, good.variance_scale), (1, 1, 1))
        self.assertFalse(q.observe(1.2, scan(time_increment=0)).allowed)
        self.assertEqual(q.assess(1.1 + 2e-7), good)
        self.assertFalse(q.assess(1.11).allowed)
        self.assertFalse(q.assess(1.2).allowed)
        self.assertFalse(q.observe(1.3, scan()).allowed)
        self.assertTrue(q.observe(1.4, scan()).allowed)
        self.assertFalse(q.assess(1.1).allowed)

    def test_partial_loss_increases_variance_without_filling_missing_values(self):
        q = ScanQuality()
        q.observe(1.0, scan())
        message = scan(missing=range(0, 360, 4))
        b = q.observe(1.1, message)
        self.assertTrue(b.allowed)
        self.assertEqual((b.coverage, b.overlap, b.gap_deg), (0.75, 0.75, 1))
        self.assertGreater(b.variance_scale, 1)
        self.assertEqual(message.ranges.count(0.0), 90)
        c = q.observe(1.2, scan(missing=range(1, 360, 4)))
        self.assertTrue(c.allowed)
        self.assertEqual(c.overlap, 0.5)
        self.assertGreater(c.variance_scale, b.variance_scale)

    def test_directional_gaps_include_the_wrap_and_combined_blind_sector(self):
        for missing in (range(169, 191), range(-11, 11)):
            q = ScanQuality()
            q.observe(1.0, scan())
            bad = q.observe(1.1, scan(missing=missing))
            self.assertGreater(bad.coverage, 0.90)
            self.assertFalse(bad.allowed)
            self.assertEqual(bad.gap_deg, 22)
        q = ScanQuality()
        q.observe(1.0, scan(missing=range(0, 16)))
        bad = q.observe(1.1, scan(missing=range(16, 32)))
        self.assertGreater(bad.overlap, 0.90)
        self.assertFalse(bad.allowed)
        sparse = [i for i in range(165, 195) if i % 6]
        bad = q.observe(1.2, scan(missing=sparse))
        self.assertLess(bad.gap_deg, 6)
        self.assertIn("方向缺口", bad.reason)

    def test_distinct_sparse_masks_are_not_a_good_pair(self):
        q = ScanQuality()
        q.observe(1.0, scan(missing=range(0, 360, 3)))
        bad = q.observe(1.1, scan(missing=range(1, 360, 3)))
        self.assertAlmostEqual(bad.overlap, 1 / 3)
        self.assertFalse(bad.allowed)
        self.assertIn("重叠", bad.reason)
        sparse = scan(ranges=[math.inf, math.nan, -1, 0.05, 17, 1.5] * 60)
        bad = q.observe(1.2, sparse)
        self.assertFalse(bad.allowed)
        self.assertAlmostEqual(bad.coverage, 1 / 6)

    def test_timing_faults_override_perfect_coverage(self):
        for duration, step, text in (
            (0.1, 0, "降级"), (0.4, 0.4 / 7198, "7199"), (0.13, 1 / 18000, "跨圈"),
            (0.1, math.nan, "时间"), (0.1, 1 / 10000, "采样点数"),
        ):
            q = ScanQuality()
            q.observe(1.0, scan(1818))
            r = q.observe(1.1, scan(1818, scan_time=duration, time_increment=step))
            self.assertFalse(r.allowed)
            self.assertEqual(r.coverage, 1)
            self.assertIn(text, r.reason)

    def test_cadence_invalid_grid_and_clock_regression_break_the_pair(self):
        q = ScanQuality()
        q.observe(1.0, scan())
        self.assertFalse(q.observe(1.25, scan()).allowed)
        self.assertTrue(q.observe(1.35, scan()).allowed)
        for t in (1.35, 1.3, math.nan, None):
            self.assertFalse(q.observe(t, scan()).allowed)
            self.assertFalse(q.assess(t).allowed)
        self.assertFalse(q.observe(1.45, scan()).allowed)
        self.assertTrue(q.observe(1.55, scan()).allowed)
        self.assertFalse(q.observe(1.65, scan(720)).allowed)
        self.assertFalse(q.observe(1.75, scan(720, angle_increment=-0.01)).allowed)
        self.assertFalse(q.observe(1.85, scan(720)).allowed)
        self.assertTrue(q.observe(1.95, scan(720)).allowed)
