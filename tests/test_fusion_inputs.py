"""Regression checks at the offline sensor boundary, without ROS or hardware."""

import math
from unittest import TestCase

from fusion.scenarios import scenarios
from fusion.score import health, score
from fusion.sensors import Inputs, incremental, prepare


class SensorBoundary(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = scenarios()

    def test_negative_distance_and_gap_do_not_imply_stop(self):
        wheel = [
            {"kind": "wheel", "t": t, "pose": [1, y, -math.pi / 2]}
            for t, y in [(0.0, 1.0), (0.05, 1.01), (1.0, 1.2), (1.05, 1.19)]
        ]
        events = list(incremental(wheel))
        self.assertEqual([r["t"] for r in events], [0.05, 1.05])
        self.assertAlmostEqual(events[0]["v"], -0.2)
        self.assertAlmostEqual(events[1]["v"], 0.2)

    def test_reject_jump_both_sides_and_never_pass_truth(self):
        rows = self.cases["laser_fault"]
        events, stats = prepare(rows)
        self.assertEqual((stats["laser_gap"], stats["laser_jump"]), (1, 2))
        self.assertFalse(any("pose" in e or e["kind"] == "truth" for e in events))
        prefix, _ = prepare(rows[:500])
        self.assertEqual(prefix, events[: len(prefix)])
        degraded = [
            dict(e, partial_scan=True) if e["kind"] == "laser" else e for e in rows
        ]
        self.assertFalse(any(e["kind"] == "laser" for e in prepare(degraded)[0]))

    def test_wheel_dropout_despite_imu_and_laser_updates(self):
        events, _ = prepare(self.cases["wheel_dropout"])
        self.assertEqual(
            health(events, 18), [{"source": "wheel", "start": 6.2, "end": 8.0}]
        )
        self.assertTrue(all(e["kind"] == "imu" for e in events if 6.25 < e["t"] < 8))

    def test_gyro_bias_and_slow_motion(self):
        _, stats = prepare(incremental(self.cases["speed_lag"]))
        self.assertAlmostEqual(stats["gyro_bias_rad_s"], 0.001, delta=0.0004)
        f = Inputs()
        for i in range(30):
            obs = f.push({"kind": "wheel", "v": 0.01, "t": i / 20})
            f.push({"kind": "imu", "w": 0.001, "t": i / 20})
            self.assertEqual(obs["v"], 0.01)
        self.assertIsNone(f.push({"kind": "wheel", "v": float("nan"), "t": 2.0}))
        self.assertFalse(f.fresh("wheel", 2.0))

    def test_score_wraps_yaw_and_skips_missing_track(self):
        track = [[0, 0, 0, 3.1], [0.1, 1, 0, -3.1], [1, 3, 0, 0]]
        result = score([[0.05, 0.5, 0, math.pi], [0.5, 0, 0, 0]], track)
        self.assertEqual(result["compared"], 1)
        self.assertAlmostEqual(result["end_yaw_deg"], 0)
