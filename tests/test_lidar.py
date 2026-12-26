"""Offline checks of G6 audit numbers, without ROS or any device."""

from unittest import TestCase

from scripts.diagnose_lidar import Frame, summarize
from telemetry.lidar import g6_issue


class LidarAudit(TestCase):
    def test_single_frame_reason_and_ten_percent_boundary(self):
        inc = 1 / 18000
        self.assertEqual(g6_issue(1979 * inc, inc, 1800), "")
        self.assertIn("跨圈", g6_issue(1980 * inc, inc, 1800))
        self.assertIn("7199", g6_issue(7198 * inc, inc, 1800))
        self.assertIn("时间", g6_issue(7199 * inc, inc, 1800))
        self.assertTrue(g6_issue(None, inc, 1800))
        self.assertTrue(g6_issue(0.1, inc, 0))

    def test_starved_despite_consecutive_sequences(self):
        frames = [
            Frame(t, i, 0.1, 1 / 18000, 0.1, 1818) for i, t in enumerate((0, 0.1, 1))
        ]
        r = summarize(frames, 1.7, 230400, 23048)
        self.assertEqual(r["seq_breaks"], 0)
        self.assertEqual(r["stale_intervals"], 2)
        self.assertEqual(r["payload_min_Bps"], 36000)
        self.assertTrue(r["payload_exceeds_uart"])
        self.assertEqual(r["max_age_s"], 1.0)

    def test_fixed_circle_skips_cropped_scans_and_reports_g6_cap(self):
        inc = 5.555499956244603e-05
        frames = [
            Frame(0, 1, 0.1, inc, 0.3998848795890808, 1818),
            Frame(0.1, 2, 0.1, inc, 2080 * inc, 1818),
            Frame(0.2, 3, 0.1, inc, 1799 * inc, 1818),
            Frame(0.3, 4, 0.1, inc, 1799 * inc, 909, fixed_circle=False),
        ]
        r = summarize(frames, 0.4, 230400)
        self.assertEqual(r["sdk_slots_max"], 7199)
        self.assertEqual(r["sdk_capped_frames"], 1)
        self.assertEqual(r["multi_turn_checked_frames"], 3)
        self.assertEqual(r["multi_turn_risk_frames"], 2)
        self.assertEqual(r["invalid_timing_frames"], 0)

    def test_invalid_timing_does_not_fake_or_hide_a_cap(self):
        import json

        samples = [
            (0.1, 0),
            (float("nan"), 1e-4),
            (0.1, float("inf")),
            (0.4, 1 / 18000),
        ]
        frames = [Frame(i, i, 0, inc, dt, 1818) for i, (dt, inc) in enumerate(samples)]
        r = summarize(frames, 4, 230400)
        self.assertEqual(r["invalid_timing_frames"], 4)
        self.assertEqual(r["sdk_capped_frames"], 0)
        self.assertIsNone(r["sdk_slots_max"])
        self.assertEqual(r["multi_turn_checked_frames"], 0)
        json.dumps(r, allow_nan=False)

    def test_normal_and_missing_data(self):
        frames = [Frame(i / 10, i, 0.1, 1 / 18000, 0.1, 1818) for i in range(10)]
        r = summarize(frames, 1, 512000)
        self.assertEqual(r["hz"], 10)
        self.assertFalse(r["payload_exceeds_uart"])
        self.assertEqual(r["stale_intervals"], 0)
        self.assertIn("error", summarize([], 1, None))


class LaunchProfiles(TestCase):
    def test_only_team_and_unoccupied_device(self):
        import tempfile
        from pathlib import Path

        from car_packages.scorpio_web_teleop.scripts.guard_g6 import check

        team = "http://127.0.0.1:11321"
        with tempfile.TemporaryDirectory() as tmp:
            proc = Path(tmp)
            device = proc / "ydlidar"
            device.symlink_to("/dev/null")
            with self.assertRaises(RuntimeError):
                check("http://127.0.0.1:11311", device, proc)
            check(team, device, proc)
            fds = proc / "17/fd"
            fds.mkdir(parents=True)
            (fds / "3").symlink_to("/dev/null")
            with self.assertRaisesRegex(RuntimeError, "PID 17"):
                check(team, device, proc)

    def test_default_and_explicit_profiles(self):
        import xml.etree.ElementTree as ET
        from pathlib import Path

        folder = (
            Path(__file__).resolve().parents[1]
            / "car_packages/scorpio_web_teleop/launch"
        )
        for name in ("driver_g6", "g6_lidar"):
            launch = ET.parse(folder / (name + ".launch"))
            self.assertIn("127.0.0.1:11321", launch.find("./group").get("if"))
        self.assertEqual(
            launch.find("./arg[@name='profile']").get("default"), "baseline"
        )
        node = launch.find("./group/node")
        self.assertIn("guard_g6.py", node.get("launch-prefix"))
        for name, baseline, official, low in [
            ("baudrate", 230400, 512000, 230400),
            ("sample_rate", 9, 18, 10),
        ]:
            expr = node.find(f"./param[@name='{name}']").get("value")
            self.assertIn(f"'baseline':{baseline}", expr)
            self.assertIn(f"'official':{official}", expr)
            self.assertIn(f"'sdk_low':{low}", expr)
