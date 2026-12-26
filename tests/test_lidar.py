"""Offline checks of G6 audit numbers, without ROS or any device."""

import math
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from scripts.diagnose_lidar import Frame, echo_coverage, summarize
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


class PartialScanAudit(TestCase):
    def test_circular_no_echo_sector(self):
        msg = SimpleNamespace(
            ranges=[0, 0.01, 1, math.nan, math.inf, 2, 6, 0],
            range_min=0.1,
            range_max=5,
            angle_increment=math.tau / 8,
        )
        self.assertEqual(echo_coverage(msg), (2, 180.0))
        msg.ranges = [0] * 8
        self.assertEqual(echo_coverage(msg), (0, 360.0))
        msg.ranges = [1] * 8
        self.assertEqual(echo_coverage(msg), (8, 0.0))
        msg.angle_increment *= -1
        self.assertEqual(echo_coverage(msg), (None, None))

    @patch("scripts.diagnose_lidar.sdk_slots", side_effect=AssertionError)
    def test_partial_uses_frame_time_only_and_retains_stale_check(self, _slots):
        frames = [
            Frame(0, 1, 0.1, 0, 0.1, 360, valid_echoes=190, max_no_echo_deg=22),
            Frame(0.1, 2, 0.1, 0, 0.11, 360, valid_echoes=210, max_no_echo_deg=31),
        ]
        r = summarize(frames, 1, 230400, partial_scan=True)
        self.assertEqual(r["hz"], 10)
        self.assertEqual(r["max_age_s"], 1)
        self.assertEqual(r["stale_intervals"], 1)
        self.assertEqual(r["valid_echoes_median"], 200)
        self.assertEqual(r["max_no_echo_deg"], 31)
        self.assertEqual(r["invalid_timing_frames"], 0)
        self.assertEqual(r["scan_time_max_s"], 0.11)
        self.assertNotIn("sdk_slots_max", r)
        self.assertFalse(r["autonomous_allowed"])
        self.assertIn("禁止自动驾驶", r["warning"])

    def test_partial_missing_or_bad_timing_does_not_allow_autonomy(self):
        empty = summarize([], 0, 230400, partial_scan=True)
        self.assertFalse(empty["autonomous_allowed"])
        frames = [
            Frame(i, i, 0, inc, dt, 360)
            for i, (inc, dt) in enumerate([(0, 0), (0, math.nan), (1e-4, 0.1)])
        ]
        r = summarize(frames, 3, 230400, partial_scan=True)
        self.assertEqual(r["invalid_timing_frames"], 3)
        self.assertIsNone(r["scan_time_max_s"])
        self.assertIsNone(r["max_no_echo_deg"])
        self.assertFalse(r["autonomous_allowed"])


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
            for invalid in (None, "http://127.0.0.1:11311", "http://localhost:11321/",
                            "http://127.0.0.2:11321", team + "//", team + "/rpc",
                            team + "?a", team + "#fragment", team + "@host/"):
                with self.subTest(master=invalid), self.assertRaises(RuntimeError):
                    check(invalid, device, proc)
            check(team, device, proc)
            check(team + "/", device, proc)
            fds = proc / "17/fd"
            fds.mkdir(parents=True)
            (fds / "3").symlink_to("/dev/null")
            for master in (team, team + "/"):
                with self.assertRaisesRegex(RuntimeError, "PID 17"):
                    check(master, device, proc)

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


class PartialG6(TestCase):
    def test_xor_recovery_and_truncated_packet_tail(self):
        import struct

        from car_packages.scorpio_web_teleop.scripts.g6_partial import packets

        # A small distance packet with correct protocol XOR.
        first, last = 1, 27
        check = 0x55AA ^ 0x0200 ^ first ^ last ^ 2000 ^ 2001
        packet = struct.pack("<7H", 0x55AA, 0x0200, first, last, check, 2000, 2001)
        b = bytearray(b"noise" + packet + packet[:4])
        b[9] ^= 0x10
        self.assertFalse(list(packets(b)))
        b.extend(packet[4:])
        self.assertEqual(list(packets(b)), [(0, 13, (2000, 2001))])
        self.assertFalse(b)

    def test_wrap_inside_packet_without_ring_marker(self):
        from car_packages.scorpio_web_teleop.scripts.g6_partial import Turns, project

        turns = Turns()
        results = []
        # One sector is missing. Use different distances on either side of
        # the second wrap to catch contamination by the following revolution.
        for k in range(19):
            if k == 6:
                continue
            values = [2000] * 80 if k != 18 else [2000] * 40 + [4000] * 40
            first = (350 + k * 20) % 360
            results.extend(turns.feed(first * 64, 1264, values, k / 180))
        self.assertEqual(len(results), 1)
        ranges, duration, count, gap = results[0]
        self.assertAlmostEqual(duration, 0.1)
        self.assertEqual(count, 17 * 80)
        self.assertGreater(gap, 20)
        self.assertEqual(ranges[project(120 * 64, 2000)], 0.0)
        self.assertEqual(ranges[project(180 * 64, 2000)], 1.0)
        self.assertEqual(max(ranges), 1.0)
        self.assertIn("禁止自动驾驶", g6_issue(duration, 0, len(ranges)))

    def test_large_discontinuity_drops_partial_turn(self):
        from car_packages.scorpio_web_teleop.scripts.g6_partial import Turns

        t = Turns()
        self.assertFalse(list(t.feed(350 * 64, 1264, [2000] * 80, 0.02)))
        self.assertIsNotNone(t.start)
        self.assertFalse(list(t.feed(150 * 64, 1264, [2000] * 80, 0.06)))
        self.assertIsNone(t.start)
