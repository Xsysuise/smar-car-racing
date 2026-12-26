"""Bounded local localization, with neither ROS nor a running vehicle."""

import json
import signal
import struct
import subprocess
from io import BytesIO
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from console.live import Live
from console.maps import START_POSE
from console.renderer import Picture
from console.rviz.amcl import Matcher, SLAM_PARAMS
from telemetry.navigation import GRID
from telemetry.relocalize import Relocation
from test_vehicle_runtime import observations


class StartWindowTests(TestCase):
    def setUp(self):
        self.now = 0.0
        self.frame = dict(observations(), trial=True, fusion=dict(stationary=True, counts={}),
                          amcl_age=0., correction_age=0., localization_issue="")
        self.start = self.frame["mapped"]
        self.reader = SimpleNamespace(
            run=SimpleNamespace(busy=False, unconfirmed=False), planner_idle=True, last_status=0.,
            trial=True, turns=SimpleNamespace(), snapshot=lambda: self.frame)
        self.amcl = Mock()
        self.amcl.seed.side_effect = lambda pose, commit: commit(lambda: .25)
        self.loc = Relocation(self.reader, self.amcl, Mock(), lambda: self.now)
        self.loc.matcher.score.return_value = .9
        self.loc.deadline = 12
        self.loc.result = dict(state="WAITING", purpose="start")

    def drive_clock(self, on_tick):
        def wait(dt):
            self.now += dt
            self.reader.last_status = stamp = self.now
            header = SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: stamp))
            self.reader.amcl = (header, stamp, self.start)
            self.reader.last_scan = (header, stamp)
            self.frame["anchor_stamp"] = stamp
            self.frame["scan"]["seq"] = round(100 * stamp)
            on_tick(self.loc.result["state"])

        with patch("telemetry.relocalize.time.sleep", wait):
            self.loc._work(0, "start")
        self.amcl.seed.assert_called_once()

    def test_confirmed_start_pending_after_one_minute_without_reseeding(self):
        self.frame["preflight"] = []
        seen = []
        def tick(state):
            if state != "READY":
                return
            self.assertFalse(self.loc.launch_issue(self.frame))
            if self.now < 65:
                self.loc.keep_ready(self.frame)
                self.assertNotIn("remaining", self.frame["relocation"])
                seen.append(self.now)
            else:
                deadline = self.loc.deadline
                self.frame["scan"]["seq"] = self.loc.ready_seq
                self.loc.keep_ready(self.frame)
                self.assertEqual(deadline, self.loc.deadline)
                self.now = deadline
                self.frame["scan"]["seq"] += 1
                self.loc.keep_ready(self.frame)
                self.assertEqual(deadline, self.loc.deadline)
        self.drive_clock(tick)
        self.assertGreater(seen[-1], 64)
        self.assertEqual(self.loc.matcher.score.call_count, 6)  # 3 AMCL / TF pairs, no repeated wall scoring
        self.assertEqual(self.loc.status()["state"], "FAILED")

    def test_glitch_closes_launch_gate_until_three_new_matches_without_extending_window(self):
        deadlines, matches = [], []

        def tick(state):
            if state == "READY":
                deadlines.append(self.loc.deadline)
                self.assertFalse(self.loc.launch_issue(self.frame))
                if len(deadlines) == 1:
                    self.frame["scan_issue"] = "等待连续有效扫描"
                else:
                    self.now = self.loc.deadline
            elif deadlines:
                self.frame["scan_issue"] = ""
                self.assertTrue(self.loc.launch_issue(self.frame))
                matches.append(self.loc.result["matches"])

        self.drive_clock(tick)
        self.assertEqual(matches, [0, 1, 2])
        self.assertEqual(len(deadlines), 2)
        self.assertEqual(deadlines[0], deadlines[1])
        self.assertEqual(self.loc.status()["state"], "FAILED")

    def test_motion_conflict_or_changed_fusion_epoch_cannot_recover(self):
        for change in (dict(v=.03), dict(odom=[.03, 0, 0]), dict(conflict=True),
                       dict(fusion=dict(stationary=True, counts=dict(primary_gap=1)))):
            with self.subTest(change=change):
                self.setUp()
                self.drive_clock(lambda state: self.frame.update(change) if state == "READY" else None)
                self.assertEqual(self.loc.result["state"], "FAILED")
                self.assertTrue(self.loc.launch_issue(self.frame))
                self.assertEqual(self.amcl.update.call_count, 3)

    def test_raw_amcl_at_start_does_not_override_bad_navigation_transform(self):
        self.frame["mapped"] = [self.start[0] + .20, *self.start[1:]]
        self.drive_clock(lambda state: self.assertNotEqual(state, "READY"))
        self.assertEqual(self.loc.status()["state"], "FAILED")

    def test_old_correction_requests_refresh_even_with_fresh_amcl(self):
        counts = []

        def tick(state):
            if state == "READY":
                counts.append(self.amcl.update.call_count)
                self.frame["correction_age"] = .95
                if len(counts) == 2:
                    self.now = self.loc.deadline

        self.drive_clock(tick)
        self.assertEqual(counts, [3, 4])


class MatcherTests(TestCase):
    def setUp(self):
        self.now = 1.0
        self.launch = Mock()
        self.child = self.launch.return_value
        self.child.poll.return_value = None
        self.m = Matcher(lambda: self.now, self.launch)

    def test_shared_slam_laser_model_private_observer(self):
        from pathlib import Path
        import yaml
        root = Path(__file__).resolve().parents[1]
        cfg = yaml.safe_load((root / "car_packages/scorpio_web_teleop/config/race/amcl.yaml").read_text())
        self.m.start(1, False)
        args = self.launch.call_args[0][0]
        for key, value in SLAM_PARAMS.items():
            self.assertIn(f"_{key}:={value}", args)
            if key.startswith("laser_"):
                self.assertEqual(cfg[key], value)
        self.assertIn("_tf_broadcast:=false", args)
        self.assertIn("_global_frame_id:=local_map", args)
        self.assertIn("initialpose:=/race/seed", args)
        self.assertEqual(cfg["global_frame_id"], "map")
        self.assertTrue(cfg["tf_broadcast"])

    def test_once_and_stale_update(self):
        self.assertFalse(self.m.status()["running"])
        self.launch.assert_not_called()
        self.m.start(2, False)
        self.assertEqual(self.m.status()["remaining"], 12)
        self.m.matched()
        self.child.send_signal.assert_called_once_with(signal.SIGINT)
        self.child.wait.assert_called_once()
        self.assertFalse(self.m.running)
        self.now = 60.0
        self.m.matched()
        self.assertEqual(self.m.status()["state"], "done")
        self.launch.assert_called_once()

    def test_timeout_without_scans_or_ros_clock(self):
        self.m.start(4, False)
        self.now = 12.9
        self.assertEqual(self.m.status()["remaining"], 1)
        self.now = 13.0
        self.m.matched()
        self.assertEqual(self.m.status()["state"], "timeout")
        self.assertFalse(self.m.running)
        self.child.send_signal.assert_called_once_with(signal.SIGINT)

    def test_cancel_and_retry(self):
        self.m.start(1, False)
        self.child.wait.side_effect = [subprocess.TimeoutExpired("amcl", 0.65), 0]
        self.m.finish("cancelled")
        self.child.kill.assert_called_once()
        self.assertEqual(self.m.status()["state"], "cancelled")
        self.m.start(2, False)
        self.assertTrue(self.m.running)
        self.assertIn("__name:=race_amcl_2", self.launch.call_args[0][0])

    def test_process_failed(self):
        self.launch.side_effect = OSError
        self.m.start(1, False)
        self.assertEqual(self.m.status()["state"], "failed")
        self.launch.side_effect = None
        self.m.start(2, True)
        self.child.poll.return_value = 1
        self.assertEqual(self.m.status()["state"], "failed")
        self.assertFalse(self.m.running)

    def test_task_confirmation_is_bounded(self):
        self.m.start(1, True)
        self.m.matched()
        self.now = 31.0
        self.m.matched()
        self.assertEqual(self.m.status()["remaining"], 15)
        self.now = 46.0
        self.assertEqual(self.m.status()["state"], "timeout")

    def test_only_confirmed_task_can_track(self):
        self.m.start(2, True)
        self.m.track()
        self.assertNotEqual(self.m.purpose, "tracking")
        self.m.matched()
        self.m.track()
        self.now = 99.0
        self.assertTrue(self.m.status()["running"])
        self.assertIsNone(self.m.status()["remaining"])
        self.m.finish("cancelled")
        self.assertFalse(self.m.status()["running"])


class IntegrationTests(TestCase):
    def setUp(self):
        with patch("console.live.reference", return_value=(GRID, [])):
            self.live = Live("127.0.0.1", "mock", "127.0.0.1", clock=lambda: 1.0)
        self.r = self.live.renderer
        self.r.source = "team"
        self.r.load_map(dict(mode="race", seed=START_POSE))
        self.frame = dict(
            scan=dict(mount=[0, 0, 0], seq=3, mm=[800]),
            odom=[0, 0, 0],
            v=0.0,
            w=0.0,
            scan_age=0.01,
            odom_age=0.01,
            grid=GRID,
            planner=True,
            teb=True,
            global_planner=True,
            costmap=True,
            calibrated=True,
            exclusive=True,
            mapped=START_POSE,
            conflict=False,
            bridge=True,
        )
        self.feed()

    def feed(self, **flags):
        meta = dict(
            id=self.r.selected["id"],
            mode="race",
            state="matched",
            purpose="prepare",
            verified=True,
            running=True,
            matchAge=0.03,
            command=0,
            attempt=1,
            pose=START_POSE,
        )
        self.r.picture = Picture(
            1, b"a", 1.0, "team", "map", 88, 0.95, dict(meta, **flags)
        )
        self.live.accept(self.frame, 1.0)

    def command(self, action, **data):
        return self.live.command(
            dict(action=action, revision=self.live.revision, **data)
        )

    def test_replay_cannot_restart_after_renderer_crash(self):
        for resume in (False, True):
            self.r.sent = None
            raw = BytesIO()
            self.r.send_local(raw, "team")
            packet = raw.getvalue()
            kind, n = struct.unpack(">cI", packet[:5])
            self.assertEqual(kind, b"L")
            self.assertEqual(len(packet), n + 5)
            self.assertEqual(json.loads(packet[5:]).get("resume", False), resume)

    def test_saturated_pan_queue_does_not_block_cancellation(self):
        for _ in range(self.r.actions.maxsize):
            self.r.actions.put_nowait(("team", b"V", b"home 0 0"))
        self.command("relocate_stop")
        self.assertEqual(json.loads(self.r.lifecycle.get_nowait()[2])["action"], "stop")

    def test_done_is_dead_reckoning_only(self):
        self.feed(state="done", running=False, purpose="once")
        self.assertEqual(self.live.location["source"], "DR")
        self.feed(state="cancelled", running=False, purpose="once")
        self.r.picture = self.r.picture._replace(beams=0, scanned=None)
        self.live.accept(dict(self.frame, scan=None, scan_age=99.0), 1.0)
        self.assertEqual(self.live.location["source"], "DR")
        self.feed(state="cancelled", running=False, purpose="once", verified=False)
        self.assertIsNone(self.live.location["pose"])

    @patch.object(course, "CALIBRATED", True)
    def test_launch_refuses_unverified_or_old_match(self):
        self.live.task.begin()
        for flags in (
            dict(state="done"),
            dict(verified=False),
            dict(attempt=None),
            dict(running=False),
            dict(matchAge=1),
            dict(purpose="once"),
            dict(command=-1),
        ):
            self.feed(**flags)
            self.live.task.launch(self.live, 1.0)
            self.assertEqual(self.live.task.status["state"], "BLOCKED")
            self.assertIsNone(self.live.task.key)
        self.command("relocate_stop")
        self.live.task.launch(self.live, 1.0)
        self.assertIsNone(self.live.task.key)

    def test_blocked_launch_stops_matching(self):
        self.live.task.begin()
        result = self.command("task_launch", confirm=True)
        self.assertEqual(result["task"]["state"], "BLOCKED")
        self.assertEqual(json.loads(self.r.lifecycle.get_nowait()[2])["action"], "stop")
