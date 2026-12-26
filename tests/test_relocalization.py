"""Bounded local localization, with neither ROS nor a running vehicle."""

import json
import signal
import struct
import subprocess
from io import BytesIO
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from console.live import Live
from console.maps import START_POSE
from console.renderer import Picture
from console.rviz.amcl import Matcher, SLAM_PARAMS
from telemetry.navigation import GRID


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
