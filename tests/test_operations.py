"""Offline integration checks. No subprocess, ROS publisher or physical camera."""

import json
import tempfile
from math import pi
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch

from competition import check_map, course
from competition.observer import reference
from competition.register import transform
from console import maps, survey
from console.live import Live
from console.recording import Recorder
from console.renderer import Picture
from console.rviz.survey import snapshot
from telemetry import camera
from telemetry.handover import speeds
from telemetry.navigation import GRID, Run, rear_clear
from telemetry.view import Manual

START = maps.START_POSE


def frame(**extra):
    data = dict(
        scan=dict(
            mm=[800] * 360, angle=-pi, step=pi / 180, mount=[0.0, 0.0, 0.0], seq=3
        ),
        scan_age=0.04,
        odom_age=0.04,
        odom=[0, 0, 0],
        v=0.0,
        w=0.0,
        pose_age=0.1,
        conflict=False,
        bridge=True,
        connected=False,
        method="TF",
        mapped=START,
        grid=GRID,
        calibrated=True,
        planner=True,
        teb=True,
        global_planner=True,
        costmap=True,
        exclusive=True,
    )
    return dict(data, **extra)


class Operations(TestCase):
    def setUp(self):
        self.now = 1.0
        with patch("console.live.reference", return_value=(GRID, [])):
            self.live = Live("127.0.0.1", "mock", "127.0.0.1", clock=lambda: self.now)
        self.live.renderer.source = "team"
        self.feed()

    def feed(self, **changes):
        r = self.live.renderer
        meta = dict(
            id=r.selected["id"],
            mode=r.selected["mode"],
            state="matched",
            running=True,
            purpose="tracking" if self.live.task.key else "prepare",
            verified=True,
            matchAge=0.04,
            command=r.command,
            pose=START,
            attempt=1,
        )
        r.picture = Picture(
            1, b"sample", self.now, "team", "map", 30, self.now - 0.04, meta
        )
        self.live.accept(frame(**changes), self.now)

    def call(self, action, **kwargs):
        return self.live.command(
            dict(action=action, revision=self.live.revision, **kwargs)
        )

    def begin(self):
        with patch(
            "console.live.maps.selection", return_value=dict(mode="race", seed=START)
        ):
            self.assertTrue(self.call("task_start")["task"]["preparing"])
        self.feed()

    def test_no_deferred_start(self):
        self.begin()
        self.feed(planner=False)
        with self.assertRaises(ValueError):
            self.call("task_launch")
        status = self.call("task_launch", confirm=True)["task"]
        self.assertEqual(status["state"], "BLOCKED")
        self.assertIn("move_base", status["detail"])
        with patch.object(course, "CALIBRATED", True):
            self.feed()
            self.assertNotIn("mission", self.live.control(self.now))
            self.call("stop")
            self.assertFalse(self.call("watch")["task"]["active"])
            self.assertIn("token", self.call("arm", confirm="team"))

    @patch.object(course, "CALIBRATED", True)
    def test_manual_cannot_overlap_automation(self):
        self.begin()
        self.call("task_launch", confirm=True)
        self.assertNotIn("mission", self.live.control(self.now))
        self.feed()
        req = self.live.control(self.now)["mission"]
        self.assertTrue(req["launch"])
        self.live.task.sent = True
        self.feed(mission=dict(id=req["id"], state="NAVIGATING", index=0))
        self.assertFalse(self.live.control(self.now)["mission"]["launch"])
        self.call("stop")
        self.assertNotIn("mission", self.live.control(self.now))
        with self.assertRaises(ValueError):
            self.call("arm", confirm="team")
        self.feed(mission=dict(id=req["id"], state="ABORTED"))
        self.assertIn("token", self.call("arm", confirm="team"))

    @patch.object(course, "CALIBRATED", True)
    def test_cancel_before_first_request(self):
        self.begin()
        self.call("task_launch", confirm=True)
        self.call("stop")
        self.assertFalse(self.live.task.active)
        self.assertNotIn("mission", self.live.control(self.now))

    def test_prepare_and_blocked_keep_manual_authority(self):
        token = self.call("arm", confirm="team")["token"]
        self.feed(connected=True)
        with patch("console.live.maps.selection", return_value=dict(mode="race")):
            state = self.call("task_start", token=token)
        self.assertTrue(state["armed"])
        self.assertEqual(state["mode"], "manual")
        self.feed(connected=True, planner=False)
        with self.assertRaises(ValueError):
            self.call("task_launch", confirm=True)
        blocked = self.call("task_launch", confirm=True, token=token)
        self.assertEqual(blocked["task"]["state"], "BLOCKED")
        self.assertNotIn("owner", blocked)
        self.assertTrue(blocked["armed"])
        self.call("drive", token=token, n=1, key="w", frame=self.live.count)
        self.assertEqual(self.live.control(self.now)["key"], "w")
        self.call("disarm", token=token)
        self.assertTrue(self.live.task.preparing)
        with self.assertRaises(ValueError):
            self.call("task_launch", confirm=True, token=token)
        self.assertIn("token", self.call("arm", confirm="team"))

    @patch.object(course, "CALIBRATED", True)
    def test_one_owner_until_vehicle_ack_and_same_map_after_stop(self):
        self.begin()
        token = self.call("arm", confirm="team")["token"]
        self.feed(connected=True)
        self.call("drive", token=token, n=1, key="w", frame=self.live.count)
        with self.assertRaises(ValueError):
            self.call("task_launch", confirm=True, token=token)
        self.call("drive", token=token, n=2, key="", frame=self.live.count)
        result = self.call("task_launch", confirm=True, token=token)
        self.assertEqual((result["mode"], result["armed"]), ("auto", False))
        owner = result["owner"]
        self.assertNotEqual(owner, self.live.task.key)
        tracking = json.loads(self.live.renderer.lifecycle.get_nowait()[2])
        self.assertEqual((tracking["action"], tracking["attempt"]), ("track", 1))
        self.assertNotIn("mission", self.live.control(self.now))
        self.feed()
        request = self.live.control(self.now)["mission"]
        self.live.task.sent = True
        self.assertNotIn("owner", self.call("watch"))
        self.assertTrue(self.call("watch", owner=owner)["autoOwned"])
        self.call("disarm", token=token)
        self.assertEqual(self.live.task.mode, "auto")
        for _ in range(5):
            self.now += 0.19
            self.feed(mission=dict(id=request["id"], state="NAVIGATING"))
            view = self.call("watch", owner=request["id"])
            self.assertFalse(view["autoOwned"])
        self.assertEqual(view["mode"], "stopping")
        self.assertNotIn("mission", self.live.control(self.now))
        self.assertFalse(self.call("watch", owner=owner)["autoOwned"])
        self.feed(mission=dict(id=request["id"], state="ABORTED"))
        self.assertEqual(self.live.task.mode, "manual")
        self.assertEqual(result["map"]["id"], self.call("watch")["map"]["id"])
        self.assertIn("token", self.call("arm", confirm="team"))

    @patch.object(course, "CALIBRATED", True)
    def test_tracking_must_ack_and_recheck_scan_before_launch(self):
        self.begin()
        self.call("task_launch", confirm=True)
        self.feed(scan_age=1.2)
        self.assertNotIn("mission", self.live.control(self.now))
        self.assertEqual(self.live.task.mode, "manual")
        self.assertEqual(self.live.task.status["state"], "BLOCKED")
        self.feed()
        self.assertNotIn("mission", self.live.control(self.now))

    def test_stale_arm_and_launch_after_stop(self):
        self.begin()
        revision = self.live.revision
        self.call("stop")
        for action, confirm in (("arm", "team"), ("task_launch", True)):
            with self.assertRaises(ValueError):
                self.live.command(
                    dict(action=action, confirm=confirm, revision=revision)
                )

    def test_unconfirmed_stop_needs_measured_rest_and_review_for_same_run(self):
        pending = dict(unconfirmed="first", can_ack_stop=False, conflict=True)
        self.feed(**pending)
        self.assertEqual(self.call("watch")["mode"], "unconfirmed")
        with self.assertRaises(ValueError):
            self.call("arm", confirm="team", ackStop=True)
        pending.update(can_ack_stop=True)
        for _ in range(4):
            self.now += 0.11
            self.feed(**pending)
        with self.assertRaises(ValueError):
            self.call("arm", confirm="team")
        token = self.call("arm", confirm="team", ackStop=True)["token"]
        self.live.accept(frame(**pending), self.now, current_session=False)
        packet = self.live.control(self.now)
        self.assertEqual(packet, dict(manual=True, key="", ackStop="first"))
        self.feed(connected=True)
        self.assertNotIn("ackStop", self.live.control(self.now))
        self.assertTrue(self.call("watch", token=token)["owned"])
        self.feed(**dict(pending, unconfirmed="second"))
        self.assertFalse(self.live.token)
        self.assertEqual(self.live.task.mode, "unconfirmed")

    def test_car_double_checks_calibration(self):
        planner = Mock()
        req = dict(id="1", launch=True, bay="A")
        run = Run(planner)
        self.assertEqual(run.step(req, frame(), 0.0, True)["state"], "FAILED")
        planner.assert_not_called()

    @patch.object(course, "CALIBRATED", True)
    def test_vehicle_runs_fsm_and_cancels_own_goal(self):
        planner = Mock()
        planner.nav.result.return_value = "CANCELLED"
        req = dict(id="123", launch=True, bay="B")
        run = Run(lambda: planner)
        with patch("telemetry.navigation.time.monotonic", return_value=10.0) as clock:
            status = run.step(req, frame(), 0.0, True)
            self.assertEqual(status["state"], "NAVIGATING")
            planner.nav.send.assert_called_once_with(course.course("B")[0])
            clock.return_value = 10.6
            run.watchdog()
            planner.nav.cancel.assert_called_once_with()
            run.step(None, frame(), 0.0, True)
            clock.return_value = 10.8
            run.step(None, frame(), 0.0, True)
            clock.return_value = 11.0
            self.assertEqual(run.step(None, frame(), 0.0, True)["state"], "ABORTED")
            planner.close.assert_called_once()
            run.step(req, frame(), 0.0, True)
            planner.nav.send.assert_called_once()

    def test_rear_requires_visibility(self):
        scan = frame()["scan"]
        self.assertTrue(rear_clear(scan))
        scan["mm"][0] = 280
        self.assertFalse(rear_clear(scan))
        scan["mm"] = [0] * 360
        self.assertFalse(rear_clear(scan))

    def test_speeds_end_to_end(self):
        for bad in [(0.21, 0.2), (0.05, 0.8), (True, 0.2), (0.11, float("nan"))]:
            with self.assertRaises(ValueError):
                speeds(*bad)
        token = self.call("arm", confirm="team")["token"]
        self.feed(connected=True)
        params = dict(
            token=token, n=1, key="sa", frame=self.live.count, linear=0.14, angular=0.32
        )
        self.call("drive", **params)
        d = self.live.control(self.now)
        publish = Mock()
        Manual(publish).update(d["key"], d["manual"], d["linear"], d["angular"])
        publish.assert_called_once_with(-0.14, -0.32)
        with self.assertRaises(ValueError):
            self.call("drive", **dict(params, n=2, angular=1.0))
        self.assertIsNone(self.live.token)

    def test_survey_does_not_replace_live_map_or_leak_into_task(self):
        result = self.call("survey_start")
        self.assertEqual(result["map"]["mode"], "mapping")
        with self.assertRaises(ValueError):
            self.call("map", mode="live")
        with self.assertRaises(ValueError):
            self.call("survey_stop")
        self.feed()
        self.assertIn("token", self.call("arm", confirm="team"))
        self.call("stop")
        self.assertEqual(self.call("survey_cancel")["map"]["mode"], "live")

    @skipUnless((check_map.MAP_DIR / "map.yaml").exists(), "本机期末图")
    def test_registration_and_ros_digest(self):
        self.assertEqual(reference()[0], GRID)
        p = transform([1, 2, 0], [-2, 3, pi / 2])
        self.assertAlmostEqual(p.x, -4.0)
        self.assertAlmostEqual(p.y, 4.0)
        self.assertFalse(course.CALIBRATED)


class Storage(TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_map_roundtrip_and_time_names(self):
        config = survey.begin()
        p = Obj(x=-10, y=-9)
        grid = Obj(
            info=Obj(width=3, height=2, origin=Obj(position=p), resolution=0.05),
            data=[100, 0, -1, -1, 0, 100],
        )
        path = self.root / ("." + config["session"] + ".grid")
        snapshot(path, grid)
        bad = Obj(info=grid.info, data=[-1] * 6)
        with self.assertRaises(ValueError):
            snapshot(path, bad)
        saved = survey.finish(config, None, self.root)
        self.assertRegex(saved["name"], r"^\d{8}_\d{6}__\d{8}_\d{6}_[0-9a-f]{8}$")
        folder = self.root / saved["name"]
        pgm = (folder / "map.pgm").read_bytes()
        self.assertEqual(pgm[-6:], bytes([205, 254, 0, 0, 254, 205]))
        self.assertEqual(
            maps.read_grid((folder / "map.yaml").read_text(), pgm), saved["grid"]
        )

    def test_car_rejects_early_transfer(self):
        with patch.object(camera, "ROOT", self.root):
            key = "20261226_100000_abcdef01"
            folder = camera.session(key)
            folder.mkdir()
            (folder / "state.json").write_text(json.dumps(dict(state="ready")))
            with self.assertRaises(ValueError):
                camera.command("fetch", key, "shared")

    def test_camera_transfer_requires_stop_and_verified_bytes(self):
        clip = self.root / "sample"
        clip.write_bytes(b"synthetic")
        calls = []

        def mock(action, output=None):
            calls.append(action)
            if output is not None:
                output.write(clip.read_bytes())
                return
            return dict(
                state="ready" if action == "stop" else "recording",
                started=1,
                ended=2,
                size=clip.stat().st_size,
                sha256=camera.digest(clip),
            )

        rec = Recorder("127.0.0.1", "mock", self.root)
        rec.remote = mock
        for action in ["start", "status", "stop"]:
            rec.command(action, "shared")
            rec.worker.join(2)
            if action != "stop":
                self.assertNotIn("fetch", calls)
                self.assertEqual(rec.status()["state"], "recording")
        self.assertEqual(calls, ["start", "status", "stop", "fetch"])
        self.assertEqual(rec.status()["state"], "saved")
        self.assertEqual(
            (self.root / rec.status()["file"]).read_bytes(), clip.read_bytes()
        )

    def test_partial_download_never_replaces_completed_file(self):
        rec = Recorder("127.0.0.1", "mock", self.root)
        rec.data = dict(key="20261226_100000_abcdef01", profile="team", stopped=True)
        rec.remote = lambda action, target: target.write(b"incomplete")
        with self.assertRaises(ValueError):
            rec.download(dict(started=1, ended=5, size=10, sha256="bad"))
        self.assertEqual(list(self.root.glob("*.mp4")), [])
