"""No ROS master, serial devices or real motion. Verify the vehicle socket and AMCL boundary."""

import json
from pathlib import Path
import socket
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from telemetry.navigation import Run
from telemetry.onboard import IDLE, OBSERVE, STOP, Server, Handler, Station, operation
from telemetry.relocalize import Relocation
from telemetry.runtime import VehicleLoop
from telemetry.view import Controller
from test_vehicle_runtime import observations


class Onboard(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.run = Run(Mock())
        self.reader = Obj(run=self.run, shared=None, travel=0)
        self.c = Controller(self.reader, True, Mock(), lambda: Obj(linear=Obj(), angular=Obj()))
        self.c.sample = lambda refresh: observations()
        self.loop = VehicleLoop(self.c, autonomous=True)
        self.location = Mock()
        self.location.status.return_value = dict(state="IDLE")
        self.location.launch_issue.return_value = "未定位"
        self.station = Station(self.loop, self.location, self.directory)
        self.loop.start()
        self.addCleanup(self.loop.close)

    def test_socket_observe_reconnect_and_manual_release(self):
        path = str(self.directory / "test.sock")
        server = Server(path, Handler)
        self.addCleanup(server.server_close)
        threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True).start()
        self.addCleanup(server.shutdown)

        def connect():
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            sock.settimeout(0.8)
            sock.connect(path)
            self.addCleanup(sock.close)
            return sock

        def send(sock, cmd):
            sock.sendall(json.dumps(cmd).encode() + b"\n")
            return json.loads(sock.recv(65536))

        waiting = connect()
        self.assertEqual(send(waiting, IDLE)["service"], "waiting")
        server.station = self.station
        a, b = connect(), connect()
        self.assertTrue(send(a, IDLE)["autonomous"])
        self.assertTrue(send(a, dict(manual=True, key=""))["connected"])
        self.assertTrue(send(a, dict(manual=True, key="w"))["driving"])
        self.assertTrue(send(b, IDLE)["conflict"])
        self.assertTrue(self.c.drive.active)
        # A slow display request holds neither the station lock nor the
        # control mailbox. Its socket cannot subsequently submit commands.
        entered, resume = threading.Event(), threading.Event()
        self.addCleanup(resume.set)
        def display(*, manual):
            entered.set()
            resume.wait(.8)
            return observations()
        self.reader.snapshot = display
        viewer = connect()
        viewer.sendall(json.dumps(OBSERVE).encode() + b"\n")
        self.assertTrue(entered.wait(.3))
        self.assertTrue(send(a, dict(manual=True, key="w"))["driving"])
        deadline = self.station.until
        resume.set()
        observed = json.loads(viewer.recv(65536))
        self.assertTrue(observed["displayOnly"] and observed["scan"])
        self.assertFalse(observed["bridge"])
        self.assertEqual(self.station.until, deadline)
        viewer.sendall(json.dumps(STOP).encode() + b"\n")
        self.assertEqual(viewer.recv(1024), b"")
        self.assertTrue(self.c.drive.active)
        a.close()
        until = time.monotonic() + 0.5
        while self.c.drive.active and time.monotonic() < until:
            time.sleep(0.01)
        self.assertFalse(self.c.drive.active)
        self.assertFalse(send(b, dict(manual=True, key="w"))["driving"])
        self.assertFalse(send(b, STOP)["driving"])

    def test_unexpected_restart_requires_stop_review(self):
        self.station.remember("old")
        restored = Station(self.loop, self.location, self.directory)
        restored.reconcile()
        self.assertEqual(self.run.status["id"], "old")
        self.assertTrue(self.run.unconfirmed)
        self.assertTrue(restored.mark.exists())
        self.assertIn("old", self.loop.seen)

    def test_trial_outlives_ssh_and_new_session_can_intervene(self):
        self.location.launch_issue.return_value = ""
        self.c.sample = lambda refresh: dict(observations(), trial=True, route="team")
        self.run.prepare_trial = lambda: True
        nav = self.run.factory.return_value.nav
        nav.result.return_value = "ACTIVE"
        sender, reconnected = object(), object()

        def send(session, cmd, previous=None):
            now = time.monotonic()
            return self.station.exchange(session, cmd, now, now if previous is None else previous)

        start = dict(IDLE, mission=dict(id="lap", bay="B", trial=True, launch=True))
        self.assertTrue(send(sender, IDLE)["residentTrial"])
        self.assertEqual(send(sender, start)["mission"]["state"], "STARTING")
        self.station.disconnect(sender)
        # No SSH or browser packet across the former 800 ms lease boundary.
        until = time.monotonic() + 1.8
        while self.run.status.get("elapsed", 0) < 1 and self.run.busy and time.monotonic() < until:
            time.sleep(.02)
        self.assertGreaterEqual(self.run.status.get("elapsed", 0), 1, self.run.status)
        self.assertTrue(self.loop.authorized("lap"))
        self.assertTrue(self.station.mark.exists())
        nav.cancel.assert_not_called()
        confirm = dict(IDLE, trial_continue=1, run_id="lap")
        with patch.object(self.run, "continue_trial", wraps=self.run.continue_trial) as check:
            self.assertIn("过期", send(reconnected, confirm, -float("inf"))["intervention"])
            self.assertEqual(send(reconnected, IDLE)["mission"]["state"], "NAVIGATING")
            self.assertIn("拒绝", send(reconnected, dict(confirm, run_id="old"))["intervention"])
            check.assert_not_called()
            # A reconnect reaches the on-board checkpoint check. No early advance.
            self.assertIn("拒绝", send(reconnected, confirm)["intervention"])
            check.assert_called_once_with("lap", 1)
        nav.send.assert_called_once()
        send(reconnected, STOP)
        self.assertFalse(self.loop.authorized("lap"))
        nav.cancel.assert_called_once()

    def test_obstacle_after_disconnect_waits_for_explicit_same_leg_resume(self):
        self.location.launch_issue.return_value = ""
        self.run.prepare_trial = lambda: True
        nav = self.run.factory.return_value.nav
        nav.result.return_value = "ACTIVE"
        source = dict(front_obstacle=False, front_clear=True)

        def sample(refresh):
            f = dict(observations(), trial=True, route="team", **source)
            f["scan"]["seq"] = time.monotonic_ns()
            return f

        def send(session, cmd):
            now = time.monotonic()
            return self.station.exchange(session, cmd, now, now)

        def wait_state(state, ready=False):
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                s = self.run.status.copy()
                if s.get("state") == state and (not ready or not s.get("confirmation_issue")):
                    return s
                time.sleep(.02)
            self.fail(str(self.run.status))

        self.c.sample = sample
        owner, observer = object(), object()
        send(owner, dict(IDLE, mission=dict(id="lap", bay="A", trial=True, launch=True)))
        wait_state("NAVIGATING")
        self.station.disconnect(owner)
        source.update(front_obstacle=True, front_clear=False)
        held = wait_state("OBSTACLE_HOLD")
        cmd = dict(IDLE, trial_continue=0, run_id="lap", hold_id=held["hold_id"])
        self.assertIn("拒绝", send(observer, cmd)["intervention"])
        nav.result.return_value = "CANCELLED"
        source.update(front_obstacle=False, front_clear=True)
        wait_state("OBSTACLE_HOLD", ready=True)
        self.assertTrue(self.station.mark.exists())
        nav.send.assert_called_once()
        nav.cancel.assert_called_once()
        nav.result.return_value = "ACTIVE"
        self.assertIn("已接受", send(observer, cmd)["intervention"])
        self.assertEqual(wait_state("NAVIGATING")["index"], 0)
        self.assertEqual(nav.send.call_count, 2)
        self.assertIn("拒绝", send(observer, cmd)["intervention"])
        send(observer, STOP)

    def test_only_start_session_can_maintain_a_verified_fix(self):
        owner, other = object(), object()
        loc = self.location
        loc.generation = 0
        def begin(purpose):
            if not loc.generation:
                loc.generation += 1
                return "已请求车端重定位"
            return "拒绝重复定位"
        loc.begin.side_effect = begin
        self.c.sample = lambda refresh: dict(observations(), trial=True)
        self.reader.snapshot = lambda manual: observations()
        def send(session, cmd):
            now = time.monotonic()
            return self.station.exchange(session, cmd, now, now)
        start = dict(IDLE, relocate=True)
        send(owner, start)
        send(owner, IDLE)
        loc.keep_ready.assert_not_called()
        loc.launch_issue.return_value = ""
        loc.status.return_value = dict(state="READY", purpose="start", trial=True)
        send(other, start)
        send(other, IDLE)
        send(owner, OBSERVE)
        loc.keep_ready.assert_not_called()
        frame = send(owner, IDLE)
        loc.keep_ready.assert_called_once_with(frame)
        self.station.disconnect(owner)
        send(owner, IDLE)
        send(other, IDLE)
        loc.keep_ready.assert_called_once()

    def test_reject_malformed_stale_or_unlocalized_launch(self):
        for cmd in [dict(IDLE, mission={"id": "x"}), dict(STOP, mission={}),
                    dict(OBSERVE, interrupt=True), dict(OBSERVE, observe=1),
                    dict(manual=True, key="w", linear=10), dict(IDLE, relocate=1),
                    dict(IDLE, goal=[1, 2]), dict(IDLE, change_bay="C", run_id="x")]:
            with self.assertRaises(ValueError):
                operation(cmd)
        now = time.monotonic()
        start = dict(IDLE, mission=dict(id="new", launch=True, bay="A"))
        self.assertIn("过期", self.station.exchange(1, start, now, now - 1)["intervention"])
        with patch.object(course, "CALIBRATED", True):
            f = self.station.exchange(1, start, now, now)
            self.assertIn("未定位", f["preflight"])
            self.assertIn("拒绝", f["intervention"])
            self.assertFalse(self.run.busy)
            self.run.factory.assert_not_called()

    def test_relocation_targets_the_confirmed_run_only(self):
        cmd = dict(IDLE, relocate="current")
        now = time.monotonic()
        with patch.object(self.station, "loop") as loop:
            loop.run.busy, loop.run.key, loop.run.unconfirmed = True, "new", False
            loop.exchange.return_value = observations()
            for stale in (cmd, dict(cmd, run_id=None), dict(cmd, run_id="old")):
                result = self.station.exchange(1, stale, now, now)
                self.assertIn("任务已变化", result["intervention"])
                loop.exchange.assert_called_with(IDLE)
                self.location.begin.assert_not_called()
            self.station.exchange(1, dict(cmd, run_id="new"), now, now)
            loop.exchange.assert_called_with(STOP, now)
            self.location.begin.assert_called_once_with("current")

    def test_location_three_distinct_scans_and_finite_confirmation(self):
        data = observations()
        data.update(amcl_age=0, localization_issue="")
        reader = self.reader
        reader.planner_idle = True
        reader.snapshot = lambda: data
        reader.last_status = 0
        clock = [0.0]
        amcl, matcher = Mock(), Mock()
        matcher.score.return_value = 0.9
        loc = Relocation(reader, amcl, matcher, lambda: clock[0])
        loc.deadline = 12
        loc.result = dict(state="WAITING", purpose="start")
        self.assertEqual(loc.status()["remaining"], 12)
        self.assertNotIn("remaining", loc.result)
        amcl.seed.side_effect = lambda pose, commit: commit(lambda: 0.25)

        def wait(dt):
            clock[0] += dt
            reader.last_status = clock[0]
            stamp = clock[0]
            header = Obj(stamp=Obj(to_sec=lambda: stamp))
            reader.amcl = (header, stamp, data["mapped"])
            reader.last_scan = (header, stamp)
            data["scan"]["seq"] = round(stamp * 100)

        def check_ready(dt):
            if loc.result["state"] == "READY":
                self.assertEqual(loc.status()["remaining"], 15)
                self.assertFalse(loc.launch_issue(data))
                self.assertEqual(loc.result["matches"], 3)
                clock[0] += 16
            else:
                wait(dt)

        with patch("telemetry.relocalize.time.sleep", check_ready):
            loc._match(0, "start")
        self.assertEqual(loc.status()["state"], "FAILED")
        self.assertNotIn("remaining", loc.status())
        self.assertEqual(amcl.update.call_count, 3)
        self.assertTrue(loc.launch_issue(data))

    def test_current_does_not_seed_start_and_cancel_blocks_late_publish(self):
        data = observations()
        data["mapped"] = [0.4, 1.3, 0.9]
        self.reader.planner_idle = True
        self.reader.snapshot = lambda: data
        self.reader.last_status = 0
        clock = [0.0]
        amcl = Mock()
        loc = Relocation(self.reader, amcl, Mock(), lambda: clock[0])
        loc.deadline = 12
        loc.result = dict(state="WAITING", purpose="current")
        publish = Mock()

        def cancel_before_publish(pose, commit):
            self.assertEqual(pose, data["mapped"])
            loc.cancel()
            return commit(publish)

        amcl.seed.side_effect = cancel_before_publish
        with patch("telemetry.relocalize.time.sleep", lambda t: clock.__setitem__(0, clock[0]+t)):
            loc._work(0, "current")
        amcl.seed.assert_called_once()
        publish.assert_not_called()
        self.assertEqual(loc.status()["state"], "FAILED")
