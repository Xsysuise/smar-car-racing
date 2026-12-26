"""Resident scheduler with an in-memory action server and moving sensor freshness."""

import math
import os
import tempfile
from pathlib import Path
import threading
import time
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from telemetry.navigation import GRID, Run
from telemetry.runtime import VehicleLoop
from telemetry.view import Controller, open_ros


IDLE = dict(manual=False, key="")


def launch(key="n1", bay="A"):
    return dict(IDLE, mission=dict(id=key, bay=bay, launch=True))


def wait_until(condition, timeout=1.2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.01)
    return False


class AutonomousLoop(TestCase):
    def setUp(self):
        calibration = patch.object(course, "CALIBRATED", True)
        calibration.start()
        self.addCleanup(calibration.stop)
        self.planner = Mock()
        self.planner.nav.result.return_value = "ACTIVE"
        self.planner.nav.cancel.side_effect = self.cancel
        self.run = Run(lambda: self.planner)
        self.reader = Obj(run=self.run, shared=None, travel=0.0,
                          conflict_until=0, last_web=-math.inf, planner_idle=True)
        self.pub = Mock()
        self.controls = Controller(
            self.reader, True, lambda *args, **kw: self.pub,
            lambda: Obj(linear=Obj(), angular=Obj()),
        )
        self.frame = dict(
            grid=GRID, odom=[0, 0, 0], v=0.0, w=0.0, odom_age=0.01,
            scan_age=0.02, pose_age=0.02, calibrated=True, costmap=True,
            mapped=[course.START.x, course.START.y, course.START.yaw],
            scan=dict(mount=[0, 0, 0], angle=-math.pi, step=math.pi/180, mm=[900]*360),
            bridge=True, planner=True, global_planner=True, teb=True, route="team",
            exclusive=True, conflict=False, front_clear=True, rear_clear=True,
        )
        self.controls.sample = self.sample
        self.loop = VehicleLoop(self.controls, autonomous=True)
        self.loop.start()
        self.addCleanup(self.loop.close)

    def sample(self, refresh):
        self.reader.last_status = time.monotonic()
        self.controls.assessment = (self.reader.last_status, self.frame.copy())
        return self.frame.copy()

    def cancel(self):
        self.planner.nav.result.return_value = "CANCELLED"

    def begin(self):
        result = self.loop.exchange(launch())
        self.assertEqual(result["mission"]["state"], "STARTING")
        self.assertTrue(wait_until(lambda: self.run.status.get("state") == "NAVIGATING"))

    def test_launch_once_then_progress_without_ssh_and_stop_on_sensor_loss(self):
        self.begin()
        self.assertEqual(self.loop.exchange(IDLE)["mission"]["bay"], "A")
        self.assertTrue(wait_until(lambda: self.run.status.get("elapsed", 0) >= 0.6))
        self.assertTrue(self.planner.nav.permitted())
        for cmd in (IDLE, {}, launch(), launch("other")):
            self.assertEqual(self.loop.exchange(cmd)["mission"]["id"], "n1")
        self.planner.nav.send.assert_called_once()
        self.frame["conflict"] = True
        self.assertTrue(wait_until(lambda: self.run.status["state"] == "STOPPING"))
        self.planner.nav.cancel.assert_called_once()
        self.assertFalse(self.planner.nav.permitted())

    def test_invalid_stale_or_replayed_packet_never_starts(self):
        for cmd in ({}, dict(IDLE, mission={}), dict(launch(), manual=True),
                    dict(launch(), interrupt=True), dict(launch(), key="w"),
                    dict(IDLE, mission=dict(id="a", bay="B", launch=1))):
            self.loop.exchange(cmd)
        old = self.loop.exchange(launch("old"), time.monotonic() - 0.4)
        self.assertIn("拒绝", old["intervention"])
        self.assertIn("重复", self.loop.exchange(launch("old"))["intervention"])
        with patch.object(course, "CALIBRATED", False):
            self.assertEqual(self.loop.exchange(launch())["mission"]["state"], "FAILED")
            self.assertEqual(self.loop.exchange(launch("new"))["mission"]["state"], "FAILED")
        self.assertIn("重复", self.loop.exchange(launch())["intervention"])
        self.planner.nav.send.assert_not_called()

    def test_change_bay_preserves_current_target_until_first_difference(self):
        self.begin()
        m = self.run.mission
        leg, deadline = m.leg, m.deadline
        for bay, key in (("Z", "n1"), ("B", "other")):
            frame = self.loop.exchange(dict(IDLE, change_bay=bay, run_id=key))
            self.assertIn("拒绝", frame["intervention"])
        frame = self.loop.exchange(dict(IDLE, change_bay="B", run_id="n1"))
        self.assertEqual(frame["mission"]["bay"], "B")
        self.assertEqual(m.bay, "B")
        self.assertIs(m.leg, leg)
        self.assertEqual(m.deadline, deadline)
        self.assertEqual(m.legs, course.course("B"))
        self.planner.nav.send.assert_called_once()
        with self.run.lock:
            m.index = next(i for i, leg in enumerate(m.legs) if leg.key == "align")
            changed, reason = self.run.change_bay("n1", "A")
            self.assertFalse(changed)
            self.assertIn("分叉", reason)
            self.assertEqual(m.bay, "B")

    def test_dwell_changes_only_future_stops_and_survives_bay_change(self):
        self.begin()
        m = self.run.mission
        before, current, deadline, started = m.legs, m.leg, m.deadline, m.started
        for leg, seconds in (("unload", 7), ("park", 10)):
            f = self.loop.exchange(dict(IDLE, run_id="n1", change_dwell=dict(leg=leg, seconds=seconds)))
            self.assertIn("已将", f["intervention"])
        self.assertEqual(f["mission"]["dwell"], {"unload": 7, "park": 10})
        self.assertIs(m.leg, current)
        self.assertEqual((m.deadline, m.started), (deadline, started))
        self.assertEqual([(l.key, l.speed, l.timeout) for l in before],
                         [(l.key, l.speed, l.timeout) for l in m.legs])
        self.planner.nav.send.assert_called_once()
        with self.run.lock:
            m.index = next(i for i, leg in enumerate(m.legs) if leg.key == "unload")
            self.assertIn("拒绝", self.run.change_dwell("n1", dict(leg="unload", seconds=4)))
            self.assertTrue(self.run.change_bay("n1", "B")[0])
            self.assertEqual(m.leg.dwell, 7)
            self.assertEqual(next(l.dwell for l in m.legs if l.key == "park"), 10)
            m.index = 0
        self.loop.exchange(dict(IDLE, interrupt=True))
        self.assertTrue(wait_until(lambda: self.run.status["state"] == "ABORTED"))
        self.assertEqual(self.loop.exchange(launch("next"))["mission"]["dwell"],
                         {"unload": 2, "park": 2})

    def test_reject_invalid_dwell_and_stale_commands(self):
        self.begin()
        cmd = dict(IDLE, run_id="n1", change_dwell=dict(leg="park", seconds=3))
        for invalid in [dict(cmd, run_id="other"), dict(cmd, change_bay="B"),
                        dict(cmd, change_dwell=dict(leg="load", seconds=5))] + [
            dict(cmd, change_dwell=dict(leg="park", seconds=n)) for n in (1, 11, True, 3.0)
        ]:
            self.assertIn("拒绝", self.loop.exchange(invalid)["intervention"])
        f = self.loop.exchange(cmd, time.monotonic() - 1)
        self.assertIn("拒绝", f["intervention"])
        self.assertEqual(f["mission"]["dwell"], {"unload": 2, "park": 2})

    def test_manual_requests_cancel_then_require_settled_release(self):
        self.begin()
        held = dict(manual=True, key="w")
        self.assertFalse(self.loop.exchange(held)["driving"])
        self.assertTrue(wait_until(lambda: self.run.status["state"] == "ABORTED"))
        self.assertFalse(self.loop.exchange(held)["driving"])
        self.assertFalse(self.loop.exchange(dict(manual=True, key=""))["driving"])
        self.assertTrue(self.loop.exchange(held)["driving"])
        self.assertTrue(wait_until(lambda: not self.controls.drive.active, timeout=0.6))
        self.assertEqual(self.pub.publish.call_args[0][0].linear.x, 0)

    def test_cancel_exception_blocks_manual_and_relaunch(self):
        self.begin()
        self.planner.nav.cancel.side_effect = RuntimeError()
        self.loop.exchange(dict(IDLE, interrupt=True))
        self.assertTrue(wait_until(lambda: self.run.unconfirmed))
        self.assertEqual(self.loop.exchange(IDLE)["unconfirmed"], "n1")
        self.assertFalse(self.loop.exchange(dict(manual=True, key=""))["connected"])
        self.assertIn("拒绝", self.loop.exchange(launch("n2"))["intervention"])
        self.planner.nav.send.assert_called_once()

    def test_fast_interrupt_cannot_be_undone_by_blocked_goal_rpc(self):
        entered, resume = threading.Event(), threading.Event()
        observed = []

        def blocked(leg):
            entered.set()
            resume.wait(1.4)
            observed.append(self.planner.nav.permitted())

        self.planner.nav.send.side_effect = blocked
        self.addCleanup(resume.set)
        self.loop.exchange(launch())
        self.assertTrue(entered.wait(0.6))
        self.loop.interrupt()
        self.assertFalse(self.loop.authorized("n1"))
        resume.set()
        self.assertTrue(wait_until(lambda: observed))
        self.assertEqual(observed, [False])
        self.assertTrue(wait_until(lambda: self.run.status["state"] == "ABORTED"))

    def test_local_poll_stall_trips_independent_watchdog(self):
        self.begin()
        stalled, resume = threading.Event(), threading.Event()

        def blocked(refresh):
            stalled.set()
            resume.wait(1.3)
            return self.sample(refresh)

        self.controls.sample = blocked
        self.addCleanup(resume.set)
        self.assertTrue(stalled.wait(0.4))
        self.assertTrue(wait_until(lambda: self.run.revoked, 0.7))
        self.assertFalse(self.loop.authorized("n1"))
        self.planner.nav.cancel.assert_called_once()
        resume.set()


    def test_manual_lease_checked_after_a_slow_connection(self):
        self.loop.exchange(IDLE)
        self.pub.get_num_connections.side_effect = lambda: (time.sleep(0.30), 1)[1]
        frame = self.loop.exchange(dict(manual=True, key="w"))
        self.assertFalse(frame["driving"])
        self.assertFalse(frame["connected"])
        self.pub.publish.assert_not_called()

    def test_parent_mode_and_missing_master_are_explicit(self):
        with self.assertRaises(ValueError):
            VehicleLoop(self.controls, autonomous="yes")
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ), \
                patch("telemetry.view.master_pid", return_value=None), \
                patch("telemetry.view.Path.home", return_value=Path(root)):
            with self.assertRaisesRegex(RuntimeError, "11321"):
                open_ros("team", True)
