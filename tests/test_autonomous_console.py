"""Offline tests for the operator/vehicle boundary. No ROS or network."""

import json
from unittest import TestCase
from unittest.mock import Mock, patch

from console.live import Live
from telemetry.navigation import GRID
from telemetry.onboard import IDLE, operation, waiting
from test_operations import frame


class AutonomousConsole(TestCase):
    def setUp(self):
        self.now = 1.0
        with patch("console.live.reference", return_value=(None, [])):
            self.app = Live("127.0.0.1", "mock", "127.0.0.1", clock=lambda: self.now)
        self.feed()

    def sample(self, **overrides):
        return frame(**dict(
            dict(
                autonomous=True, route="team", service="ready", grid=GRID,
                mission={}, preflight=[], can_change_bay=False,
                relocation=dict(state="IDLE", detail="等待定位请求"),
            ), **overrides
        ))

    def feed(self, **overrides):
        self.app.accept(self.sample(**overrides), self.now)

    def call(self, action, **kw):
        return self.app.command(dict(action=action, revision=self.app.revision, **kw))

    def write(self):
        cmd = self.app.outgoing(self.now)
        operation(cmd)
        return cmd

    def prepare(self):
        with patch("console.live.maps.selection", side_effect=AssertionError):
            state = self.call("task_start")
        self.assertTrue(state["task"]["preparing"])
        self.assertEqual(self.write(), dict(IDLE, relocate=True))
        self.feed(relocation=dict(purpose="start", state="READY"))

    def test_vehicle_preflight_no_rviz_single_launch_and_no_heartbeat(self):
        self.prepare()
        self.assertEqual(self.call("watch")["preflight"], [])
        with self.assertRaises(ValueError):
            self.call("task_launch")
        status = self.call("task_launch", confirm=True)
        self.assertNotIn("owner", status)
        # A response to a poll sent prior to user confirmation.
        self.feed()
        self.assertTrue(self.call("watch")["intervening"])
        req = self.write()["mission"]
        self.assertEqual(req, dict(id=req["id"], bay="A", launch=True))
        self.assertEqual(self.write(), IDLE)
        for _ in range(3):
            self.now += 8.0
            self.feed(mission=dict(id=req["id"], bay="A", state="NAVIGATING"))
            self.assertEqual(self.call("watch")["mode"], "auto")
            self.call("disarm")
            self.assertEqual(self.write(), IDLE)

    def test_waiting_missing_permission_and_current_pose_never_launch(self):
        self.app.accept(waiting(), self.now)
        self.assertEqual(self.call("watch")["mode"], "unknown")
        with self.assertRaises(ValueError):
            self.call("task_start")
        self.feed()
        self.app.manual = False
        with self.assertRaises(ValueError):
            self.call("task_start")
        self.app.manual = True
        self.prepare()
        self.feed(relocation=dict(purpose="current", state="READY"))
        self.assertEqual(self.call("task_launch", confirm=True)["task"]["state"], "BLOCKED")
        self.feed(relocation=dict(purpose="start", state="READY"), preflight=["TEB 未就绪"])
        self.assertIn("TEB 未就绪", self.call("task_launch", confirm=True)["preflight"])
        self.assertEqual(self.write(), IDLE)

    def test_stop_preempts_queued_launch_and_observer_can_interrupt(self):
        self.prepare()
        self.call("task_launch", confirm=True)
        self.app.manual = False
        self.call("stop")
        self.assertEqual(self.write(), dict(IDLE, interrupt=True))
        self.feed(mission=dict(id="other", state="NAVIGATING", bay="B"))
        self.assertEqual(self.call("watch")["mode"], "auto")
        self.call("stop")
        self.assertEqual(self.write(), dict(IDLE, interrupt=True))
        self.assertEqual(self.write(), IDLE)

    def test_reconnect_recovers_run_without_resending_or_reporting_stopped(self):
        self.feed(mission=dict(id="race", state="NAVIGATING", bay="B"))
        self.assertEqual(self.call("watch")["bay"], "B")
        self.now += 0.6
        self.assertEqual(self.call("watch")["mode"], "unknown")
        self.app.reset(keep_view=True)
        self.assertEqual(self.call("watch")["task"]["state"], "UNKNOWN")
        with self.assertRaises(ValueError):
            self.call("stop")
        self.assertEqual(self.write(), IDLE)
        self.feed(mission=dict(id="race", state="VERIFY", index=4, bay="B"))
        self.assertEqual(self.call("watch")["task"]["index"], 4)
        self.call("map", mode="blank")
        self.assertEqual(self.write(), IDLE)
        with self.assertRaises(ValueError):
            self.call("arm", confirm="team")
        self.call("stop")
        self.assertEqual(self.write(), dict(IDLE, interrupt=True))
        self.feed(mission=dict(id="race", state="STOPPING"))
        with self.assertRaises(ValueError):
            self.call("arm", confirm="team")
        self.feed(mission=dict(id="race", state="ABORTED"))
        self.assertEqual(self.call("watch")["map"]["mode"], "blank")
        token = self.call("arm", confirm="team")["token"]
        self.assertEqual(self.write(), dict(manual=True, key=""))
        self.feed(connected=True)
        self.call("drive", token=token, key="w", n=1, frame=self.app.count)
        self.assertEqual(self.write()["key"], "w")
        self.now += 0.25
        self.assertEqual(self.write(), IDLE)

    def test_change_bay_is_bound_to_live_run_and_requires_vehicle_feedback(self):
        run = dict(id="one", state="NAVIGATING", bay="A")
        self.feed(mission=run, can_change_bay=True)
        with self.assertRaises(ValueError):
            self.call("change_bay", run_id="old", bay="B")
        self.assertEqual(self.call("change_bay", run_id="one", bay="B")["bay"], "A")
        self.assertEqual(self.write(), dict(IDLE, change_bay="B", run_id="one"))
        self.feed(mission=run, intervention="拒绝换库")
        self.feed(mission=run)
        self.assertEqual(self.call("watch")["intervention"], "拒绝换库")
        with self.assertRaises(ValueError):
            self.call("change_bay", run_id="one", bay="B")
        self.feed(mission=dict(run, bay="B"), intervention="已切换至 B 库")
        self.assertEqual(self.call("watch")["bay"], "B")
        self.call("vehicle_relocate", run_id="one", confirm=True)
        self.assertEqual(self.write(), dict(IDLE, relocate="current", run_id="one"))
        self.assertEqual(self.write(), IDLE)

    def test_dwell_only_changes_editable_future_leg_after_submission(self):
        run = dict(id="run", state="NAVIGATING", dwell=dict(unload=2, park=2))
        self.feed(mission=run, editable_dwell=["park"])
        for leg, seconds in [("unload", 4), ("park", True), ("park", 1), ("park", 11), ("park", 5.5)]:
            with self.assertRaises(ValueError):
                self.call("change_dwell", run_id="run", leg=leg, seconds=seconds)
        with self.assertRaises(ValueError):
            self.call("change_dwell", run_id="old", leg="park", seconds=4)
        self.assertEqual(self.write(), IDLE)
        change = dict(leg="park", seconds=6)
        result = self.call("change_dwell", run_id="run", **change)
        self.assertEqual(result["task"]["dwell"]["park"], 2)
        self.assertEqual(self.write(), dict(IDLE, run_id="run", change_dwell=change))
        self.assertEqual(self.write(), IDLE)
        self.feed(mission=dict(run, dwell=dict(unload=2, park=6)), intervention="已修改倒库停留时间")
        self.assertEqual(self.call("watch")["task"]["dwell"]["park"], 6)

    def test_delayed_poll_cannot_reject_acknowledging_a_previous_stop(self):
        pending = dict(
            unconfirmed="old", conflict=True, can_ack_stop=True,
            mission=dict(id="old", state="UNCONFIRMED", bay="B"),
        )
        for _ in range(5):
            self.now += 0.10
            self.feed(**pending)
        with self.assertRaises(ValueError):
            self.call("arm", confirm="team")
        token = self.call("arm", confirm="team", ackStop=True)["token"]
        self.app.accept(self.sample(**pending), self.now, current_session=False)
        self.assertEqual(self.write(), dict(manual=True, key="", ackStop="old"))
        self.feed(mission=dict(id="old", state="ABORTED"), connected=True)
        self.assertTrue(self.call("watch", token=token)["owned"])

    def test_team_transport_is_idle_first_and_no_fallback(self):
        child = Mock()
        child.stdout.readline.return_value = json.dumps(frame()).encode() + b"\n"
        with patch("console.live.subprocess.Popen", return_value=child) as popen, patch(
            "console.live.select.select", return_value=([child.stdout], [], [])
        ), patch.object(self.app, "active", return_value=True):
            with self.assertRaises(ValueError):
                self.app.stream("team")
        self.assertEqual(popen.call_count, 1)
        self.assertIn("python3 -Bu -m telemetry.onboard client", popen.call_args.args[0][-1])
        self.assertEqual(json.loads(child.stdin.write.call_args.args[0]), IDLE)

    def test_manual_control_never_takes_authority_or_motion_from_display(self):
        token = self.call("arm", confirm="team")["token"]
        self.call("manual_status", token=token)
        self.feed(connected=True, manualFast=True, displayStream=True, scan=None, scan_age=99)
        sample = self.sample(displayOnly=True, conflict=True, mission={"state":"NAVIGATING"},
                             v=2., w=3., odom=None, connected=False, bridge=False, odom_age=8.)
        with self.assertRaises(ValueError):
            self.app.accept(sample, self.now)
        self.app.display_sample = (self.now, sample)
        self.now += .1
        self.feed(connected=True, manualFast=True, scan=None, scan_age=99)
        self.assertAlmostEqual(self.app.frame["scan_age"], .14)
        self.assertEqual(self.app.frame["scan"], sample["scan"])
        self.assertTrue(self.app.frame["connected"] and self.app.frame["bridge"])
        self.assertFalse(self.app.frame["mission"] or self.app.frame["conflict"])
        self.assertEqual(self.app.frame["v"], 0.)
        for i in range(18):
            self.now += .06
            self.feed(connected=True, manualFast=True, scan=None, scan_age=99)
            self.assertTrue(self.call("drive", token=token, n=i, key="w", frame=self.app.count)["ok"])
            self.assertEqual(self.write()["key"], "w")
        self.assertIsNone(self.app.frame["scan"])
        self.call("disarm", token=token)
        self.assertIsNone(self.app.display_sample)

    def test_recent_physical_pulses_survive_single_slow_manual_ack_not_link_loss(self):
        token = self.call("arm", confirm="team")["token"]
        self.call("manual_status", token=token)
        self.feed(connected=True, manualFast=True, odom_age=.03)
        for i in range(6):
            if i:
                self.now += .06
            self.assertTrue(self.call("drive", token=token, n=i, key="w", frame=self.app.count)["ok"])
        self.now += .049
        self.assertFalse(self.call("manual_status", token=token)["paused"])
        self.feed(connected=True, manualFast=True, odom_age=.03)
        self.assertEqual(self.write()["key"], "w")
        self.now += .351
        self.assertTrue(self.call("manual_status", token=token)["paused"])
        self.assertEqual(self.write()["key"], "")
        self.feed(connected=True, manualFast=True, manualPaused=True)
        self.assertFalse(self.call("drive", token=token, n=7, key="w", frame=self.app.count)["ok"])
