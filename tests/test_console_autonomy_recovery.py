"""Offline transport boundary checks. No ROS, SSH, camera or driving."""

from unittest import TestCase
from unittest.mock import patch

from console.live import Live
from telemetry.onboard import IDLE, waiting
from test_operations import frame


class ConsoleRecovery(TestCase):
    def setUp(self):
        self.now = 1.0
        with patch("console.live.reference", return_value=(None, [])):
            self.app = Live("127.0.0.1", "mock", "127.0.0.1", clock=lambda: self.now)

    def feed(self, **overrides):
        data = dict(
            autonomous=True, route="team", service="ready", mission={}, preflight=[],
            relocation=dict(purpose="start", state="READY", remaining=12),
        )
        data.update(overrides)
        self.app.accept(frame(**data), self.now)

    def call(self, action, **kw):
        return self.app.command(dict(action=action, revision=self.app.revision, **kw))

    def test_reconnect_keeps_selected_bay_and_requires_new_confirmation(self):
        self.app.reset("B", keep_view=True)
        self.feed(mission=dict(id="previous", state="ABORTED", bay="A"))
        status = self.call("watch")
        self.assertTrue(status["vehicleOnline"])
        self.assertTrue(status["task"]["preparing"])
        self.assertEqual(status["mode"], "manual")
        self.assertEqual(status["sample"]["relocation"]["remaining"], 12)
        self.assertEqual(self.app.outgoing(self.now), IDLE)
        with self.assertRaises(ValueError):
            self.call("task_launch")
        self.call("task_launch", confirm=True)
        self.assertEqual(self.app.outgoing(self.now)["mission"]["bay"], "B")
        self.assertEqual(self.app.outgoing(self.now), IDLE)

    def test_observation_and_manual_takeover_do_not_arm_a_launch(self):
        self.feed(relocation=dict(purpose="current", state="READY"))
        self.assertFalse(self.call("watch")["task"]["preparing"])
        self.feed()
        self.call("arm", confirm="team")
        self.feed(connected=True)
        self.assertFalse(self.call("watch")["task"]["preparing"])
        self.assertEqual(self.app.outgoing(self.now), dict(manual=True, key=""))

    def test_missing_or_stale_vehicle_preflight_fails_closed(self):
        for flags in (dict(preflight=None), dict(conflict=True)):
            self.feed(**flags)
            state = self.call("task_launch", confirm=True)
            self.assertTrue(state["preflight"])
            self.assertEqual(self.app.outgoing(self.now), IDLE)
        self.feed(amcl_age=0.2)
        self.now += 0.3
        state = self.call("watch")
        self.assertFalse(state["vehicleOnline"])
        self.assertEqual(state["sample"]["amcl_age"], 0.5)
        self.assertTrue(state["preflight"])
        self.app.accept(waiting(), self.now)
        self.assertEqual(self.call("watch")["mode"], "unknown")

    def test_waiting_can_preview_without_scheduling_a_vehicle_command(self):
        self.app.accept(waiting(), self.now)
        with patch("console.live.maps.selection", return_value=dict(mode="race", seed=[1, 2, 0])):
            self.call("map", mode="race")
        self.assertTrue(self.app.renderer.selected["preview"])
        self.assertEqual(self.app.outgoing(self.now), IDLE)
        self.feed(relocation={})
        self.assertEqual(self.app.outgoing(self.now), IDLE)
        self.assertFalse(self.app.task.preparing)

    def test_expired_start_does_not_resubmit(self):
        self.feed()
        stale = self.app.revision
        self.feed(relocation=dict(purpose="start", state="FAILED", detail="窗口超时"))
        task = self.call("watch")["task"]
        self.assertEqual((task["state"], task["detail"]), ("BLOCKED", "窗口超时"))
        self.feed()
        with self.assertRaises(ValueError):
            self.app.command(dict(action="task_launch", confirm=True, revision=stale))
        self.assertEqual(self.app.outgoing(self.now), IDLE)

    def test_idle_relocation_carries_explicit_null_run(self):
        self.feed(relocation={})
        with self.assertRaises(ValueError):
            self.call("vehicle_relocate", confirm=True)
        self.call("vehicle_relocate", confirm=True, run_id=None)
        self.assertEqual(self.app.outgoing(self.now), dict(IDLE, relocate="current", run_id=None))

    def test_late_poll_drops_queued_relocation_on_run_change(self):
        for current in (dict(id="new", state="NAVIGATING"), dict(id="old", state="FINISHED")):
            self.feed(mission=dict(id="old", state="NAVIGATING"), relocation={})
            self.call("vehicle_relocate", run_id="old", confirm=True)
            self.feed(mission=current, relocation={})
            self.assertEqual(self.app.outgoing(self.now), IDLE)
            state = self.call("watch")
            self.assertIn("未发送", state["intervention"])
            self.assertEqual(state["task"]["state"], current["state"])
