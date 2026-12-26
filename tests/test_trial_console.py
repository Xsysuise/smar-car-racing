"""Segment trial UI contract. No ROS, network, hardware or actual vehicle."""

from unittest import TestCase
from unittest.mock import patch

from console.live import Live
from test_operations import frame


IDLE = dict(manual=False, key="")


class TrialConsole(TestCase):
    def setUp(self):
        self.now = 1.0
        with patch("console.live.reference", return_value=(None, [])):
            self.app = Live("127.0.0.1", "mock", "127.0.0.1", clock=lambda: self.now)
        self.feed(relocation={})
        self.call("task_start")
        self.assertEqual(self.write(), dict(IDLE, relocate=True))
        self.feed()

    def call(self, action, **fields):
        return self.app.command(dict(action=action, revision=self.app.revision, **fields))

    def write(self):
        return self.app.outgoing(self.now)

    def feed(self, **fields):
        data = dict(autonomous=True, trial=True, route="team", service="ready", mission={},
                    preflight=[], relocation=dict(state="READY", purpose="start"))
        data.update(fields)
        self.app.accept(frame(**data), self.now)

    def begin(self):
        status = self.call("task_launch", trial=True, confirm=True)
        self.assertNotIn("owner", status)
        self.assertNotIn("owner", self.call("watch"))
        req = self.write()["mission"]
        self.assertEqual(req, dict(id=req["id"], bay="A", trial=True, launch=True))
        self.assertEqual(self.write(), IDLE)
        self.run = dict(id=req["id"], trial=True, state="AWAITING", index=0, next_name="进坡")
        self.feed(mission=self.run)
        self.fields = dict(confirm=True, run_id=req["id"], index=0)

    def test_mode_requires_exact_boolean_and_preflight(self):
        for fields in ({}, {"trial": 1}, {"trial": False}):
            with self.assertRaises(ValueError):
                self.call("task_launch", confirm=True, **fields)
            self.assertEqual(self.write(), IDLE)
        self.feed(trial=False)
        with self.assertRaises(ValueError):
            self.call("task_launch", confirm=True, trial=True)
        self.feed(preflight=["定位不新鲜"])
        self.assertNotIn("owner", self.call("task_launch", trial=True, confirm=True))
        self.assertEqual(self.write(), IDLE)

    def test_continue_once_only_by_authorized_console_after_stop(self):
        self.begin()
        self.app.manual = False
        with self.assertRaises(ValueError):
            self.call("trial_continue", **self.fields)
        self.app.manual = True
        for fields in (dict(confirm=False), dict(index=1), dict(index=False),
                       dict(run_id="other")):
            with self.assertRaises(ValueError):
                self.call("trial_continue", **dict(self.fields, **fields))
        self.feed(mission=self.run, v=.04)
        with self.assertRaises(ValueError):
            self.call("trial_continue", **self.fields)
        self.feed(mission=self.run)
        self.call("trial_continue", **self.fields)
        with self.assertRaises(ValueError):
            self.call("trial_continue", **self.fields)
        self.assertEqual(self.write(), dict(IDLE, run_id=self.run["id"], trial_continue=0))
        self.assertEqual(self.write(), IDLE)
        self.feed(mission=dict(self.run, state="NAVIGATING", index=1))
        with self.assertRaises(ValueError):
            self.call("trial_continue", **self.fields)

    def test_hidden_tab_no_watch_and_reconnect_never_interrupt_or_advance(self):
        self.begin()
        for phase in ("NAVIGATING", "AWAITING"):
            self.now += 15
            self.feed(mission=dict(self.run, state=phase))
            self.assertEqual(self.write(), IDLE)
            self.assertEqual(self.call("watch")["mode"], "auto")
        old_revision = self.app.revision
        self.app.reset(keep_view=True)
        self.now += 30
        self.assertEqual(self.call("watch")["mode"], "unknown")
        self.assertEqual(self.write(), IDLE)
        self.feed(mission=self.run)
        self.assertEqual(self.call("watch")["task"]["state"], "AWAITING")
        self.assertEqual(self.write(), IDLE)
        with self.assertRaises(ValueError):
            self.app.command(dict(action="trial_continue", revision=old_revision, **self.fields))
        self.call("trial_continue", **self.fields)
        self.assertEqual(self.write(), dict(IDLE, run_id=self.run["id"], trial_continue=0))
        self.assertEqual(self.write(), IDLE)

    def test_obstacle_requires_current_incident_and_rechecks_pending_click(self):
        self.begin()
        held = dict(self.run, state="OBSTACLE_HOLD", hold_id=3)
        self.feed(mission=dict(held, confirmation_issue="前方近障"))
        with self.assertRaises(ValueError):
            self.call("trial_continue", hold_id=3, **self.fields)
        self.feed(mission=held)
        for extra in ({}, {"hold_id":True}, {"hold_id":2}):
            with self.assertRaises(ValueError):
                self.call("trial_continue", **extra, **self.fields)
        self.call("trial_continue", hold_id=3, **self.fields)
        self.feed(mission=dict(held, hold_id=4))
        self.assertEqual(self.write(), IDLE)
        self.call("trial_continue", hold_id=4, **self.fields)
        self.assertEqual(self.write(), dict(IDLE, run_id=self.run["id"], hold_id=4, trial_continue=0))

    def test_trial_uses_live_vehicle_map_and_preserves_current_plan_hold(self):
        self.app.renderer.selected = dict(mode="race", id=2)
        self.begin()
        self.assertEqual(self.app.renderer.selected["mode"], "live")
        self.feed(mission=dict(self.run, state="PLAN_HOLD", hold_id=1))
        self.assertEqual(self.call("watch")["mode"], "auto")
        self.call("trial_continue", hold_id=1, **self.fields)
        self.assertEqual(self.write(), dict(IDLE, run_id=self.run["id"], hold_id=1, trial_continue=0))

    def test_expired_continue_does_not_interrupt_current_run(self):
        self.begin()
        self.call("trial_continue", **self.fields)
        self.now += 1.4
        self.assertEqual(self.write(), IDLE)
        self.feed(mission=self.run)
        self.assertEqual(self.call("watch")["task"]["state"], "AWAITING")

    def test_refresh_drops_obsolete_continue_and_allows_unowned_stop(self):
        self.begin()
        self.call("trial_continue", **self.fields)
        self.feed(mission=dict(self.run, index=1))
        self.assertEqual(self.write(), IDLE)
        self.call("stop")
        self.assertEqual(self.write(), dict(IDLE, interrupt=True))

    def test_late_mode_change_cancels_pending_launch(self):
        self.call("task_launch", trial=True, confirm=True)
        self.feed(trial=False)
        self.assertEqual(self.write(), IDLE)
