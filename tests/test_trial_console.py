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
        self.owner = status["owner"]
        self.assertNotIn("owner", self.call("watch"))
        req = self.write()["mission"]
        self.assertEqual(req, dict(id=req["id"], bay="A", trial=True, launch=True))
        self.assertEqual(self.write(), IDLE)
        self.run = dict(id=req["id"], trial=True, state="AWAITING", index=0, next_name="进坡")
        self.feed(mission=self.run)
        self.fields = dict(confirm=True, owner=self.owner, run_id=req["id"], index=0)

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

    def test_continue_once_only_by_current_operator_after_stop(self):
        self.begin()
        for fields in (dict(confirm=False), dict(index=1), dict(index=False), dict(owner="guest"),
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

    def test_awaiting_owner_watch_and_timeout_even_with_other_viewers(self):
        self.begin()
        for _ in range(3):
            self.now += .6
            self.feed(mission=self.run)
            self.assertTrue(self.call("watch", owner=self.owner)["autoOwned"])
            self.assertEqual(self.write(), IDLE)
        self.now += .7
        self.feed(mission=self.run)
        self.assertFalse(self.call("watch")["autoOwned"])
        self.call("trial_continue", **self.fields)
        self.now += .4
        self.assertEqual(self.write(), dict(IDLE, interrupt=True))
        self.assertEqual(self.write(), IDLE)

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
