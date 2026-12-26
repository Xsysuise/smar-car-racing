"""Vehicle-side trial holds, no ROS or sockets."""

from copy import deepcopy
from unittest import TestCase
from unittest.mock import Mock, patch

from telemetry.navigation import Run, blockers
from test_vehicle_runtime import observations


class TrialRecovery(TestCase):
    def setUp(self):
        self.now = 0.
        clock = patch("telemetry.navigation.time.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.cmd = dict(id="trial", bay="A", launch=True, trial=True)
        self.frame = dict(observations(), trial=True, calibrated=False, route="team",
                          amcl_covariance=[.00001, 0., 0., .00001, 0., .00001])
        self.gap = dict(trial_hold="前向覆盖暂缺", front_clear=False)

    def launch(self, background=False):
        self.planner = Mock()
        self.nav = self.planner.nav
        self.nav.result.return_value = "ACTIVE"
        self.run = Run(lambda: self.planner)
        self.run.resident = True
        self.run.background = background
        self.run.prepare_trial = lambda: True
        expected = "STARTING" if background else "NAVIGATING"
        self.assertEqual(self.tick()["state"], expected)
        if background:
            self.run.pending.result.result(timeout=1)

    def tick(self, allowed=True, **updates):
        self.now = round(self.now + .1, 4)
        frame = dict(self.frame, **updates)
        before = deepcopy(frame)
        status = self.run.step(self.cmd, frame, 0., allowed)
        self.assertEqual(before, frame)
        return status

    def place(self, index):
        m = self.run.mission
        m.index = index
        p = m.last_pose = m.leg.target
        self.frame["mapped"] = [p.x, p.y, p.yaw]

    def test_one_goal_survives_changing_transient_causes(self):
        self.launch()
        self.assertTrue(blockers(dict(self.frame, trial_hold="暂缺"), False))
        for gap in (self.gap, dict(trial_hold="定位暂缺", localization_issue="定位暂缺")):
            status = self.tick(**gap)
            self.assertEqual(status["state"], "NAVIGATING")
            self.assertIn(gap["trial_hold"], status["detail"])
            self.assertFalse(self.run.permitted())
        self.assertNotIn("trial_hold", self.tick())
        self.assertTrue(self.run.permitted())
        self.assertEqual(self.run.mission.attempt, 1)
        self.nav.cancel.assert_not_called()
        self.nav.send.assert_called_once()

    def test_reverse_success_is_consumed_once_after_clearance_recovers(self):
        self.launch()
        self.place(6)  # inner -> gate can otherwise dispatch on the same tick
        self.nav.result.side_effect = ["SUCCEEDED", "CANCELLED"]
        for _ in range(3):
            status = self.tick(trial_hold="后方覆盖暂缺", rear_clear=False)
            self.assertEqual((status["state"], status["index"]), ("NAVIGATING", 6))
            self.nav.send.assert_called_once()
        self.assertEqual(self.tick()["index"], 7)
        self.nav.result.assert_called_once()
        self.assertEqual(self.nav.send.call_count, 2)

    def test_hold_expires_after_two_seconds_even_when_reason_changes(self):
        self.launch()
        for i in range(20):
            status = self.tick(trial_hold="缺口" + str(i))
            self.assertEqual(status["state"], "NAVIGATING")
        self.assertEqual(self.tick(**self.gap)["state"], "STOPPING")
        self.nav.cancel.assert_called_once()
        self.nav.send.assert_called_once()

    def test_checkpoint_discards_premature_confirmation(self):
        self.launch()
        self.place(1)
        self.nav.result.return_value = "SUCCEEDED"
        for _ in range(4):
            status = self.tick()
        self.assertEqual(status["state"], "AWAITING")
        self.assertIn("已接受", self.run.continue_trial("trial", 1))
        self.assertEqual(self.tick(**self.gap)["state"], "AWAITING")
        self.assertIn("拒绝", self.run.continue_trial("trial", 1))
        self.assertEqual(self.tick()["state"], "AWAITING")
        self.nav.send.assert_called_once()
        self.assertIn("已接受", self.run.continue_trial("trial", 1))
        self.assertEqual(self.tick()["index"], 2)

    def test_hard_faults_revoke_immediately(self):
        for fault in (dict(allowed=False), dict(trial=False), dict(scan_issue="无新鲜扫描"),
                      dict(localization_issue="融合中断"), dict(costmap=False), dict(conflict=True),
                      dict(odom_age=.6), dict(pose_age=.6), dict(grid="wrong"), dict(scan_age=.8),
                      dict(front_obstacle=True, front_clear=False)):
            with self.subTest(fault=fault):
                self.launch()
                self.tick(**self.gap)
                self.assertEqual(self.tick(trial_hold="短缺口", **fault)["state"], "STOPPING")
                self.nav.cancel.assert_called_once()
        self.launch()
        self.tick(**self.gap)
        self.run.cancel("人工急停")
        self.nav.cancel.assert_called_once()
        self.assertEqual(self.run.mission.state, "STOPPING")

    def test_warmup_waits_without_extending_or_bypassing_deadline(self):
        self.launch(background=True)
        deadline = self.run.pending.deadline
        for _ in range(5):
            self.assertEqual(self.tick(**self.gap)["state"], "STARTING")
            self.assertEqual(self.run.pending.deadline, deadline)
            self.nav.send.assert_not_called()
        self.assertEqual(self.tick()["state"], "NAVIGATING")
        self.nav.send.assert_called_once()
        self.launch(background=True)
        for _ in range(20):
            status = self.tick(**self.gap)
        self.assertEqual(status["state"], "ABORTED")
        self.nav.send.assert_not_called()
        self.launch(background=True)
        self.assertEqual(self.tick(scan_issue="失效", **self.gap)["state"], "ABORTED")
        self.nav.send.assert_not_called()
