"""Vehicle-side trial holds, no ROS or sockets."""

from copy import deepcopy
import math
from unittest import TestCase
from unittest.mock import Mock, patch

from telemetry.lidar import g6_issue
from telemetry.navigation import Run, blockers, segment_issue, trial_scan_gap
from telemetry.trial import SCAN_WAIT, corridors, tracking
from telemetry.view import ready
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

    def test_one_sided_front_returns_after_41_seconds_do_not_stop_a_verified_track(self):
        self.launch()
        self.run.mission.started -= 41.1
        origin = [0., 0., 0.]
        rays = [(1.2, .08*i + .04) for i in range(4)]
        x, y, yaw = self.frame["mapped"]
        for step in range(60):
            masks = []
            clear, _ = corridors([(step*.1, step+1, origin, rays)], origin, origin, sectors=masks)
            self.assertEqual(masks[0], 0xf0)
            data = dict(trial=True, method="TF", v=.08, mapped=[x+.008*step, y, yaw],
                        fusion=dict(ready=True, continuity=True), odom_age=.04, scan_age=.131,
                        map_verified=True, match_score=.692, anchor_stamp=1., correction_age=41.2+step*.1,
                        amcl_issue="AMCL 未及时更新", localization_issue="AMCL 未及时更新",
                        front_mask=masks[0], front_sectors=4, front_obstacle=False, front_clear=clear)
            tracking(data)
            self.assertEqual(data["tracking"], "ekf")
            status = self.tick(**data)
            self.assertEqual(status["state"], "NAVIGATING")
            self.assertNotIn("trial_hold", status)
            self.assertTrue(self.run.permitted())
        self.assertGreater(status["elapsed"], 47.)
        self.nav.send.assert_called_once()
        self.nav.cancel.assert_not_called()

    def missing_turn(self):
        scan = dict(seq=2, mount=[0, 0, 0], angle=-math.pi, step=math.tau/1817,
                    mm=[1000, 0]*909, issue=g6_issue(.1, 0, 1818))
        return dict(scan=scan, scan_age=.41, scan_issue=SCAN_WAIT, trial_hold=SCAN_WAIT,
                    front_clear=False, rear_clear=False, method="TF", anchor_stamp=10.,
                    localization_issue="AMCL 未及时更新", amcl_issue="AMCL 未及时更新")

    def test_missing_turn_waits_without_drive_authority_and_keeps_one_goal(self):
        self.launch()
        gap = self.missing_turn()
        frame = dict(self.frame, **gap)
        self.assertTrue(trial_scan_gap(frame))
        self.assertFalse(ready(frame, running=True))
        self.assertTrue(blockers(frame, False))
        self.assertFalse(blockers(frame, False, trial_wait=True))
        self.assertEqual(self.tick(**gap)["state"], "NAVIGATING")
        self.assertFalse(self.run.permitted())
        self.assertNotIn("trial_hold", self.tick())
        self.assertTrue(self.run.permitted())
        self.nav.send.assert_called_once()
        self.nav.cancel.assert_not_called()

    def test_missing_turn_cannot_hide_hard_fault(self):
        gap = self.missing_turn()
        for fault in (dict(scan_age=.751), dict(scan=dict(gap["scan"], issue="来源异常")),
                      dict(scan=dict(gap["scan"], seq=0)), dict(trial_hold="其他"),
                      dict(scan_issue="扫描来源失效"), dict(localization_issue="里程计中断"),
                      dict(front_obstacle=True), dict(conflict=True), dict(pose_age=.51)):
            with self.subTest(fault=fault):
                self.launch()
                self.assertEqual(self.tick(**dict(gap, **fault))["state"], "STOPPING")
                self.nav.cancel.assert_called_once()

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

    def test_short_observation_hold_uses_leg_deadline_not_a_second_timer(self):
        self.launch()
        original = self.run.mission.deadline
        for _ in range(35):
            status = self.tick(**self.gap)
            self.assertEqual(status["state"], "NAVIGATING")
            self.assertFalse(self.run.permitted())
        self.assertNotIn("trial_hold", self.tick())
        self.assertTrue(self.run.permitted())
        self.assertEqual(self.run.mission.deadline, original)
        self.nav.send.assert_called_once()
        self.nav.cancel.assert_not_called()
        self.run.mission.deadline = self.now + .05
        self.assertEqual(self.tick(**self.gap)["state"], "STOPPING")

    def test_global_plan_failure_probes_without_spending_last_retry(self):
        self.launch()
        self.place(1)
        self.nav.no_global_plan = True
        self.nav.result.return_value = "ABORTED"
        self.nav.probe.return_value = False
        for _ in range(20):
            self.assertEqual(self.tick()["state"], "RETRY")
            if self.run.probe:
                self.run.probe[0].join(1)
        self.nav.send.assert_called_once()
        self.assertTrue(self.nav.probe.called)
        self.nav.probe.return_value = True
        for _ in range(15):
            status = self.tick()
            if self.run.probe:
                self.run.probe[0].join(1)
            if status["state"] == "NAVIGATING":
                break
        self.assertEqual((status["state"], status["index"]), ("NAVIGATING", 1))
        self.assertEqual(self.nav.send.call_count, 2)
        held = self.tick()
        self.assertEqual(held["state"], "PLAN_HOLD")
        for i in range(20):
            self.assertEqual(self.tick(scan=dict(seq=i+1))["state"], "PLAN_HOLD")
        self.assertEqual(self.nav.send.call_count, 2)
        self.assertIn("已接受", self.run.continue_trial("trial", 1, held["hold_id"]))
        self.assertEqual(self.tick(scan=dict(seq=21))["state"], "NAVIGATING")
        self.nav.send.assert_called_with(self.run.mission.leg)

    def test_unavailable_planning_service_parks_without_aborting_or_skipping(self):
        self.launch()
        self.nav.no_global_plan = True
        self.nav.result.return_value = "ABORTED"
        self.nav.probe.side_effect = RuntimeError("unavailable")
        for _ in range(85):
            status = self.tick()
        self.assertEqual((status["state"], status["index"]), ("PLAN_HOLD", 0))
        self.nav.send.assert_called_once()
        self.assertFalse(self.run.permitted())
        self.run.cancel("人工终止")
        self.assertEqual(self.tick()["state"], "STOPPING")

    def test_planner_abort_in_hold_uses_normal_retry_without_dispatching_blind(self):
        self.launch()
        self.nav.result.return_value = "ABORTED"
        for _ in range(25):
            self.assertEqual(self.tick(**self.gap)["state"], "RETRY")
        self.nav.send.assert_called_once()
        for _ in range(7):
            status = self.tick()
        self.assertEqual(status["state"], "NAVIGATING")
        self.assertEqual(self.nav.send.call_count, 2)

    def test_dwell_and_retry_require_a_fresh_continuous_stop(self):
        for state, result, ticks in (("VERIFY", "SUCCEEDED", 20), ("RETRY", "ABORTED", 6)):
            with self.subTest(state=state):
                self.frame = dict(self.frame, mapped=observations()["mapped"])
                self.launch()
                self.place(0)
                self.nav.result.return_value = result
                for _ in range(5):
                    self.assertEqual(self.tick()["state"], state)
                for _ in range(8):
                    status = self.tick(trial_hold="等待可信地图校正", localization_issue="等待可信地图校正")
                    self.assertEqual(status["state"], state)
                    self.assertIn("地图校正", status["detail"])
                    self.assertFalse(self.run.permitted())
                    self.assertIsNone(self.run.mission.since)
                for _ in range(ticks):
                    self.assertEqual(self.tick()["state"], state)
                    self.nav.send.assert_called_once()
                self.assertEqual(self.tick()["state"], "NAVIGATING")
                self.assertEqual(self.nav.send.call_count, 2)

    def test_uncertain_ramp_and_parking_wait_for_a_new_click(self):
        for index in (1, 9):
            with self.subTest(index=index):
                self.frame = dict(self.frame, mapped=observations()["mapped"])
                self.launch()
                self.place(index)
                self.nav.result.return_value = "SUCCEEDED"
                for _ in range(4):
                    status = self.tick()
                self.assertEqual(status["state"], "AWAITING")
                self.assertIn("已接受", self.run.continue_trial("trial", index))
                for _ in range(25):
                    status = self.tick(amcl_covariance=[.01, 0., 0., .01, 0., .01])
                    self.assertEqual(status["state"], "AWAITING")
                    self.assertIn("不确定度", status["detail"])
                self.assertIn("拒绝", self.run.continue_trial("trial", index))
                self.assertEqual(self.tick()["state"], "AWAITING")
                self.nav.send.assert_called_once()
                self.assertIn("已接受", self.run.continue_trial("trial", index))
                self.assertEqual(self.tick()["index"], index + 1)

    def test_tracking_bound_is_trial_only_and_cannot_hide_axis_deviation(self):
        self.launch()
        self.place(2)
        leg = self.run.mission.leg
        updates = dict(amcl_covariance=[.01, 0., 0., .01, 0., .01],
                       tracking_covariance=self.frame["amcl_covariance"])
        self.assertTrue(segment_issue(dict(self.frame, trial=False, **updates), leg))
        self.assertTrue(segment_issue(dict(self.frame, tracking_covariance=[float("nan")] * 6), leg))
        self.assertEqual(self.tick(**updates)["state"], "NAVIGATING")
        self.assertEqual(self.tick(**updates, **self.gap)["state"], "NAVIGATING")
        x, y, yaw = self.frame["mapped"]
        status = self.tick(**updates, **self.gap, mapped=[x, y + .05, yaw])
        self.assertEqual(status["state"], "STOPPING")
        self.assertIn("偏离", status["detail"])

    def test_one_poor_axis_reading_does_not_discard_the_goal(self):
        self.launch()
        self.place(2)
        state = self.tick(amcl_covariance=[.02, 0., 0., .01, 0., .01])
        self.assertIn("不确定度", state["trial_hold"])
        self.assertFalse(self.run.permitted())
        self.assertEqual(self.tick()["state"], "NAVIGATING")
        self.assertTrue(self.run.permitted())
        self.nav.cancel.assert_not_called()
        self.nav.send.assert_called_once()

    def test_checkpoint_discards_premature_confirmation(self):
        self.launch()
        self.place(1)
        self.nav.result.return_value = "SUCCEEDED"
        for _ in range(4):
            status = self.tick()
        self.assertEqual(status["state"], "AWAITING")
        self.assertIn("已接受", self.run.continue_trial("trial", 1))
        for _ in range(25):
            self.assertEqual(self.tick(**self.gap)["state"], "AWAITING")
            self.assertFalse(self.run.permitted())
        self.assertIn("拒绝", self.run.continue_trial("trial", 1))
        self.assertEqual(self.tick()["state"], "AWAITING")
        self.nav.send.assert_called_once()
        self.assertIn("已接受", self.run.continue_trial("trial", 1))
        self.assertEqual(self.tick()["index"], 2)

    def test_obstacle_latches_same_leg_and_requires_a_fresh_confirmation(self):
        for index in (0, 2, 10, 12):
            self.frame.update(mapped=observations()["mapped"])
            self.launch()
            self.place(index)
            m = self.run.mission
            side = "front" if m.leg.speed > 0 else "rear"
            obstruction = {side + "_obstacle": True, side + "_clear": False}
            m.origin = 1.22
            start = self.tick(**obstruction)
            self.assertEqual(start["state"], "OBSTACLE_HOLD")
            self.assertFalse(self.run.permitted())
            self.assertIn("拒绝", self.run.continue_trial("trial", index, start["hold_id"]))
            self.nav.result.return_value = "CANCELLED"
            for i in range(25):
                status = self.tick(**obstruction)
                self.assertEqual(status["elapsed"], start["elapsed"])
                self.assertFalse(self.run.permitted())
            for i in range(10):
                self.assertIn("confirmation_issue", self.tick(scan=dict(seq=2)))
            for i in range(3, 14):
                status = self.tick(scan=dict(seq=i))
            self.assertNotIn("confirmation_issue", status)
            self.assertIn("拒绝", self.run.continue_trial("trial", index))
            self.assertIn("已接受", self.run.continue_trial("trial", index, status["hold_id"]))
            self.tick(**obstruction)
            for i in range(14, 35):
                clear = self.tick(scan=dict(seq=i))
            self.assertIn("拒绝", self.run.continue_trial("trial", index, status["hold_id"]))
            self.nav.cancel.assert_called_once()
            self.nav.send.assert_called_once()
            self.assertIn("已接受", self.run.continue_trial("trial", index, clear["hold_id"]))
            self.assertEqual(self.tick(scan=dict(seq=36))["state"], "NAVIGATING")
            self.assertEqual((m.index, m.attempt, m.origin), (index, 1, 1.22))
            self.assertEqual(self.nav.send.call_count, 2)
            self.nav.send.assert_called_with(m.leg)

    def test_obstacle_cancel_lost_or_manually_interrupted_never_resumes(self):
        self.launch()
        self.tick(front_obstacle=True)
        self.nav.result.return_value = "LOST"
        self.assertEqual(self.tick()["state"], "UNCONFIRMED")
        self.nav.send.assert_called_once()
        self.launch()
        self.tick(front_obstacle=True)
        self.run.cancel("人工终止")
        self.nav.cancel.assert_called_once()
        self.assertEqual(self.tick()["state"], "STOPPING")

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
