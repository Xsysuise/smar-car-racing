"""No ROS master, devices, network, real-time sleeps or motion."""

import math
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock

from telemetry.lidar import g6_issue
from telemetry.navigation import GRID, trial_gap
from telemetry.quality import map_issue
from telemetry.relocalize import Relocation
from telemetry.trial import PARTIAL_REASON, epoch


class AmclGuard(TestCase):
    def setUp(self):
        self.time = 0.0
        self.run = Obj(key="a", busy=True, revoked=False)
        self.amcl, self.matcher = Mock(), Mock()
        self.matcher.score.return_value = 0.87
        self.tf = Mock()
        self.tf.lookup_transform.return_value = Obj(transform=Obj(
            translation=Obj(x=1.2, y=0.5), rotation=Obj(x=0.0, y=0.0, z=0.0, w=1.0)
        ))
        self.reader = Obj(run=self.run, tf=self.tf, tf_error=LookupError)
        self.loc = Relocation(self.reader, self.amcl, self.matcher, lambda: self.time)

    def tick(self, stamp=None, **opts):
        if stamp is None:
            stamp = self.time + 10
        header = Obj(stamp=Obj(to_sec=lambda: stamp))
        scan = dict(mount=[0, 0, 0], seq=round(self.time * 10), mm=[1400] * 360)
        self.reader.last_scan = header, self.time, scan
        f = dict(
            grid=GRID, mapped=[1.4, 0.4, 0.1], v=0.0, w=0.0,
            scan=scan, odom=[0, 0, 0], scan_age=0.05, odom_age=0.02,
            pose_age=0.05, amcl_age=1.0, localization_issue="", conflict=False,
        )
        f.update(opts)
        self.loc.guard(f)
        if self.loc.refresh_worker:
            self.loc.refresh_worker.join(1)
        self.time += 0.1
        return f

    def tracking_trial(self):
        self.run.mission = Obj(leg=Obj(speed=.08))
        fusion = dict(ready=True, continuity=True, stationary=True, scan_issue=PARTIAL_REASON,
                      counts=dict(imu=480, encoder=425, wheel=424))
        self.reader.turns = Obj(confirmed=epoch(fusion))
        return dict(trial=True, fusion=fusion, method="TF", anchor_stamp=10.,
                    front_clear=True, amcl_age=42., correction_age=42.354,
                    uncorrected_distance=2.685, uncorrected_turn=1.851,
                    amcl_issue="AMCL 未及时更新", localization_issue="AMCL 未及时更新")

    def test_start_only_matcher_never_runs_in_motion(self):
        self.matcher.score.side_effect = AssertionError("unexpected static wall check")
        self.tf.lookup_transform.side_effect = LookupError
        for _ in range(10):
            self.assertFalse(self.tick(v=.08)["localization_issue"])
        data = self.tracking_trial()
        self.time = 42.4
        for score in (.504, .516, .463, .658, .577, 0.):
            f = self.tick(v=.064, match_score=score, **data)
            self.assertFalse(f["localization_issue"])
            self.assertFalse(trial_gap(f))
            self.assertEqual(f["tracking"], "ekf")
            self.assertEqual(f["anchor_stamp"], 10.)
        self.matcher.score.assert_not_called()
        self.amcl.seed.assert_not_called()
        self.amcl.update.assert_not_called()

    def test_old_correction_needs_live_anchor_transform_and_same_fusion_epoch(self):
        data = self.tracking_trial()
        for change in (dict(anchor_stamp=0.), dict(method="AMCL"), dict(fusion=None),
                       dict(fusion=dict(data["fusion"], ready=False))):
            failed = self.tick(**dict(data, **change))
            self.assertFalse(trial_gap(failed))
            self.assertTrue(failed["localization_issue"])
        data["fusion"]["counts"]["primary_gap"] = 1
        self.assertIn("中断", self.tick(**data)["localization_issue"])
        self.amcl.seed.assert_not_called()

    def test_directional_holes_do_not_mask_real_obstacles(self):
        data = self.tracking_trial()
        data["front_clear"] = False
        self.assertTrue(trial_gap(self.tick(**data)))
        self.assertFalse(trial_gap(self.tick(front_obstacle=True, **data)))

    def test_trial_stop_updates_fresh_amcl_without_resetting_the_pose(self):
        data = self.tracking_trial()
        data.update(amcl_age=.15, correction_age=.16, amcl_issue="", localization_issue="")
        self.run.mission = Obj(index=0, attempt=1, active=False, state="VERIFY", leg=Obj(speed=.08))
        self.reader.planner_idle = True
        self.matcher.score.return_value = .32
        for i in range(20):
            self.reader.last_status = self.time
            data["anchor_stamp"] = 10. + .2 * (i // 2)
            f = self.tick(**data)
            self.assertFalse(f["localization_issue"])
            self.assertTrue(f["stop_matching"])
        self.assertEqual(f["stop_score"], .32)
        self.assertEqual(f["stop_fixes"], 9)
        self.assertEqual(self.amcl.update.call_count, 10)
        for _ in range(15):
            self.reader.last_status = self.time
            self.tick(**data)
        self.assertEqual(self.amcl.update.call_count, 10)
        self.run.mission.state = "NAVIGATING"
        self.run.mission.active = True
        self.tick(v=.06, **data)
        self.amcl.seed.assert_not_called()
        self.assertEqual(self.amcl.update.call_count, 10)

    def test_stable_pose_can_refresh_during_bias_window_without_seeding_or_moving(self):
        data = self.tracking_trial()
        data["fusion"]["stationary"] = False
        data.update(amcl_age=.1, correction_age=.1, amcl_issue="", localization_issue="")
        self.run.mission = Obj(index=0, attempt=1, active=False, state="VERIFY", leg=Obj(speed=.08))
        self.reader.planner_idle = True
        for i in range(8):
            self.reader.last_status = self.time
            self.tick(odom=[.005*i, 0., 0.], **data)
        self.amcl.update.assert_not_called()
        for _ in range(10):
            self.reader.last_status = self.time
            self.tick(**data)
        self.assertGreaterEqual(self.amcl.update.call_count, 3)
        self.amcl.seed.assert_not_called()

    def test_static_requests_during_ten_second_dwell_are_bounded(self):
        for _ in range(100):
            self.tick()
        self.assertTrue(9 <= self.amcl.update.call_count <= 13)
        self.assertEqual(self.amcl.check.call_count, self.amcl.update.call_count)
        self.amcl.seed.assert_not_called()

    def test_fresh_moving_manual_or_degraded_frames_never_request(self):
        for _ in range(20):
            self.tick(amcl_age=0.25)
            self.tick(v=0.03)
            self.tick(w=0.08)
            self.tick(scan_issue=g6_issue(0.1, 0, 1818))
            self.tick(scan_age=0.85)
            self.tick(odom_age=0.3)
        self.run.busy = False
        self.matcher.reset_mock()
        for _ in range(10):
            self.tick()
        self.matcher.score.assert_not_called()
        self.amcl.update.assert_not_called()

    def test_optional_stationary_refresh_failure_is_reported_and_does_not_poison_new_run(self):
        self.amcl.check.side_effect = RuntimeError()
        for _ in range(8):
            f = self.tick()
        self.assertIn("服务", f["amcl_refresh_warning"])
        self.assertFalse(f["localization_issue"])
        self.amcl.update.assert_not_called()
        self.run.key = "new"
        self.assertFalse(self.tick()["localization_issue"])

    def test_covariance_and_age_bounds_not_relaxed(self):
        good = [0.001, 0, 0, 0.001, 0, 0.001]
        self.assertFalse(map_issue(5.0, good, 0.1, 0.15))
        for age, travel, yaw in [(5.01, 0, 0), (0.0, 0.11, 0), (0.0, 0, 0.16),
                                 (math.nan, 0, 0), (0, math.nan, 0)]:
            self.assertTrue(map_issue(age, good, travel, yaw))
        self.assertTrue(map_issue(1.0, good[:-1] + [math.nan], 0.0, 0.0))
