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

    def test_real_scan_stamp_used_once_not_poll_count(self):
        self.matcher.score.return_value = 0.1
        for _ in range(3):
            self.assertFalse(self.tick(stamp=10.0)["localization_issue"])
        self.matcher.score.assert_called_once()
        self.assertEqual(self.matcher.score.call_args.args[0], [1.2, 0.5, 0])
        self.matcher.score.return_value = 0.55
        self.assertFalse(self.tick()["localization_issue"])
        self.matcher.score.return_value = 0.54
        for _ in range(2):
            self.assertFalse(self.tick()["localization_issue"])
        self.assertIn("不吻合", self.tick()["localization_issue"])

    def test_active_ekf_keeps_old_correction_with_live_geometry_only(self):
        self.run.mission = Obj(leg=Obj(speed=.08))
        trial = dict(trial=True, amcl_age=90., correction_age=99., anchor_stamp=10.,
                     amcl_issue="AMCL 未及时更新", localization_issue="AMCL 未及时更新",
                     uncorrected_distance=3.2, uncorrected_turn=1.7, method="TF",
                     front_clear=True, v=.08)
        for _ in range(430):
            f = self.tick(**trial)
            self.assertEqual(f["tracking"], "ekf")
            self.assertTrue(f["map_verified"])
            self.assertFalse(f["localization_issue"])
            self.assertNotIn("trial_hold", f)
        self.amcl.seed.assert_not_called()
        self.matcher.score.return_value = .12
        for _ in range(3):
            f = self.tick(**trial)
        self.assertIn("不吻合", f["localization_issue"])

    def test_trial_missing_scan_time_pose_holds_then_recovers_only_on_real_score(self):
        self.run.mission = Obj(leg=Obj(speed=.08))
        options = dict(trial=True, anchor_stamp=1., method="TF", pose_age=.35,
                       amcl_issue="", amcl_age=.01, correction_age=.2, front_clear=True)
        self.assertTrue(self.tick(**options)["map_verified"])
        self.tf.lookup_transform.side_effect = LookupError
        for _ in range(6):
            f = self.tick(**options)
        self.assertFalse(f["map_verified"])
        self.assertEqual(f["tracking"], "hold")
        self.assertEqual(f["trial_hold"], f["localization_issue"])
        self.assertNotIn("trial_hold", self.tick(**dict(options, anchor_stamp=0.)))
        self.tf.lookup_transform.side_effect = None
        restored = self.tick(**options)
        self.assertTrue(restored["map_verified"])
        self.assertFalse(restored["localization_issue"])
        self.assertNotIn("trial_hold", restored)

    def tracking_trial(self):
        self.run.mission = Obj(leg=Obj(speed=.08))
        fusion = dict(ready=True, continuity=True, stationary=True, scan_issue=PARTIAL_REASON,
                      counts=dict(imu=480, encoder=425, wheel=424))
        self.reader.turns = Obj(confirmed=epoch(fusion))
        return dict(trial=True, fusion=fusion, method="TF", anchor_stamp=10.,
                    front_clear=True, amcl_age=42., correction_age=42.354,
                    uncorrected_distance=2.685, uncorrected_turn=1.851,
                    amcl_issue="AMCL 未及时更新", localization_issue="AMCL 未及时更新")

    def test_trial_stops_at_42_7_then_requires_three_distinct_stationary_scores(self):
        data = self.tracking_trial()
        self.time = 42.4
        self.assertTrue(self.tick(**data)["map_verified"])
        for i, score in enumerate((.504, .516, .463)):
            self.matcher.score.return_value = score
            bad = self.tick(v=.08, **data)
            self.assertEqual(bad["map_verified"], i < 2)
            self.assertEqual(bool(trial_gap(bad)), i == 2)
        self.assertEqual(bad["map_recovery_matches"], 0)
        self.assertIn("连续不吻合", bad["trial_hold"])
        self.matcher.score.return_value = .658
        self.assertEqual(self.tick(v=.04, **data)["map_recovery_matches"], 0)
        for stamp, count in ((52.9, 1), (52.9, 1), (53.1, 2), (53.1, 2)):
            held = self.tick(stamp, **data)
            self.assertFalse(held["map_verified"])
            self.assertTrue(trial_gap(held))
            self.assertEqual(held["map_recovery_matches"], count)
        self.matcher.score.return_value = .577
        recovered = self.tick(53.3, **data)
        self.assertTrue(recovered["map_verified"])
        self.assertFalse(trial_gap(recovered))
        self.assertEqual(recovered["tracking"], "ekf")
        for key in ("correction_age", "anchor_stamp", "uncorrected_distance", "uncorrected_turn"):
            self.assertEqual(recovered[key], data[key])
        self.amcl.seed.assert_not_called()

    def test_mismatch_wait_refreshes_amcl_only_at_rest_and_never_hides_ekf_loss(self):
        data = self.tracking_trial()
        self.matcher.score.return_value = .46
        for _ in range(6):
            self.tick(v=.08, **data)
        self.amcl.update.assert_not_called()
        for _ in range(10):
            held = self.tick(**data)
            self.assertFalse(held["map_verified"])
            self.assertTrue(trial_gap(held))
        self.assertTrue(1 <= self.amcl.update.call_count <= 3)
        self.amcl.seed.assert_not_called()
        for change in (dict(anchor_stamp=0.), dict(front_obstacle=True), dict(method="AMCL"),
                       dict(fusion=None), dict(fusion=dict(data["fusion"], ready=False))):
            failed = self.tick(**dict(data, **change))
            self.assertFalse(failed["map_verified"])
            self.assertFalse(trial_gap(failed))
            self.assertTrue(failed["localization_issue"])
        data["fusion"]["counts"]["primary_gap"] = 1
        self.matcher.score.return_value = .88
        interrupted = self.tick(**data)
        self.assertFalse(interrupted["map_verified"])
        self.assertFalse(trial_gap(interrupted))
        self.assertIn("中断", interrupted["localization_issue"])

    def test_interrupted_recovery_needs_three_new_matches(self):
        data = self.tracking_trial()
        self.matcher.score.return_value = .46
        for _ in range(3):
            self.tick(**data)
        self.matcher.score.return_value = .65
        for _ in range(2):
            self.assertTrue(trial_gap(self.tick(**data)))
        self.assertFalse(self.tick(scan_issue="等待连续扫描", **data)["map_verified"])
        for count in (1, 2):
            self.assertEqual(self.tick(**data)["map_recovery_matches"], count)
        self.assertTrue(self.tick(**data)["map_verified"])

    def test_short_tf_skew_then_deadline(self):
        self.tf.lookup_transform.side_effect = LookupError
        self.assertEqual(self.tick()["match_score"], 0.87)
        self.assertFalse(self.tick(pose_age=0.35)["localization_issue"])
        self.assertFalse(self.tick()["localization_issue"])
        for _ in range(5):
            f = self.tick(pose_age=0.35)
        self.assertIn("扫描时刻", f["localization_issue"])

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

    def test_service_failure_fails_closed_but_does_not_poison_new_run(self):
        self.amcl.check.side_effect = RuntimeError()
        for _ in range(8):
            f = self.tick()
        self.assertIn("服务", f["localization_issue"])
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
