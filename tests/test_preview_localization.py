"""Stationary raw G6 observation never grants a launch or alters the drive gate."""

import math
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from telemetry.lidar import g6_issue
from telemetry.matching import RaceMatcher
from telemetry.relocalize import Amcl, Relocation
from telemetry.view import ready
from test_vehicle_runtime import observations


PREVIEW = "/xsysuise_racing/preview/cmd_vel"


class PreviewLocalization(TestCase):
    def setUp(self):
        self.clock = 0.0
        self.frame = observations()
        issue = g6_issue(.1, 0, 1818)
        self.frame.update(scan_issue=issue, amcl_age=.01, localization_issue="",
                          fusion=dict(ready=True, continuity=True, stationary=True,
                                      scan_issue="G6 单圈降级观测，禁止参与融合"))
        self.frame["scan"].update(seq=1, angle=-math.pi, step=math.tau / 1817, issue=issue,
                                  mm=[0, 900, 0] * 606)
        self.ros = Mock()
        self.ros.get_name.return_value = "/operator"
        self.ros.get_param.return_value = True
        self.pubs = {"/amcl_pose":["/amcl"], "/map":["/map_server"],
                     "/fusion/scan":["/race_fusion"], "/fusion/status":["/race_fusion"],
                     "/odometry/filtered":["/race_fusion"], "/scan":["/ydlidar_lidar_publisher"],
                     PREVIEW:["/move_base"]}
        self.subs = {"/initialpose":["/amcl"], "/map":["/amcl"], "/scan":["/amcl"]}
        self.ros.get_master().getSystemState.return_value = (
            1, "", [self.pubs, self.subs, {"/request_nomotion_update":["/amcl"]}])
        self.reader = Obj(ros=self.ros, require_fusion=True, run=Obj(busy=False, unconfirmed=False),
                          snapshot=lambda:self.frame, planner_idle=False, last_status=-math.inf, active_goal=None)
        self.amcl = Amcl.__new__(Amcl)
        self.amcl.ros, self.amcl.reader = self.ros, self.reader
        self.amcl.update = Mock()
        self.amcl.seed = Mock(side_effect=lambda seed, commit, preview: commit(lambda: self.clock))
        self.matcher = Mock()
        self.matcher.score.return_value = .85
        self.loc = Relocation(self.reader, self.amcl, self.matcher, lambda:self.clock)
        self.loc.deadline = 12
        self.loc.result = dict(state="WAITING", purpose="start")
        self.advance(.01)

    def advance(self, dt):
        self.clock += dt
        now = self.clock
        self.frame["scan"]["seq"] += 1
        h = Obj(frame_id="laser_frame", stamp=Obj(to_sec=lambda:now))
        self.reader.last_scan = (h, now, self.frame["scan"])
        self.reader.amcl = (h, now, self.frame["mapped"])

    def test_preview_matched_even_before_move_base_status_never_permits_start(self):
        with patch("telemetry.relocalize.time.sleep", self.advance):
            self.loc._match(0, "start")
        out = self.loc.status()
        self.assertEqual((out["state"], out["preview"], out["matches"]), ("OBSERVED",True,3))
        self.advance(20)
        self.assertEqual(self.loc.status()["state"], "OBSERVED")
        self.assertIn("禁止发车", self.loc.launch_issue(self.frame))
        self.assertFalse(ready(self.frame))
        self.assertEqual(self.amcl.update.call_count, 3)
        self.assertIn("禁止发车", self.loc.launch_issue(observations()))
        self.assertTrue(self.frame["scan"]["issue"])

    def test_fresh_start_seed_after_a_past_gap_in_isolation(self):
        self.frame["fusion"]["continuity"] = False
        self.frame.update(localization_issue="past gap", amcl_issue="")
        self.assertFalse(self.loc._still(self.frame, preview=True))
        with patch("telemetry.relocalize.time.sleep", self.advance):
            self.loc._match(0, "start")
        self.assertEqual(self.loc.status()["state"], "OBSERVED")
        self.assertTrue(self.loc.launch_issue(self.frame))
        self.assertFalse(self.frame["fusion"]["continuity"])
        self.loc.cancel()
        self.assertEqual(self.loc.status()["state"], "IDLE")

    def test_current_after_past_gap_requires_independent_scan_before_seeding(self):
        self.frame["fusion"]["continuity"] = False
        self.frame.update(localization_issue="past gap", amcl_issue="")
        self.matcher.score.return_value = .1
        with patch("telemetry.relocalize.time.sleep", self.advance):
            with self.assertRaisesRegex(ValueError, "当前位姿与激光不吻合"):
                self.loc._match(0, "current")
            self.amcl.seed.assert_not_called()
            self.matcher.score.return_value = .8
            self.loc._match(0, "current")
        self.assertEqual(self.loc.status()["state"], "OBSERVED")
        self.assertEqual(self.amcl.seed.call_args.args[0], self.frame["mapped"])

    def test_prior_gap_cannot_hide_a_bad_amcl_covariance(self):
        self.frame["fusion"]["continuity"] = False
        self.frame.update(localization_issue="past gap", amcl_issue="invalid covariance")
        with patch("telemetry.relocalize.time.sleep", self.advance):
            self.loc._work(0, "start")
        self.assertEqual(self.loc.status()["state"], "FAILED")

    def test_preview_requires_isolation_and_single_scan_source(self):
        self.assertTrue(self.amcl.check(preview=True))
        with self.assertRaises(ValueError):
            self.amcl.check()
        for table, topic, names in (
            (self.subs, PREVIEW, ["/driver"]), (self.pubs, "/cmd_vel", ["/move_base"]),
            (self.pubs, "/scan", ["/other"]), (self.subs, "/scan", []),
            (self.subs, "/fusion/scan", ["/amcl"]), (self.pubs, "/amcl_pose", ["/other"]),
            (self.pubs, "/xsysuise_racing/planner/cmd_vel", ["/move_base"]),
        ):
            with patch.dict(table, {topic:names}), self.assertRaises(ValueError):
                self.amcl.check(preview=True)
        del self.pubs[PREVIEW]
        self.subs["/scan"] = []
        self.subs["/fusion/scan"] = ["/amcl"]
        self.assertFalse(self.amcl.check())
        self.assertFalse(self.loc._still(self.frame))

    def test_preview_rejects_bad_timing_motion_fusion_and_unsafe_map(self):
        self.assertTrue(self.loc._still(self.frame, preview=True))
        for updates in (dict(v=.03), dict(w=.15), dict(odom_age=.4), dict(scan_age=.9),
                        dict(preview=False), dict(grid="wrong"),dict(scan_issue="unknown")):
            self.assertFalse(self.loc._still(dict(self.frame, **updates), preview=True))
        for field in ("ready","continuity","stationary"):
            with patch.dict(self.frame["fusion"], {field:False}):
                self.assertFalse(self.loc._still(self.frame, preview=True))
        for updates in (dict(mm=[800]*1818), dict(mm=[800]*360), dict(step=.05), dict(angle=0)):
            with patch.dict(self.frame["scan"], updates):
                self.assertFalse(self.loc._still(self.frame, preview=True))

    def test_only_preview_scores_actual_endpoints_with_missing_directions(self):
        matcher = RaceMatcher.__new__(RaceMatcher)
        matcher.x0, matcher.y0, matcher.res = -2, -2, .05
        matcher.width = matcher.height = 80
        matcher.free = bytearray([1]) * 6400
        matcher.near = bytearray(6400)
        pose = [0,0,0]
        scan = self.frame["scan"]
        for i, distance in enumerate(scan["mm"]):
            if distance:
                a = scan["angle"] + scan["step"] * i
                matcher.near[matcher._index(.9 * math.cos(a), .9 * math.sin(a))] = 1
        self.assertEqual(matcher.score(pose, scan), 0.)
        self.assertEqual(matcher.score(pose, scan, preview=True), 1.)
        self.assertEqual(matcher.score(pose, dict(scan, mm=[0]*1818), preview=True), 0.)

    def test_lost_preview_graph_or_repeated_frame_cannot_finish(self):
        def change(dt):
            self.advance(dt)
            if self.amcl.update.call_count >= 3:
                self.subs[PREVIEW] = ["/unsafe"]
        with patch("telemetry.relocalize.time.sleep", change):
            self.loc._work(0, "start")
        self.assertEqual(self.loc.status()["state"], "FAILED")

    def test_preview_never_counts_repeated_scan(self):
        def repeat(dt):
            self.advance(dt)
            self.frame["scan"]["seq"] = 1
        with patch("telemetry.relocalize.time.sleep", repeat):
            self.loc._work(0, "start")
        self.assertEqual(self.loc.status()["state"], "FAILED")
        self.assertEqual(self.matcher.score.call_count, 1)
