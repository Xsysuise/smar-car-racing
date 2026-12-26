"""The ramp is against the inner wall. Grid clearance alone says nothing about wheel support."""

from dataclasses import replace
from math import pi
from unittest import TestCase, skipUnless

from competition import check_map, course
from competition.register import margins
from competition.rehearsal import Rehearsal


class RampTests(TestCase):
    def test_inner_offset_is_shared_by_both_bays(self):
        for bay in "AB":
            entry, exit_ = course.course(bay)[1:3]
            self.assertAlmostEqual(entry.target.y - course.RAMP_LANE_Y, 0.21)
            self.assertEqual(entry.target.x, course.REFERENCE[5].x)
            self.assertEqual(exit_.target.x, course.REFERENCE[6].x)
            midpoint = (course.REFERENCE[5].y + course.REFERENCE[6].y) / 2
            self.assertLess(abs(entry.target.y - midpoint), 0.012)
            self.assertLess(entry.target.y, course.START.y)
            self.assertEqual(entry.target.y, exit_.target.y)
            self.assertGreater(entry.target.x, exit_.target.x)
            self.assertEqual(entry.target.yaw, pi)
            self.assertEqual(entry.target.yaw, exit_.target.yaw)
            self.assertLessEqual(entry.tolerance, course.RAMP_LATERAL_LIMIT)
            self.assertLessEqual(entry.heading, exit_.heading)

    @skipUnless((check_map.MAP_DIR / "map.yaml").exists(), "本机期末图")
    def test_grid_clearance_along_inner_line(self):
        free = check_map.read_map()[3]
        path = course.traces("B")[2]
        inner, outer = margins(path, free)
        self.assertAlmostEqual(inner, 0.065)
        self.assertGreater(outer, inner)
        self.assertLess(course.RAMP_LATERAL_LIMIT, inner)
        self.assertFalse(course.CALIBRATED)

    def test_ramp_error_exits_before_unloading(self):
        for errors in (dict(y=course.RAMP_Y + 0.04), dict(yaw=pi - 0.06)):
            run = Rehearsal("B")
            while run.mission.leg.key != "cross" and run.steps < 1500:
                run.step()
            self.assertEqual(run.mission.leg.key, "cross")
            run.car.pose = replace(run.car.pose, **errors)
            run.mission.tick((run.steps + 1) / 10, run.car.observe())
            self.assertEqual(run.mission.state, "STOPPING")
            self.assertEqual(run.car.cancel_count, 1)
            self.assertIn("偏离坡道", run.mission.reason)
