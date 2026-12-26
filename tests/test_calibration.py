"""V4-derived goals must agree with the offline and planner representations."""

from math import cos, sin
from unittest import TestCase, skipUnless

from competition import baseline, course, verify_reference


class CalibrationTests(TestCase):
    def test_station_mapping_and_reverse_geometry(self):
        ref = baseline.REFERENCE
        self.assertEqual(course.START, ref[1])
        for bay in "AB":
            legs, paths = course.course(bay), course.traces(bay)
            self.assertIn(ref[2], paths[0])
            self.assertIn(ref[4], paths[1])
            for i, n in ((0, 3), (3, 7), (4, 8), (5, 9), (6, 10), (7, 11), (8, 12), (12, 1)):
                self.assertEqual(legs[i].target, ref[n])
            self.assertNotEqual(legs[10].target, ref[13])
            for leg, path in [*zip(legs, paths), (legs[6], course.detour())]:
                for a, b in zip(path, path[1:]):
                    along = (b.x - a.x) * cos(a.yaw) + (b.y - a.y) * sin(a.yaw)
                    self.assertGreater(along * leg.speed, 0, leg.key)
        self.assertFalse(course.CALIBRATED)

    @skipUnless(
        verify_reference.DATA.is_dir() and verify_reference.FIT.is_file()
        and (course.check_map.MAP_DIR / "map.yaml").exists(),
        "requires private reference and course maps",
    )
    def test_raw_projection_is_not_the_driving_path(self):
        poses, marks = verify_reference.load_reference(verify_reference.DATA)
        free = course.check_map.read_map()[3]
        self.assertTrue(course.overlaps(poses[marks[-1]], free))
        self.assertEqual(sum(course.overlaps(p, free) for p in poses), 326)
        for bay in "AB":
            self.assertFalse(course.overlaps(course.course(bay)[10].target, free))
