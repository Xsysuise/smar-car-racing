"""Offline dashboard contract tests. No network or ROS required."""

from math import degrees
from unittest import TestCase
from unittest.mock import patch

from competition import course
from console.race import Desk, geometry


class DeskTests(TestCase):
    def setUp(self):
        self.clock = 0.0
        self.desk = Desk(lambda: self.clock)

    def send(self, name, **options):
        return self.desk.command(dict(action=name, revision=self.desk.revision, **options))

    def start(self, bay="A", scenario="normal"):
        return self.send("start", bay=bay, scenario=scenario, rate=5)

    def test_pause_resume_refresh(self):
        self.assertEqual(self.send("rate", rate=20)["rate"], 20)
        self.start()
        self.clock = 1.0
        self.assertEqual(self.desk.state()["current"]["time"], 5.0)
        pause = self.send("pause")
        self.clock += 100.0
        self.assertEqual(self.desk.state(), pause)
        self.send("rate", rate=2)
        self.send("resume")
        self.clock += 0.5
        self.assertEqual(self.desk.state()["current"]["time"], 6.0)
        self.clock += 500.0
        self.assertEqual(self.desk.state()["current"]["state"], "FINISHED")
        self.assertEqual(len(self.desk.state()["history"]), 1)

    def test_advance_and_abort(self):
        self.start("B")
        d = self.send("next")
        self.assertTrue(d["paused"])
        self.assertEqual(d["current"]["index"], 1)
        self.assertEqual(self.send("abort")["current"]["state"], "ABORTED")
        self.assertIsNone(self.send("reset")["current"])

    def test_guard_and_stale_tabs(self):
        self.start()
        with self.assertRaises(ValueError):
            self.start()
        with self.assertRaises(ValueError):
            self.desk.command({"action": "abort", "revision": 0})
        for action in ("reset", "drive", "live", "resume"):
            with self.assertRaises(ValueError):
                self.send(action)
        for speed in (0, True, 900, "2"):
            with self.assertRaises(ValueError):
                self.send("rate", rate=speed)
        with self.assertRaises(ValueError):
            self.send("finish", ros=True)
        self.assertEqual(self.desk.number, 1)

    def test_history_and_export(self):
        for mode in ("normal", "scan", "detour", "slip"):
            self.start("A", mode)
            self.send("finish")
            self.send("reset")
        export = self.desk.export()
        self.assertEqual(export["mode"], "offline")
        self.assertEqual([x["number"] for x in export["rounds"]], [4, 3, 2])
        self.assertEqual([x["state"] for x in export["rounds"]], ["FAILED", "FINISHED", "FAILED"])
        self.assertTrue(export["rounds"][0]["events"])

    def test_unavailable_map(self):
        for error, code in ((FileNotFoundError, "missing"), (ValueError, "mismatch")):
            with patch("competition.check_map.read_map", side_effect=error):
                plan = geometry()
            self.assertEqual(plan["map"], code)
            self.assertFalse(plan["walls"])
            self.assertFalse(plan["verification"])
            self.assertEqual(len(plan["routes"]["B"]), 13)

    def test_course_markers_and_heading(self):
        with patch("competition.check_map.read_map", side_effect=FileNotFoundError):
            plan = geometry()
        self.assertEqual(plan["start"], course.START.pixel())
        self.assertAlmostEqual(plan["startHeading"], degrees(course.START.yaw))
        for bay in "AB":
            legs = course.course(bay)
            goals = {leg.key: leg.target for leg in legs}
            marks = plan["markers"][bay]
            for key in ("load", "unload", "inner", "park"):
                self.assertEqual(marks[key], goals[key].pixel())
            for centre, start, end in zip(marks["ramp"], goals["entry"].pixel(), goals["cross"].pixel()):
                self.assertAlmostEqual(centre, (start + end) / 2)
            self.assertEqual(
                [leg["world"] for leg in plan["routes"][bay]],
                [(leg.target.x, leg.target.y) for leg in legs],
            )
