import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from chassis.lab import follow, rear_curve
from chassis.model import Chassis, QUANTUM, gear, propagate
from competition import course

ROOT = Path(__file__).resolve().parents[1]


class DriveChecks(unittest.TestCase):
    def test_no_direct_velocity_output(self):
        launch = ROOT / "car_packages/scorpio_web_teleop/launch/race_navigation.launch"
        planner = ET.parse(launch).find(".//node[@name='move_base']")
        routes = planner.findall("remap[@from='/cmd_vel']")
        self.assertEqual(len(routes), 2)
        self.assertEqual({r.get("if"): r.get("to") for r in routes}, {
            None: "/xsysuise_racing/preview/cmd_vel",
            "$(arg enable_drive)": "/xsysuise_racing/planner/cmd_vel",
        })
        self.assertEqual(routes[0].get("unless"), "$(arg enable_drive)")

    def test_real_float_truncation_and_braking(self):
        model = Chassis()
        self.assertEqual([gear(x) for x in (0.04, -0.07, 0.10, 0.13, 0.14)], [1, -3, 4, 6, 6])
        self.assertAlmostEqual(model.predict(-0.10, 0).speed, -4 * QUANTUM)
        self.assertAlmostEqual(model.brake_distance(-0.15), 0.015 + 0.15**2 / 0.60)
        for x in (0, 0.019, -0.02):
            self.assertEqual(model.compensate(x, 0.1), (0., 0.))
        with self.assertRaises(ValueError):
            gear(math.inf)

    def test_incomplete_or_faster_calibration(self):
        model = Chassis(measured=((4, 0.111), (3, 0.080)))
        cmd = model.compensate(0.10, 0.14)
        self.assertLess(cmd[0], 0.10)
        self.assertEqual(model.predict(*cmd).speed, 0.080)
        with self.assertRaises(ValueError):
            model.compensate(-0.1, 0.)
        for pairs in (((4, -0.1),), ((4, 0.1), (4, 0.14))):
            with self.assertRaises(ValueError):
                Chassis(measured=pairs)

    def test_signed_arc_and_direction(self):
        pose = propagate((0., 0., 0.), 0.1, 0.3, 1.)
        self.assertGreater(pose[1], 0)
        for component in propagate(pose, -0.1, 0.3, 1.):
            self.assertAlmostEqual(component, 0.)
        self.assertLess(Chassis().predict(-0.1, 0.1).steer, 0)

    def test_nominal_preview(self):
        for bay in "AB":
            start = course.START
            for leg in course.course(bay):
                path = rear_curve(start, leg)
                poses = list(follow(Chassis(), path, leg.speed))
                self.assertAlmostEqual(poses[0].distance(start), 0.0)
                self.assertLess(poses[-1].distance(leg.target), leg.axis_limit or leg.tolerance)
                self.assertLess(poses[-1].error(leg.target), leg.heading)
                start = leg.target

    @unittest.skipUnless((course.check_map.MAP_DIR / "map.yaml").exists(), "需本机期末图")
    def test_continuous_mission_and_rear_dropout(self):
        from chassis.trial import simulate
        free = course.check_map.read_map()[3]
        for bay in "AB":
            trial = simulate(bay, free)
            self.assertEqual(trial["state"], "FINISHED")
            self.assertEqual(trial["hits"], 0)
            self.assertEqual(len(trial["legs"]), 13)
            self.assertLess(trial["elapsed_s"], 300)
            self.assertAlmostEqual(trial["reverse_parking_m"], -trial["legs"][10]["distance_m"])
            self.assertTrue(all(leg["distance_m"] < 0 for leg in trial["legs"][6:11]))
            dropout = simulate(bay, free, fault="rear")
            self.assertEqual((dropout["last"], dropout["state"]), ("turn", "FAILED"))
            self.assertEqual(dropout["final_speed"], 0.)
