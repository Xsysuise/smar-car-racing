"""No ROS imports or hardware access."""

import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from car_packages.scorpio_web_teleop.scripts import g6_partial as g6


class Echoes(unittest.TestCase):
    def test_cloud_axis_and_range(self):
        for tick, value in [(0, 2000), (64*90, 1100), (64*180, 400), (64*270, 2050), (64*359.9, 640)]:
            bearing = g6.bearing_ticks(tick, value)
            x, y, z = next(g6.points([(bearing, value/2000)]))
            self.assertAlmostEqual(math.hypot(x, y), value/2000)
            self.assertEqual(z, 0.0)
            angle = g6.project(tick, value)*math.tau/(g6.BEAMS-1) - math.pi
            self.assertLessEqual(abs(math.remainder(angle-math.atan2(y,x), math.tau)),
                                 math.pi/(g6.BEAMS-1))

    def test_colliding_samples_survive_only_in_cloud(self):
        turn = g6.Turns()
        list(turn.feed(50, 1, [2000, 1999, 0, 32001], .01))
        self.assertEqual(len(turn.echoes), 2)
        self.assertEqual(turn.valid, 1)
        self.assertAlmostEqual(max(turn.ranges), .9995)
        self.assertEqual(len(list(g6.points(turn.echoes))), 2)
        turn.reset(2.0)
        self.assertEqual(turn.echoes, [])

    def test_both_observation_profiles_are_readback_only(self):
        launch = Path(g6.__file__).parent.parent / "launch/g6_lidar.launch"
        sdk, partial = ET.parse(launch).findall("./group/node")
        self.assertEqual(sdk.get("unless"), partial.get("if"))
        self.assertIn("'partial7'", partial.get("if"))
        self.assertEqual(partial.find("param[@name='partial_scan']").get('value'), "true")
        self.assertIn("740", partial.find("param[@name='rotation_setting']").get("value"))
