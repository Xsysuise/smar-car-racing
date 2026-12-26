"""Exercise the resident poll path without a ROS graph."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch
from math import pi

from telemetry.lidar import g6_issue
from telemetry.navigation import Run
from telemetry.view import Controller
from test_vehicle_runtime import observations


class TrialPoll(TestCase):
    def setUp(self):
        self.now = 1.
        clock = patch("telemetry.navigation.time.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.planner = Mock()
        self.planner.nav.result.return_value = "ACTIVE"
        self.run = Run(lambda: self.planner)
        self.run.resident = True
        self.frame = dict(observations(), trial=True, route="team",
                          scan=dict(seq=2, mount=[0, 0, 0], angle=-pi, step=2*pi/1817,
                                    mm=[1000, 0]*909, issue=g6_issue(.1, 0, 1818)))
        self.request = dict(id="trial", bay="A", launch=True, trial=True)
        self.run.step(self.request, self.frame, 0., True)
        reader = SimpleNamespace(run=self.run, shared=None, travel=0.)
        self.controller = Controller(reader, True, Mock(), Mock())
        self.controller.autonomous = True
        self.controller.request = self.request
        self.run.check_sensors = lambda _: True

    def tick(self, **updates):
        self.now = round(self.now + .1, 3)
        self.controller.sample = lambda _: dict(self.frame, **updates)
        self.controller.poll()
        return self.run.status

    def test_refresh_recovers_same_goal(self):
        for issue in [dict(odom_age=.45),
                      dict(scan_issue="分段试车等待新鲜的编码器、IMU 与 G6 单圈回执", odom_age=.29),
                      dict(scan_issue="G6 单圈数据不可用或过期", scan_age=.79),
                      dict(costmap=False, costmap_age=.81),
                      dict(mapped=None, localization_issue="缺少融合地图变换")]:
            self.assertIn("trial_hold", self.tick(**issue))
            self.assertFalse(self.run.permitted())
        self.planner.nav.result.assert_not_called()
        self.assertEqual(self.tick()["state"], "NAVIGATING")
        self.assertTrue(self.run.permitted())
        self.planner.nav.send.assert_called_once()
        self.planner.nav.cancel.assert_not_called()

    def test_persistent_gap_and_loss_of_control_are_distinct(self):
        for _ in range(6):
            status = self.tick(costmap=False, costmap_age=.8)
        self.assertIn("避障地图过期", status["detail"])
        self.assertNotIn("人工终止", status["detail"])
        self.planner.nav.cancel.assert_called_once()

    def test_lost_grant_is_not_a_sensor_hold(self):
        self.tick(costmap=False, costmap_age=.8)
        self.run.authorized = lambda _: False
        self.assertIn("控制授权失效", self.tick()["detail"])
        self.planner.nav.cancel.assert_called_once()

    def test_wrong_source_does_not_wait(self):
        scan = dict(self.frame["scan"], issue="G6 单圈来源或时序不符")
        state = self.tick(scan=scan, scan_issue="G6 单圈数据不可用或过期")
        self.assertIn("来源", state["detail"])
        self.planner.nav.cancel.assert_called_once()
