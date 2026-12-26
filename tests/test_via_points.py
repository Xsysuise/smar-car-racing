"""Exercise TEB's path adapter, including frame conversion, without connecting ROS."""

import math
import sys
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course, move_base
from competition.mission import Mission
from competition.rehearsal import Rehearsal
from competition.via import TOPIC, RosViaPoints, Window


class RouteTests(TestCase):
    def test_both_bays_and_both_directions_roll_forward(self):
        for bay in "AB":
            for leg, path in zip(course.course(bay), course.traces(bay)):
                cfg = move_base.profile(leg)
                self.assertTrue(cfg["via_points_ordered"])
                self.assertLess(cfg["global_plan_viapoint_sep"], 0)
                self.assertEqual(cfg["weight_viapoint"] > 0, not leg.axis_limit)
                if leg.axis_limit:
                    continue
                guide = Window(leg, cfg["max_global_plan_lookahead_dist"])
                self.assertEqual(guide.path, path)
                self.assertTrue(guide.ahead(path[0]), leg.key)
                for knot, _ in leg.via:
                    self.assertTrue(any(knot.distance(p) < 1e-7 for _, p in guide.samples))
                for i in range(0, len(path), 12):
                    pose = path[i]
                    points = guide.ahead(pose)
                    indices = [path.index(p) for p in points]
                    self.assertEqual(indices, sorted(set(indices)))
                    for index, point in zip(indices, points):
                        self.assertGreater(index, i)
                        self.assertLess(point.distance(pose), guide.horizon)
                        along = ((point.x - pose.x) * math.cos(pose.yaw)
                                 + (point.y - pose.y) * math.sin(pose.yaw))
                        self.assertGreater(along * leg.speed, 0)
                self.assertFalse(guide.ahead(path[-1]))
                self.assertFalse(guide.ahead(path[-10]))  # A correction never restores old points.

    def test_replan_near_midpoint_and_detour(self):
        leg = course.course("A")[0]
        guide = Window(leg, 1.6)
        self.assertFalse(guide.ahead(course.Pose(0, 0, 0)))
        halfway = len(guide.path) // 2
        remaining = guide.ahead(guide.path[halfway])
        self.assertTrue(remaining)
        self.assertTrue(all(guide.path.index(p) > halfway for p in remaining))


def pose_msg():
    return Obj(header=Obj(), pose=Obj(position=Obj(), orientation=Obj()))


class AdapterTests(TestCase):
    def setUp(self):
        self.leg = course.course("A")[0]
        self.position = self.leg.start
        self.ros = Mock()
        self.ros.get_param.return_value = "odom"
        self.ros.get_time.return_value = 100.1
        self.ros.get_master().getSystemState.return_value = (
            1, "", ([], [(TOPIC, ["/move_base"])], [])
        )
        self.stamp = Obj(to_sec=lambda: 100.0)
        self.ros.Time.now.return_value = self.stamp
        self.pub = self.ros.Publisher.return_value
        self.pub.get_num_connections.return_value = 1
        self.tf, self.client = Mock(), Mock()
        self.tf.lookup_transform.side_effect = self.lookup
        modules = {
            "rospy": self.ros,
            "geometry_msgs.msg": Obj(PoseStamped=pose_msg),
            "nav_msgs.msg": Obj(Path=lambda: Obj(header=Obj(), poses=[])),
            "move_base_msgs.msg": Obj(MoveBaseGoal=lambda: Obj(target_pose=pose_msg())),
        }
        mocks = patch.dict(sys.modules, modules)
        mocks.start()
        self.addCleanup(mocks.stop)

    def lookup(self, parent, child, stamp):
        if (parent, child) == ("map", "base_footprint"):
            p = self.position
        else:
            self.assertEqual((parent, child, stamp), ("odom", "map", self.stamp))
            p = course.Pose(1.0, 2.0, math.pi / 2)
        q = Obj(x=0, y=0, z=math.sin(p.yaw / 2), w=math.cos(p.yaw / 2))
        return Obj(header=Obj(stamp=self.stamp), transform=Obj(translation=p, rotation=q))

    def path(self):
        return self.pub.publish.call_args.args[0]

    def test_exact_tf_and_action_lifecycle(self):
        via = RosViaPoints(self.tf)
        nav = move_base.MoveBase(self.client, lambda *args: True, via)
        with patch.object(course, "CALIBRATED", True):
            nav.send(self.leg)
        self.assertFalse(self.ros.Publisher.call_args.kwargs["latch"])
        self.assertEqual(self.path().header.frame_id, "odom")
        for msg, (_, p) in zip(self.path().poses, via.window.samples):
            self.assertEqual(msg.header.frame_id, "odom")
            self.assertAlmostEqual(msg.pose.position.x, 1 - p.y)
            self.assertAlmostEqual(msg.pose.position.y, 2 + p.x)
        self.assertTrue(self.path().poses)
        self.client.get_state.return_value = 1
        self.assertEqual(nav.result(), "ACTIVE")
        self.assertEqual(self.pub.publish.call_count, 2)
        nav.cancel()
        self.client.cancel_goal.assert_called_once()
        self.assertEqual(self.path().poses, [])
        nav.result()  # Cancellation pending. Do not reattach the old path.
        self.assertEqual(self.pub.publish.call_count, 3)
        self.client.get_state.return_value = 2
        self.assertEqual(nav.result(), "CANCELLED")
        nav.close()
        self.pub.unregister.assert_called_once()

    def test_terminal_status_and_guarded_straights_clear_hints(self):
        via = RosViaPoints(self.tf)
        nav = move_base.MoveBase(self.client, lambda *args: True, via)
        with patch.object(course, "CALIBRATED", True):
            nav.send(self.leg)
        self.client.get_state.return_value = 3
        self.assertEqual(nav.result(), "SUCCEEDED")
        self.assertFalse(self.path().poses)
        for leg in course.course("B"):
            if leg.axis_limit:
                via.start(leg, 1.6)
                self.assertFalse(self.path().poses)
                self.assertIsNone(via.window)

    def test_interrupt_during_setup_or_bad_tf_never_sends(self):
        via = RosViaPoints(self.tf)
        nav = move_base.MoveBase(self.client, lambda *args: True, via)
        with patch.object(course, "CALIBRATED", True):
            nav.permitted = Mock(side_effect=[True, True, False])
            with self.assertRaises(RuntimeError):
                nav.send(self.leg)
            self.assertFalse(self.path().poses)
            nav.permitted = lambda: True
            self.ros.get_time.return_value = 101.0
            with self.assertRaises(RuntimeError):
                nav.send(self.leg)
            self.ros.get_time.return_value = 100.2
            self.pub.get_num_connections.return_value = 0
            with self.assertRaises(RuntimeError):
                nav.send(self.leg)
        self.client.send_goal.assert_not_called()

    def test_wait_for_actual_teb_connection_and_release_failed_start(self):
        self.pub.get_num_connections.side_effect = [0, 0, 1]
        with patch("competition.via.time.sleep") as wait:
            via = RosViaPoints(self.tf)
            self.assertEqual(wait.call_count, 2)
        self.pub.get_num_connections.side_effect = None
        self.pub.get_num_connections.return_value = 0
        with self.assertRaises(RuntimeError):
            via.start(self.leg, 1.6)
        via.clear()
        self.assertIsNone(via.window)
        with patch("competition.via.time.monotonic", side_effect=[0., 1.2]):
            with self.assertRaisesRegex(RuntimeError,"连接超时"):
                RosViaPoints(self.tf)
        self.pub.unregister.assert_called_once()

    def test_no_other_writer_or_missing_subscriber(self):
        for graph in (([], [], []), ([(TOPIC, ["/other"])], [(TOPIC, ["/move_base"])], [])):
            self.ros.get_master().getSystemState.return_value = (1, "", graph)
            with self.assertRaises(RuntimeError):
                RosViaPoints(self.tf)
        self.ros.Publisher.assert_not_called()

    def test_five_reverse_legs_roll_and_clear_between_directions(self):
        self.ros.get_param.return_value = "map"
        for bay in "AB":
            via = RosViaPoints(self.tf)
            nav = move_base.MoveBase(self.client, lambda *args: True, via)
            legs, traces = course.course(bay)[5:12], course.traces(bay)[5:12]
            self.assertEqual([leg.key for leg in legs], [
                "island", "inner", "gate", "turn", "align", "park", "exit",
            ])
            # Same adapter from the turnaround through five reverse goals to
            # the first forward goal. Every point lies on this leg's trace.
            for leg, path in zip(legs, traces):
                self.assertIsNone(via.window)
                self.position = path[0]
                with patch.object(course, "CALIBRATED", True):
                    nav.send(leg)
                self.client.get_state.return_value = 1
                by_xy = {(p.x, p.y): i for i, p in enumerate(path)}
                windows = set()
                for i, self.position in enumerate(path):
                    self.assertEqual(nav.result(), "ACTIVE")
                    indices = tuple(by_xy[p.pose.position.x, p.pose.position.y]
                                    for p in self.path().poses)
                    self.assertEqual(indices, tuple(sorted(set(indices))))
                    self.assertTrue(all(k > i for k in indices))
                    windows.add(indices)
                self.assertFalse(self.path().poses)
                if leg.axis_limit:
                    self.assertEqual(windows, {()})
                else:
                    self.assertGreater(len(windows), 2)
                self.client.get_state.return_value = 3
                self.assertEqual(nav.result(), "SUCCEEDED")
                self.assertIsNone(via.window)
                self.assertFalse(self.path().poses)
            nav.close()

    def test_off_track_empties_then_resumes_ahead_only(self):
        leg = course.course("B")[8]
        self.position = leg.start
        via = RosViaPoints(self.tf)
        via.start(leg, 1.1)
        self.assertTrue(self.path().poses)
        self.position = via.window.path[len(via.window.path) // 2]
        via.refresh()
        midpoint = via.window.progress
        remaining = self.path().poses
        self.assertTrue(remaining)
        self.position = course.Pose(9, -9, 0)
        via.refresh()
        self.assertFalse(self.path().poses)
        self.assertEqual(via.window.progress, midpoint)
        self.position = via.window.path[len(via.window.path) // 2]
        via.refresh()
        self.assertEqual(self.path().poses, remaining)

    def test_unsupported_frame_and_invalid_live_transform(self):
        self.ros.get_param.return_value = "base_link"
        with self.assertRaises(RuntimeError):
            RosViaPoints(self.tf)
        self.ros.get_param.return_value = "odom"
        for invalid in ({"x": 0.1}, {"w": float("nan")}, {"w": 0}):
            via = RosViaPoints(self.tf)
            self.tf.lookup_transform.side_effect = self.lookup
            self.client.reset_mock()
            nav = move_base.MoveBase(self.client, lambda *args: True, via)
            mission = Mission("A", nav)
            reading = Rehearsal("A").car.observe()
            with patch.object(course, "CALIBRATED", True):
                mission.start(0, reading)
            self.assertTrue(self.path().poses)
            self.client.get_state.return_value = 1
            bad = self.lookup("odom", "map", self.stamp)
            vars(bad.transform.rotation).update(invalid)
            self.tf.lookup_transform.side_effect = [
                self.lookup("map", "base_footprint", 0), bad,
            ]
            mission.tick(0.1, reading)
            self.assertEqual(mission.state, "STOPPING")
            self.client.cancel_goal.assert_called_once()
            self.assertIsNone(via.window)
            self.assertFalse(self.path().poses)
            nav.close()
