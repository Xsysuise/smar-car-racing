"""No ROS, network or hardware. Exercise the actual control thread with fake IO."""

import math
import threading
import time
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from telemetry.navigation import GRID, TEB, Run, blockers
from telemetry.quality import axis_issue, corridor_clear, map_issue, planar_covariance
from telemetry.runtime import VehicleLoop
from telemetry.view import Controller, Reader, manual_ready, topology


def observations():
    return dict(
        grid=GRID, odom=[0, 0, 0], v=0.0, w=0.0, odom_age=0.01,
        scan_age=0.02, pose_age=0.02, calibrated=True, costmap=True,
        mapped=[course.START.x, course.START.y, course.START.yaw],
        scan=dict(mount=[0, 0, 0], angle=-math.pi, step=math.pi/180, mm=[900]*360),
        bridge=True, planner=True, global_planner=True, teb=True,
        exclusive=True, conflict=False, front_clear=True, rear_clear=True,
    )


class VehicleTimer(TestCase):
    def setUp(self):
        flag = patch.object(course, "CALIBRATED", True)
        flag.start()
        self.addCleanup(flag.stop)
        self.planner = Mock()
        self.planner.nav.result.return_value = "ACTIVE"
        self.run = Run(lambda: self.planner)
        self.reader = Obj(run=self.run, shared=None, travel=0)
        self.c = Controller(self.reader, True, Mock(), Mock())
        self.frame = observations()
        self.c.sample = lambda refresh: self.frame.copy()
        self.auto = dict(manual=False, mission=dict(id="a", launch=True, bay="B"))

    def test_periodic_poll_uses_new_vehicle_frame_without_keyboard_input(self):
        self.c.last = time.monotonic()
        self.c.step(self.auto)
        self.assertTrue(self.planner.nav.permitted())
        self.frame["front_clear"] = False
        self.c.poll()
        self.assertEqual(self.run.mission.state, "STOPPING")
        self.planner.nav.cancel.assert_called_once()

    def test_timer_never_renews_heartbeat_or_replays_manual_key(self):
        with patch("time.monotonic", return_value=12.0) as clock:
            self.c.last = 11.9
            self.c.step(self.auto)
            due = self.run.deadline
            clock.return_value = 12.2
            self.c.poll()
            self.assertEqual(self.run.deadline, due)
            clock.return_value = 12.46
            self.c.poll()
            self.planner.nav.cancel.assert_called_once()
        r = Obj(run=Run(), shared=None, travel=0)
        pub = Mock()
        controls = Controller(r, True, lambda *a, **kw: pub, lambda: Obj(linear=Obj(), angular=Obj()))
        controls.sample = lambda refresh: observations()
        controls.last = time.monotonic()
        controls.step(dict(manual=True, key="w"))
        controls.poll()
        pub.publish.assert_called_once()
        controls.step(dict(manual=True, key=""))
        self.assertEqual(pub.publish.call_args[0][0].linear.x, 0.0)

    def test_ssh_stall_does_not_stall_timer_or_renew_lease(self):
        sent, cancelled = threading.Event(), threading.Event()
        self.planner.nav.send.side_effect = lambda leg: sent.set()
        self.planner.nav.cancel.side_effect = cancelled.set
        loop = VehicleLoop(self.c)
        loop.start()
        self.addCleanup(loop.close)
        loop.exchange({})
        self.assertEqual(loop.exchange(self.auto)["mission"]["state"], "STARTING")
        self.assertTrue(sent.wait(0.8))
        self.assertTrue(cancelled.wait(0.9))
        self.assertFalse(self.planner.nav.permitted())
        self.planner.nav.send.assert_called_once()

    def test_delayed_planner_is_discarded_after_manual_takeover(self):
        release, discarded = threading.Event(), threading.Event()
        self.planner.close.side_effect = discarded.set
        self.run.factory = lambda: (release.wait(1.5), self.planner)[1]
        self.run.background = True
        self.c.last = time.monotonic()
        self.c.step(self.auto)
        self.assertTrue(self.run.pending)
        self.c.step(dict(manual=True, key=""))
        self.assertEqual(self.run.status["state"], "ABORTED")
        release.set()
        self.assertTrue(discarded.wait(0.5))
        self.c.poll()
        self.planner.nav.send.assert_not_called()

    def test_watchdog_revokes_while_fsm_busy(self):
        self.c.last = time.monotonic()
        self.c.step(self.auto)
        self.planner.nav.sent = True
        self.run.deadline = 0
        with self.run.lock:
            other = threading.Thread(target=self.run.watchdog)
            other.start()
            other.join(timeout=0.3)
            self.assertFalse(other.is_alive())
            self.assertFalse(self.planner.nav.permitted())
            self.planner.client.cancel_goal.assert_called_once_with()

    def test_rpc_crossing_deadline_cannot_grant_permission(self):
        self.c.last = time.monotonic()
        self.c.step(self.auto)

        def late(leg):
            self.run.deadline = 0
            return True

        self.run.check_sensors = late
        self.assertFalse(self.planner.nav.permitted())


class SensorConfidence(TestCase):
    def test_bad_covariance_and_stale_scan_match_cannot_ride_fresh_tf(self):
        cov = [0.0] * 36
        self.assertIsNone(planar_covariance(cov))
        cov[0] = cov[7] = cov[35] = 0.0001
        valid = planar_covariance(cov)
        self.assertFalse(map_issue(0.1, valid, 0, 0))
        self.assertTrue(map_issue(0.1, valid, 0.11, 0))
        self.assertTrue(map_issue(0.1, valid, 0, 0.16))
        ros = Obj(get_time=lambda: 10.0)
        reader = Reader(ros, None)
        reader.transform = lambda *a: ([1, 0, 0], 10.0)
        first = reader.snapshot()
        self.assertEqual(first["method"], "TF")
        self.assertTrue(first["localization_issue"])
        pose = Obj(position=Obj(x=1, y=0), orientation=Obj(x=0, y=0, z=0, w=1))
        msg = Obj(
            header=Obj(stamp=Obj(to_sec=lambda: 9.9), frame_id="map"),
            pose=Obj(pose=pose, covariance=cov),
        )
        reader.localize(msg)
        self.assertFalse(reader.snapshot()["localization_issue"])
        reader.distance = 0.2
        reader.localize(msg)  # repeated stamp is not another measurement
        self.assertTrue(reader.snapshot()["localization_issue"])
        cov[1] = cov[6] = 0.003
        self.assertIsNone(planar_covariance(cov))
        cov[1] = float("nan")
        self.assertIsNone(planar_covariance(cov))

    def test_axis_projects_covariance_and_independent_clearance(self):
        leg = next(x for x in course.course("A") if x.key == "cross")
        self.assertFalse(axis_issue([0.05, 0, 0, 0.0001, 0, 0.0001], leg))
        self.assertTrue(axis_issue([0.0001, 0, 0, 0.05, 0, 0.0001], leg))
        scan = observations()["scan"]
        self.assertTrue(corridor_clear(scan, 1))
        scan["mm"][180] = 310
        self.assertFalse(corridor_clear(scan, 1))
        self.assertTrue(corridor_clear(scan, -1))
        scan["mm"][150:210] = [0] * 60
        self.assertFalse(corridor_clear(scan, 1))
        self.assertTrue(corridor_clear(scan, -1))

    def test_foreign_via_topic_only_blocks_autonomy(self):
        ros = Mock()
        ros.get_name.return_value = "/mine"
        pubs = {TEB + "/via_points": ["/mine"]}
        ros.get_master().getSystemState.return_value = (1, "", (pubs, {}, {}))
        self.assertFalse(topology(ros, False).via_conflict)
        pubs[TEB + "/via_points"].append("/stranger")
        graph = topology(ros, False)
        self.assertTrue(graph.via_conflict)
        self.assertFalse(graph.problem)
        f = dict(observations(), via_conflict=True, localization_issue="AMCL", front_clear=False)
        self.assertTrue(manual_ready(f))
        self.assertTrue(any("TEB" in x for x in blockers(f)))
