"""In-memory car arbiter, without SSH, ROS or a vehicle."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from telemetry.navigation import Run
from telemetry.onboard import IDLE, STOP, Station, operation
from telemetry.runtime import VehicleLoop
from telemetry.view import (CONVERTER, DRIVER, PLANNER, PLANNER_INPUT, TEB, Controller,
                            Reader, Topology, topology)
from test_vehicle_runtime import observations


NEUTRAL = dict(manual=True, key="")
HELD = dict(manual=True, key="w")


class ManualLease(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        reader = SimpleNamespace(run=Run(Mock()), shared=None, travel=0, conflict_until=0)
        self.pub = Mock()
        self.car = Controller(reader, True, lambda *a, **kw: self.pub,
                              lambda: SimpleNamespace(linear=SimpleNamespace(), angular=SimpleNamespace()))
        self.car.sample = lambda refresh: observations()
        self.loop = VehicleLoop(self.car, autonomous=True)
        self.station = Station(self.loop, Mock(), Path(temp.name))
        self.loop.start()
        self.addCleanup(self.loop.close)
        self.send(NEUTRAL)
        self.assertTrue(self.send(HELD)["driving"])

    def send(self, cmd, session=1, gap=.06, age=0):
        now = time.monotonic() - age
        return self.station.exchange(session, cmd, now, now-gap)

    def test_watchdog_stops_but_independent_observation_does_not_revoke_or_renew(self):
        deadline = self.station.until
        self.car.drive.until = time.monotonic() - .01
        self.car.drive.watchdog()
        self.assertFalse(self.car.drive.active)
        self.assertEqual(self.pub.publish.call_args.args[0].linear.x, 0.)
        self.assertFalse(self.send(IDLE, session=2)["driving"])
        self.assertEqual(self.station.manual_owner, 1)
        self.assertFalse(self.send(HELD, session=2)["connected"])
        for _ in range(2):
            reply = self.send(HELD)
            self.assertTrue(reply["manualPaused"] and reply["connected"])
            self.assertFalse(reply["driving"])
        self.assertEqual(self.station.until, deadline)
        self.assertEqual(self.pub.publish.call_count, 2)
        self.pub.unregister.assert_not_called()
        self.assertTrue(self.send(NEUTRAL)["connected"])
        self.assertTrue(self.send(HELD)["driving"])
        self.assertFalse(self.send(IDLE)["driving"])
        self.assertIsNone(self.station.manual_owner)

    def test_delayed_input_and_poll_require_neutral_before_resuming(self):
        delayed = self.send(HELD, gap=.36)
        self.assertTrue(delayed["manualPaused"])
        self.assertEqual(delayed["manualStop"]["reason"], "手动请求间隔过长")
        self.assertFalse(self.send(HELD)["driving"])
        self.send(NEUTRAL)
        self.assertTrue(self.send(HELD)["driving"])
        self.assertTrue(self.send(HELD, age=.31)["manualPaused"])
        self.send(NEUTRAL)
        self.assertTrue(self.send(HELD)["driving"])
        self.car.last -= .34
        self.car.poll()
        self.assertFalse(self.car.drive.active)
        self.assertTrue(self.car.armed)
        self.assertFalse(self.send(HELD)["driving"])
        self.station.until = time.monotonic() - .01
        self.assertFalse(self.send(HELD)["connected"])
        self.assertIsNone(self.station.manual_owner)
        self.assertFalse(self.car.armed)
        with self.assertRaises(ValueError):
            operation(dict(NEUTRAL, _pause=True))

    def test_conflict_disconnect_and_stop_still_revoke(self):
        foreign = dict(IDLE, trial_continue=0, run_id="expired")
        self.assertTrue(self.send(foreign, session=2)["conflict"])
        self.assertTrue(self.car.drive.active)
        self.car.reader.conflict_until = time.monotonic() + 1
        self.car.drive.watchdog()
        self.assertFalse(self.car.drive.active)
        self.car.sample = lambda refresh: dict(observations(), conflict=True)
        self.assertFalse(self.send(HELD)["connected"])
        self.assertIsNone(self.station.manual_owner)
        self.car.reader.conflict_until = 0
        self.car.sample = lambda refresh: observations()
        self.send(NEUTRAL)
        self.assertTrue(self.send(HELD)["driving"])
        self.station.disconnect(2)
        self.assertTrue(self.car.drive.active)
        self.station.disconnect(1)
        self.assertFalse(self.car.drive.active)
        self.assertIsNone(self.station.manual_owner)
        self.send(NEUTRAL)
        self.assertTrue(self.send(HELD)["driving"])
        self.send(STOP, session=2)
        self.assertFalse(self.car.drive.active)
        self.assertIsNone(self.station.manual_owner)


class ManualGraph(TestCase):
    """Real Reader and controller, with a local clock and in-memory ROS data."""

    def setUp(self):
        self.now = 100.
        timer = patch("telemetry.view.time.monotonic", side_effect=lambda: self.now)
        self.clock = timer.start()
        self.addCleanup(timer.stop)
        self.reader = Reader(SimpleNamespace(get_time=self.clock), None)
        self.reader.conflict_until = 0
        self.reader.transform = Mock(return_value=(None, 0))
        self.reader.odom = (SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 100.)),
                            100., [0., 0., 0.], 0., 0.)
        self.pub = Mock()
        self.car = Controller(self.reader, True, lambda *a, **kw: self.pub,
                              lambda: SimpleNamespace(linear=SimpleNamespace(), angular=SimpleNamespace()))
        self.car.drive.clock = self.clock
        self.loop = VehicleLoop(self.car, autonomous=True)
        with patch("telemetry.view.topology", return_value=Topology(bridge=True)):
            self.assertTrue(self.send(NEUTRAL)["connected"])
        self.assertTrue(self.send(HELD)["driving"])

    def send(self, cmd):
        self.loop.last_watch = self.now
        return self.loop.resident_step(cmd, self.now, self.loop.epoch)

    def test_stalled_master_does_not_block_input_and_conflict_still_stops(self):
        entered, release = Event(), Event()

        def master(*args):
            entered.set()
            release.wait(.7)
            return Topology(bridge=True, problem="另一个发布者")

        try:
            with patch("telemetry.view.topology", side_effect=master) as call:
                self.now += .2
                self.assertTrue(self.send(HELD)["driving"])
                self.assertTrue(entered.wait(.4))
                result = self.car.manual_query[-1]
                self.assertFalse(result.done())
                self.reader.transform.reset_mock()
                self.car.poll()
                self.reader.transform.assert_not_called()
                self.now += .1
                self.assertTrue(self.send(HELD)["driving"])
                call.assert_called_once()
                release.set()
                result.result(.4)
                self.assertFalse(self.send(HELD)["driving"])
                self.assertEqual(self.car.last_manual_stop["reason"], "另一个发布者")
                self.assertEqual(self.pub.publish.call_args.args[0].linear.x, 0.)
        finally:
            release.set()

    def test_expired_graph_stops_even_with_recent_command(self):
        self.car.refresh = self.now - .01
        self.car.drive.watchdog()
        self.assertFalse(self.car.drive.active)
        self.assertIn("节点图", self.car.last_manual_stop["reason"])
        self.assertFalse(self.send(HELD)["connected"])

    def test_fast_reply_never_calls_tf_localization_or_preflight(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        location = Mock()
        location.status.side_effect = AssertionError("localization queried")
        location.launch_issue.side_effect = AssertionError("preflight queried")
        station = Station(self.loop, location, Path(temp.name))
        self.reader.snapshot = Mock(side_effect=AssertionError("display sampled"))
        self.reader.transform.reset_mock()
        self.reader.run.step = Mock(side_effect=AssertionError("navigation requested"))
        reply = station.frame(self.send(HELD))
        self.assertTrue(reply["manualFast"] and reply["displayStream"] and reply["driving"])
        self.assertAlmostEqual(self.car.manual_speeds[-1]["requested"], .10)
        self.assertIsNotNone(self.car.manual_speeds[-1]["measured"])
        self.assertEqual(reply["odom"], [0., 0., 0.])
        self.assertIsNone(reply["scan"])
        self.assertFalse(reply["exclusive"])
        self.assertLess(len(json.dumps(reply, separators=(",", ":")).encode()), 1000)
        self.assertFalse(station.frame(self.send(NEUTRAL))["driving"])
        self.reader.transform.assert_not_called()
        self.assertEqual(self.pub.publish.call_args.args[0].linear.x, 0.)

    def test_isolated_idle_planner_heartbeat_not_needed_but_active_goal_still_stops(self):
        ros = Mock()
        ros.get_name.return_value = "/controller"
        ros.get_param.side_effect = AssertionError("manual must not read planner parameters")
        pub = {"/cmd_vel": ["/controller"], "/ackermann_cmd": [CONVERTER],
               "/move_base/status": [PLANNER], PLANNER_INPUT: [PLANNER]}
        sub = {"/cmd_vel": [CONVERTER], "/ackermann_cmd": [DRIVER],
               "/move_base/goal": [PLANNER], PLANNER_INPUT: ["/controller"]}
        ros.get_master().getSystemState.return_value = (
            1, "", (pub, sub, {TEB + "/set_parameters": [PLANNER]}))
        self.reader.planner_idle = True
        self.reader.last_status = self.now - 10
        self.car.graph = topology(ros, False, True, manual_only=True)
        self.assertTrue(self.car.graph.isolated)
        self.assertFalse(self.car.graph.exclusive)
        self.assertTrue(self.send(HELD)["driving"])
        self.reader.active_goal = "foreign"
        self.reader.planner_idle = False
        self.car.drive.watchdog()
        self.assertFalse(self.car.drive.active)
        self.reader.planner_idle, self.reader.active_goal = True, None
        sub[PLANNER_INPUT].append("/unexpected")
        self.car.graph = topology(ros, False, True, manual_only=True)
        self.assertFalse(self.car.graph.isolated)
        self.assertFalse(self.send(NEUTRAL)["connected"])
        pub["/cmd_vel"].append(PLANNER)
        self.assertTrue(topology(ros, False, True, manual_only=True).problem)

    def test_stale_filter_output_stops_before_the_next_poll(self):
        self.now += .2
        self.assertTrue(self.send(HELD)["driving"])
        self.now += .21
        self.car.drive.watchdog()
        self.assertFalse(self.car.drive.active)
        self.assertIn("里程计", self.car.last_manual_stop["reason"])
        self.assertAlmostEqual(self.car.last_manual_stop["odom_age"], .41)

    def test_observe_does_not_refresh_running_velocity_permission(self):
        self.car.release()
        self.reader.run.pending = object()
        frame = observations()
        self.car.assessment = self.now, frame
        self.now += .13
        with patch.object(self.car, "sample", side_effect=AssertionError("observer sampled sensors")):
            for _ in range(2):
                observed = self.car.observe()
                self.assertAlmostEqual(observed["odom_age"], frame["odom_age"] + .13)
        self.assertNotIn("intervention", frame)
        self.assertEqual(self.car.assessment[0], 100.)
        self.assertIs(self.car.assessment[1], frame)

    def test_wrong_scan_source_never_looks_like_a_recoverable_trial_gap(self):
        self.reader.trial = True
        scan = SimpleNamespace(header=SimpleNamespace(frame_id="laser_frame"),
                               _connection_header={"callerid": "/wrong_node"},
                               ranges=[0., 1.] * 909, angle_min=-3.14159265,
                               angle_increment=6.2831853/1817, range_min=.1,
                               range_max=8., scan_time=.1, time_increment=0.)
        self.reader.scan(scan)
        self.assertIn("来源或时序不符", self.reader.last_scan[2]["issue"])
