"""In-memory command, ROS graph, and handover tests. No ROS or socket access."""

from math import pi
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from telemetry.handover import Handover
from telemetry.navigation import GLOBAL, GRID, TEB
from telemetry.view import (
    CONVERTER,
    DRIVER,
    PLANNER,
    WEB,
    Controller,
    Reader,
    manual_ready,
    ready,
    topology,
)


def message(source, v=0, w=0):
    return Obj(
        _connection_header={"callerid": source}, linear=Obj(x=v), angular=Obj(z=w)
    )


class VehicleControl(TestCase):
    def setUp(self):
        self.now = 20.0
        timer = patch("telemetry.view.time.monotonic", side_effect=lambda: self.now)
        self.clock = timer.start()
        self.addCleanup(timer.stop)
        self.ros = Mock()
        self.ros.get_name.return_value = "/test"
        self.pubs = {"/cmd_vel": [WEB], "/ackermann_cmd": [CONVERTER]}
        self.subs = {"/cmd_vel": [CONVERTER], "/ackermann_cmd": [DRIVER]}
        self.params = {
            WEB + "/command_timeout": 0.5,
            WEB + "/port": 8080,
            WEB + "/bind_host": "127.0.0.1",
            PLANNER + "/base_global_planner": "global_planner/GlobalPlanner",
            PLANNER + "/base_local_planner": "teb_local_planner/TebLocalPlannerROS",
        }
        self.ros.get_param.side_effect = self.params.get
        self.ros.get_master().getSystemState.return_value = (
            1,
            "",
            (
                self.pubs,
                self.subs,
                {
                    TEB + "/set_parameters": [PLANNER],
                    GLOBAL + "/set_parameters": [PLANNER],
                },
            ),
        )
        self.state = {
            "ros_ok": True,
            "base_connected": True,
            "enabled": False,
            "linear": 0,
            "angular": 0,
            "target_linear": 0,
            "target_angular": 0,
        }
        self.posts = []
        self.reader = Reader(self.ros, None)
        self.reader.conflict_until = 0
        self.reader.shared = Handover(self.api, self.clock)
        self.observations = {
            "odom": [1, 2, 3],
            "odom_age": 0.05,
            "v": 0,
            "w": 0,
            "scan": None,
            "scan_age": 99,
            "mapped": None,
            "grid": None,
            "costmap": False,
        }
        self.reader.snapshot = lambda: dict(
            self.observations,
            conflict=self.now < self.reader.conflict_until,
            conflict_reason=self.reader.conflict_reason,
        )
        self.planner = Mock()
        self.planner.nav.result.return_value = "CANCELLED"
        self.reader.run.factory = Mock(return_value=self.planner)
        self.make_publisher = Mock()
        self.controls = Controller(
            self.reader, True, self.make_publisher, lambda: message("/test")
        )
        self.controls.drive.clock = self.clock
        self.hand = {"manual": True, "key": "wa", "handover": True}
        self.auto = {
            "manual": False,
            "mission": {"id": "race", "launch": True, "bay": "A"},
        }
        self.step()

    def api(self, path, payload=None):
        if payload is not None:
            self.posts.append(path)
            self.state.update(
                enabled=path == "/api/cmd",
                target_linear=payload.get("linear", 0),
                target_angular=payload.get("angular", 0),
            )
        return self.state.copy()

    def step(self, cmd=None, delay=0.08):
        self.now += delay
        return self.controls.step(cmd or {})

    def navigation(self):
        self.pubs["/cmd_vel"].append(PLANNER)
        self.pubs["/move_base/status"] = [PLANNER]
        self.subs["/move_base/goal"] = [PLANNER]
        self.reader.nav(Obj(_connection_header={"callerid": PLANNER}, status_list=[]))
        self.observations.update(
            mapped=[course.START.x, course.START.y, course.START.yaw],
            calibrated=True,
            grid=GRID,
            pose_age=0.02,
            costmap=True,
            scan_age=0.02,
            scan={
                "mount": [0, 0, 0],
                "angle": -pi,
                "step": pi / 180,
                "mm": [800] * 360,
            },
        )
        self.controls.refresh = 0

    def test_manual_gate_does_not_use_lidar_or_localization(self):
        frame = self.step()
        self.assertFalse(frame["connected"])
        self.assertTrue(manual_ready(frame))
        self.assertFalse(ready(frame))
        for bad in (
            {"odom": None},
            {"odom": [0, 0, float("inf")]},
            {"odom_age": 0.41},
            {"v": float("nan")},
            {"w": None},
            {"conflict": True},
            {"bridge": False},
        ):
            self.assertFalse(manual_ready(dict(frame, **bad)))
        self.assertFalse(self.step(dict(self.hand, handover=False))["driving"])
        self.assertTrue(self.step(self.hand)["driving"])
        self.assertTrue(self.step(dict(self.hand, key="wd"))["driving"])
        self.assertEqual(self.state["target_angular"], -0.24)
        self.assertFalse(self.step(dict(self.hand, key=""))["driving"])
        self.assertEqual(self.posts, ["/api/cmd", "/api/cmd", "/api/stop"])
        self.make_publisher.assert_not_called()

    def test_heartbeat_odom_and_watchdog_each_stop_motion(self):
        self.step(self.hand)
        self.assertFalse(self.step(self.hand, delay=0.3)["driving"])
        self.assertFalse(self.step(self.hand)["driving"])
        self.step()
        self.step(self.hand)
        self.observations["odom_age"] = 0.5
        self.assertFalse(self.step(self.hand)["driving"])
        self.observations["odom_age"] = 0.05
        self.assertFalse(self.step(self.hand)["driving"])
        self.step(dict(self.hand, key=""))
        self.step(self.hand)
        self.now += 0.3
        self.controls.drive.watchdog()
        self.assertEqual(self.posts, ["/api/cmd", "/api/stop"] * 3)

    @patch.object(course, "CALIBRATED", True)
    def test_stale_scan_cancels_before_a_single_replan(self):
        self.navigation()
        self.observations["scan"]["seq"] = 1
        self.planner.nav.result.return_value = "ACTIVE"
        self.assertEqual(self.step(self.auto)["mission"]["state"], "NAVIGATING")
        heartbeat = {
            "manual": False,
            "mission": dict(self.auto["mission"], launch=False),
        }
        self.observations["scan_age"] = 0.8
        self.assertEqual(self.step(heartbeat)["mission"]["state"], "SCAN_HOLD")
        self.planner.nav.cancel.assert_called_once()
        self.planner.nav.result.return_value = "CANCELLED"
        self.step(heartbeat)
        self.reader.command(message(PLANNER))
        self.observations["scan_age"] = 0.1
        self.observations["scan"]["seq"] = 2
        for _ in range(8):
            self.assertEqual(self.step(heartbeat)["mission"]["state"], "SCAN_HOLD")
        self.planner.nav.send.assert_called_once()
        self.reader.last_status = self.now
        self.observations["scan"]["seq"] = 3
        self.assertEqual(self.step(heartbeat)["mission"]["state"], "NAVIGATING")
        self.assertEqual(self.planner.nav.send.call_count, 2)
        self.observations["scan_age"] = 1
        self.assertEqual(self.step(heartbeat)["mission"]["state"], "STOPPING")

    @patch.object(course, "CALIBRATED", True)
    def test_multiturn_scan_blocks_only_autonomy(self):
        self.navigation()
        self.observations["scan_issue"] = "G6 扫描疑似跨圈合帧"
        f = self.step(self.auto)
        self.assertEqual(f["mission"]["state"], "FAILED")
        self.planner.nav.send.assert_not_called()
        self.assertTrue(self.step(self.hand)["driving"])

    def test_graph_requires_the_driver_and_no_competing_writers(self):
        self.subs["/ackermann_cmd"] = ["/monitor"]
        self.assertFalse(self.step(self.hand)["bridge"])
        self.subs["/ackermann_cmd"] = [DRIVER]
        for topic in ("/cmd_vel", "/ackermann_cmd"):
            self.pubs[topic].append("/other")
            self.assertTrue(self.step(self.hand)["conflict"])
            self.pubs[topic].pop()
        self.assertTrue(topology(self.ros, False).problem)  # team cannot race 8180
        self.params[WEB + "/command_timeout"] = 0.6
        self.assertTrue(self.step(self.hand)["conflict"])
        self.assertFalse(self.posts)

    def test_unexpected_steering_writer_stops_before_graph_refresh(self):
        self.step(self.hand)
        self.reader.steering(message("/other"))
        self.assertFalse(self.step(self.hand)["connected"])
        self.assertEqual(self.posts, ["/api/cmd", "/api/stop"])

    def test_other_operators_enabled_zero_and_changed_target(self):
        self.state["enabled"] = True
        self.assertTrue(self.step(self.hand)["conflict"])
        self.state["enabled"] = False
        self.step()
        self.step(self.hand)
        self.state["target_linear"] = 0.12
        self.assertTrue(self.step(self.hand)["conflict"])
        self.assertEqual(self.posts, ["/api/cmd"])

    def test_web_failure_never_blindly_cancels_or_crashes_watchdog(self):
        self.step(self.hand)
        self.reader.shared.call = Mock(side_effect=TimeoutError())
        self.now += 0.3
        self.controls.drive.watchdog()
        self.assertFalse(self.controls.drive.active)
        self.assertTrue(self.step(self.hand)["conflict"])
        self.assertEqual(self.posts, ["/api/cmd"])

    def test_registered_idle_planner_allowed_but_foreign_goal_blocks(self):
        self.navigation()
        self.assertTrue(self.step(self.hand)["connected"])
        self.reader.nav(Obj(status_list=[Obj(status=1, goal_id=Obj(id="other"))]))
        self.assertFalse(self.step(self.hand)["connected"])
        self.assertEqual(self.posts, ["/api/cmd", "/api/stop"])
        self.planner.nav.cancel.assert_not_called()
        self.assertTrue(self.step(delay=2.1)["conflict"])  # status heartbeat lost

    def test_foreign_action_interrupts_before_navigation_status(self):
        self.navigation()
        self.step(self.hand)
        self.reader.goal(message("/test"))
        self.assertTrue(self.step(self.hand)["driving"])
        self.reader.goal(message("/foreign"))
        self.assertFalse(self.step(self.hand)["driving"])
        self.planner.nav.cancel.assert_not_called()

    @patch.object(course, "CALIBRATED", True)
    def test_held_key_cannot_become_a_launch_and_no_queued_retry(self):
        self.navigation()
        self.step(self.hand)
        self.assertEqual(self.step(self.auto)["mission"]["state"], "FAILED")
        self.assertEqual(self.posts, ["/api/cmd", "/api/stop"])
        self.step(delay=0.5)
        self.step(self.auto)
        self.reader.run.factory.assert_not_called()

    @patch.object(course, "CALIBRATED", True)
    def test_launch_requires_an_explicit_mode_switch_and_fresh_lidar(self):
        self.navigation()
        self.step({"mission": self.auto["mission"]})
        self.step({"manual": False, "mission": {"id": "two", "launch": 1, "bay": "A"}})
        self.observations.update(scan=None, scan_age=99)
        self.step({"manual": False, "mission": dict(self.auto["mission"], id="three")})
        self.reader.run.factory.assert_not_called()
        self.assertTrue(self.step(self.hand)["connected"])

    @patch.object(course, "CALIBRATED", True)
    def test_auto_manual_waits_for_stop_and_keeps_map_and_scan(self):
        self.navigation()
        self.assertTrue(self.step(dict(self.hand, key=""))["exclusive"])
        self.assertEqual(self.step(self.auto)["mission"]["state"], "NAVIGATING")
        self.assertEqual(self.step(self.hand)["mission"]["state"], "STOPPING")
        self.planner.nav.cancel.assert_called_once_with()
        for _ in range(5):
            self.assertFalse(self.step(self.hand, delay=0.09)["connected"])
        self.assertFalse(self.posts)
        frame = self.step(self.hand)
        self.assertEqual(frame["mission"]["state"], "ABORTED")
        self.assertTrue(frame["driving"])
        self.assertEqual(frame["grid"], GRID)
        self.assertIs(frame["scan"], self.observations["scan"])

    @patch.object(course, "CALIBRATED", True)
    def test_web_zero_during_auto_and_unconfirmed_stop_lock_out_manual(self):
        self.navigation()
        self.step(self.auto)
        self.planner.nav.cancel.side_effect = RuntimeError()
        self.reader.command(message(WEB))
        frame = self.step(self.auto)
        self.assertFalse(frame["exclusive"])
        self.assertEqual(frame["mission"]["state"], "UNCONFIRMED")
        self.assertEqual(frame["unconfirmed"], "race")
        self.assertFalse(frame["can_ack_stop"])
        self.assertFalse(self.step(self.hand)["connected"])
        self.assertFalse(self.posts)

    @patch.object(course, "CALIBRATED", True)
    def test_review_matches_one_task_and_does_not_emit_a_command(self):
        self.navigation()
        self.step(self.auto)
        self.planner.nav.cancel.side_effect = RuntimeError()
        self.assertEqual(self.step()["unconfirmed"], "race")
        ack = dict(self.hand, key="", ackStop="race")
        for _ in range(6):
            self.assertFalse(self.step(ack)["connected"])  # no new status
        self.reader.nav(Obj(_connection_header={"callerid": PLANNER}, status_list=[]))
        for _ in range(4):
            self.assertFalse(self.step()["can_ack_stop"])
        eligible = self.step()
        self.assertTrue(eligible["can_ack_stop"])
        self.assertTrue(eligible["bridge"])
        self.assertFalse(self.step(dict(ack, ackStop="another"))["connected"])
        self.assertFalse(self.step(dict(ack, key="w"))["connected"])
        self.assertFalse(self.step(dict(ack, manual=False))["connected"])
        frame = self.step(ack)
        self.assertTrue(frame["connected"])
        self.assertFalse(frame["driving"])
        self.assertIsNone(frame["unconfirmed"])
        self.assertEqual(frame["mission"]["state"], "ABORTED")
        self.assertFalse(self.step(ack)["connected"])
        self.step(self.auto)
        self.planner.nav.send.assert_called_once()
        self.assertFalse(self.posts)

    @patch.object(course, "CALIBRATED", True)
    def test_review_refuses_motion_conflicts_and_missing_chain(self):
        self.navigation()
        self.step(self.auto)
        self.planner.nav.cancel.side_effect = RuntimeError()
        self.step()
        ack = dict(self.hand, key="", ackStop="race")
        self.now += 0.01
        self.reader.nav(Obj(_connection_header={"callerid": PLANNER}, status_list=[]))
        for _ in range(5):
            frame = self.step()
        self.assertTrue(frame["can_ack_stop"])
        self.subs["/ackermann_cmd"] = []
        self.assertFalse(self.step(ack)["can_ack_stop"])
        self.subs["/ackermann_cmd"] = [DRIVER]
        self.observations["v"] = 0.03
        self.assertFalse(self.step(ack)["connected"])
        self.observations["v"] = 0.0
        self.assertFalse(self.step(ack)["can_ack_stop"])
        self.reader.nav(
            Obj(_connection_header={"callerid": PLANNER}, status_list=[Obj(status=1)])
        )
        for _ in range(6):
            self.assertFalse(self.step(ack)["connected"])
        self.assertEqual(self.step()["unconfirmed"], "race")
        self.assertFalse(self.posts)

    @patch.object(course, "CALIBRATED", True)
    def test_team_releases_its_idle_publisher_before_first_goal(self):
        self.pubs["/cmd_vel"] = []
        self.reader.shared = None
        self.controls = Controller(
            self.reader, True, self.make_publisher, lambda: message("/test")
        )
        self.navigation()
        self.step()
        self.assertTrue(self.step(dict(self.hand, key=""))["connected"])
        self.planner.nav.send.side_effect = lambda _: (
            self.make_publisher.return_value.unregister.assert_called_once()
        )
        self.assertEqual(self.step(self.auto)["mission"]["state"], "NAVIGATING")
        self.make_publisher.return_value.publish.assert_not_called()
        self.assertFalse(self.posts)
