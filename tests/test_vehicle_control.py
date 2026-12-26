"""In-memory command, ROS graph, and handover tests. No ROS or socket access."""

from math import pi
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from telemetry.gate import PLANNER_INPUT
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
            PLANNER + "/base_global_planner": "scorpio_web_teleop/GlobalPlanner",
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
                    GLOBAL + "Grid/set_parameters": [PLANNER],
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
        # The resident manual path now reads the odometry callback directly.
        self.reader.manual_feedback = self.reader.snapshot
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

    def navigation(self, team=True):
        if team:
            self.pubs["/cmd_vel"] = []
            self.pubs[PLANNER_INPUT] = [PLANNER]
            self.subs[PLANNER_INPUT] = ["/test"]
            self.reader.shared = None
            self.controls = Controller(
                self.reader, True, self.make_publisher, lambda: message("/test")
            )
            self.controls.drive.clock = self.clock
            self.step()
        else:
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
        self.controls.gate.receive(message(PLANNER))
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

    def start_resident(self):
        self.navigation()
        self.reader.run.resident = self.controls.autonomous = True
        self.observations["scan"]["seq"] = 1
        self.planner.nav.result.return_value = "ACTIVE"
        self.assertEqual(self.step(self.auto)["mission"]["state"], "NAVIGATING")

    def fusion_tick(self, seq, age, issue="", **quality):
        self.now += 0.1
        self.reader.last_status = self.now
        self.observations["scan"]["seq"] = seq
        self.observations.update(scan_age=age, scan_issue=issue,
                                 fusion=dict(scan_issue=issue, ready=True, continuity=True, **quality))
        self.controls.poll()
        return self.reader.run.status["state"]

    @patch.object(course, "CALIBRATED", True)
    def test_fused_scan_gap_holds_without_treating_bad_pairs_as_evidence(self):
        self.start_resident()
        self.assertEqual(self.fusion_tick(1, .30, "无新鲜扫描"), "SCAN_HOLD")
        self.planner.nav.cancel.assert_called_once()
        self.assertFalse(ready(self.controls.assessment[1]))
        self.assertFalse(self.controls.permission(self.now))
        self.planner.nav.result.return_value = "CANCELLED"
        for i in range(2, 10):
            self.assertEqual(self.fusion_tick(i, .02, "扫描帧间隔异常"), "SCAN_HOLD")
        self.assertEqual(self.fusion_tick(10, .02), "SCAN_HOLD")
        self.assertEqual(self.fusion_tick(10, .02), "SCAN_HOLD")
        self.planner.nav.send.assert_called_once()
        self.assertEqual(self.fusion_tick(11, .02), "NAVIGATING")
        self.assertEqual(self.planner.nav.send.call_count, 2)

    @patch.object(course, "CALIBRATED", True)
    def test_scan_hold_requires_tf_costmap_and_two_new_good_frames(self):
        self.start_resident()
        pose = self.observations["mapped"]
        self.assertEqual(self.fusion_tick(1, .30, "无新鲜扫描"), "SCAN_HOLD")
        self.planner.nav.result.return_value = "CANCELLED"
        deadline = self.reader.run.mission.stop_deadline
        for i in range(4, 17):
            if i == 8:
                self.observations.update(mapped=None, pose_age=99.0, costmap=False)
            self.assertEqual(self.fusion_tick(1, i / 10, "无新鲜扫描"), "SCAN_HOLD")
        for seq in range(2, 6):
            self.assertEqual(self.fusion_tick(seq, .02), "SCAN_HOLD")
            self.assertFalse(self.controls.permission(self.now))
        self.observations.update(mapped=pose, pose_age=.02)
        self.assertEqual(self.fusion_tick(6, .02), "SCAN_HOLD")
        self.assertEqual(self.fusion_tick(7, .02), "SCAN_HOLD")
        self.observations.update(costmap=True)
        self.assertEqual(self.fusion_tick(8, .02), "SCAN_HOLD")
        self.assertEqual(self.fusion_tick(8, .02), "SCAN_HOLD")
        self.assertEqual(self.reader.run.mission.stop_deadline, deadline)
        self.planner.nav.send.assert_called_once()
        self.assertEqual(self.fusion_tick(9, .02), "NAVIGATING")
        self.assertEqual(self.planner.nav.send.call_count, 2)

    @patch.object(course, "CALIBRATED", True)
    def test_expired_tf_cannot_reacquire_at_a_different_position(self):
        self.start_resident()
        self.assertEqual(self.fusion_tick(1, .30, "无新鲜扫描"), "SCAN_HOLD")
        self.planner.nav.result.return_value = "CANCELLED"
        self.observations.update(mapped=None, pose_age=99.0)
        for seq in range(2, 12):
            self.assertEqual(self.fusion_tick(seq, .02), "SCAN_HOLD")
        self.observations.update(mapped=[0, 0, 0], pose_age=.02)
        self.assertEqual(self.fusion_tick(12, .02), "STOPPING")
        self.assertIn("定位跳变", self.reader.run.status["detail"])
        self.planner.nav.send.assert_called_once()

    @patch.object(course, "CALIBRATED", True)
    def test_replan_checks_rest_and_deadline_again_after_sensor_rpc(self):
        self.start_resident()
        m = self.reader.run.mission
        m.state = "SCAN_HOLD"
        m.stop_deadline = self.now + .04
        self.observations["v"] = .1
        self.assertFalse(self.planner.nav.permitted())
        self.observations["v"] = 0
        self.assertTrue(self.planner.nav.permitted())

        def late(leg):
            self.now += .06
            return True

        self.reader.run.check_sensors = late
        self.assertFalse(self.planner.nav.permitted())

    @patch.object(course, "CALIBRATED", True)
    def test_hold_expires_even_if_scans_return_but_costmap_never_recovers(self):
        self.start_resident()
        self.assertEqual(self.fusion_tick(1, .30, "无新鲜扫描"), "SCAN_HOLD")
        self.planner.nav.result.return_value = "CANCELLED"
        self.observations.update(costmap=False)
        for seq in range(2, 40):
            self.fusion_tick(seq, .02)
        self.assertEqual(self.reader.run.status["state"], "FAILED")
        self.planner.nav.send.assert_called_once()

    @patch.object(course, "CALIBRATED", True)
    def test_long_gap_fails_and_manual_remains_available(self):
        self.start_resident()
        self.assertEqual(self.fusion_tick(1, .30, "无新鲜扫描"), "SCAN_HOLD")
        self.planner.nav.result.return_value = "CANCELLED"
        for i in range(4, 37):
            self.fusion_tick(1, i / 10, "无新鲜扫描")
        self.assertEqual(self.reader.run.status["state"], "FAILED")
        self.planner.nav.send.assert_called_once()
        self.planner.nav.cancel.assert_called_once()
        self.assertTrue(self.step(dict(manual=True, key=""))["connected"])

    @patch.object(course, "CALIBRATED", True)
    def test_angular_gaps_wait_for_healthy_pairs_before_retry(self):
        self.start_resident()
        self.observations["front_clear"] = True
        for seq, reason in enumerate(("扫描存在局部方向缺口", "扫描覆盖不足",
                                      "相邻扫描重叠不足或存在局部缺口", "上一帧扫描质量不合格"), 2):
            self.assertEqual(self.fusion_tick(seq, .02, reason, coverage=.53), "SCAN_HOLD")
            self.planner.nav.result.return_value = "CANCELLED"
            self.assertFalse(self.controls.permission(self.now))
        self.planner.nav.cancel.assert_called_once()
        for seq in range(6, 11):
            if self.fusion_tick(seq, .02) == "NAVIGATING":
                break
        self.assertEqual(self.reader.run.status["state"], "NAVIGATING")
        self.assertEqual(self.planner.nav.send.call_count, 2)

    @patch.object(course, "CALIBRATED", True)
    def test_fusion_coverage_fault_without_clearance_never_resumes(self):
        self.start_resident()
        self.assertEqual(self.fusion_tick(1, .30, "无新鲜扫描"), "SCAN_HOLD")
        self.planner.nav.result.return_value = "CANCELLED"
        self.assertEqual(self.fusion_tick(2, .02, "扫描覆盖不足"), "STOPPING")
        for seq in range(3, 16):
            self.fusion_tick(seq, .02)
        self.planner.nav.send.assert_called_once()
        self.assertEqual(self.reader.run.status["state"], "FAILED")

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
        self.navigation(team=False)
        self.assertTrue(self.step(self.hand)["connected"])
        self.reader.nav(Obj(status_list=[Obj(status=1, goal_id=Obj(id="other"))]))
        self.assertFalse(self.step(self.hand)["connected"])
        self.assertEqual(self.posts, ["/api/cmd", "/api/stop"])
        self.planner.nav.cancel.assert_not_called()
        self.assertTrue(self.step(delay=2.1)["conflict"])  # status heartbeat lost

    def test_foreign_action_interrupts_before_navigation_status(self):
        self.navigation(team=False)
        self.step(self.hand)
        self.reader.goal(message("/test"))
        self.assertTrue(self.step(self.hand)["driving"])
        self.reader.goal(message("/foreign"))
        self.assertFalse(self.step(self.hand)["driving"])
        self.planner.nav.cancel.assert_not_called()

    @patch.object(course, "CALIBRATED", True)
    def test_held_key_cannot_become_a_launch_and_no_queued_retry(self):
        self.navigation(team=False)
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
        self.navigation()
        self.step()
        self.assertTrue(self.step(dict(self.hand, key=""))["connected"])
        self.planner.nav.send.side_effect = lambda _: (
            self.make_publisher.return_value.unregister.assert_called_once()
        )
        self.assertEqual(self.step(self.auto)["mission"]["state"], "NAVIGATING")
        self.make_publisher.return_value.publish.assert_not_called()
        self.assertFalse(self.posts)

    @patch.object(course, "CALIBRATED", True)
    def test_shared_and_direct_planner_never_get_auto_permissions(self):
        self.navigation(team=False)
        self.assertIsNone(self.controls.gate)
        self.assertEqual(self.step(self.auto)["mission"]["state"], "FAILED")
        self.navigation()
        self.pubs["/cmd_vel"] = [PLANNER]
        other = dict(self.auto, mission=dict(self.auto["mission"], id="direct"))
        self.assertEqual(self.step(other)["mission"]["state"], "FAILED")
        self.assertFalse(self.step(self.hand)["connected"])
        self.pubs["/cmd_vel"] = []
        self.pubs[PLANNER_INPUT].append("/foreign")
        extra = dict(self.auto, mission=dict(self.auto["mission"], id="extra"))
        self.assertEqual(self.step(extra)["mission"]["state"], "FAILED")
        self.planner.nav.send.assert_not_called()

    def prepare_gate(self):
        self.navigation()
        self.assertEqual(self.step(self.auto)["mission"]["state"], "NAVIGATING")
        self.assertTrue(self.planner.nav.permitted())
        self.planner.client.gh.comm_state_machine.action_goal.goal_id.id = "owned"
        self.reader.nav(Obj(
            _connection_header={"callerid": PLANNER},
            status_list=[Obj(status=1, goal_id=Obj(id="owned"))],
        ))
        return self.controls.gate, self.make_publisher.return_value.publish

    @patch.object(course, "CALIBRATED", True)
    def test_live_fusion_alarm_brakes_before_the_next_control_sample(self):
        gate, publish = self.prepare_gate()
        self.reader.require_fusion = True
        self.ros.get_time.return_value = self.now
        healthy = dict(stamp=self.now, ready=True, continuity=True, scan_issue="")
        self.reader.fusion = (self.now, healthy)
        gate.receive(message(PLANNER, 0.05))
        self.assertEqual(publish.call_args[0][0].linear.x, 0.05)
        self.reader.fusion = (self.now, dict(healthy, scan_issue="无新鲜扫描"))
        gate.watchdog()
        self.assertEqual(publish.call_args[0][0].linear.x, 0.0)
        self.assertEqual(gate.stops[-1][1], "无新鲜扫描")
        with patch("builtins.print") as printed:
            self.controls.flush_stops()
        self.assertEqual(printed.call_args.args[0], "navigation-stop")
        self.assertFalse(gate.stops)
        gate.receive(message(PLANNER, 0.05))
        for change in (dict(stamp=self.now - 1), dict(continuity=False), dict(ready=False)):
            self.reader.fusion = (self.now, dict(healthy, **change))
            gate.receive(message(PLANNER, 0.05))
        self.assertEqual(publish.call_count, 2)

    @patch.object(course, "CALIBRATED", True)
    def test_trial_rejects_transient_planner_reversal_and_logs_actual_reason(self):
        gate, publish = self.prepare_gate()
        gate.trial = lambda: True
        gate.receive(message(PLANNER, .05))
        gate.receive(message(PLANNER, 0.))
        gate.receive(message(PLANNER, -.03))
        self.assertFalse(self.reader.run.revoked)
        self.assertIn("-0.0300", gate.stops[-1][1])
        for _ in range(2):
            self.now += .05
            gate.receive(message(PLANNER, .05))
        self.assertEqual([c.args[0].linear.x for c in publish.call_args_list], [.05, 0., .05])
        gate.receive(message(PLANNER, 0., .2))
        self.assertEqual(publish.call_args.args[0].linear.x, 0.)
        gate.receive(message("/foreign", .04))
        self.reader.run.watchdog()
        self.assertIn("来源异常", self.reader.run.mission.reason)

    @patch.object(course, "CALIBRATED", True)
    def test_trial_waits_through_teb_reversal_burst_then_requires_two_fresh_commands(self):
        gate, publish = self.prepare_gate()
        gate.trial = lambda: True
        gate.permission = lambda now: ("owned", self.reader.run.mission.leg)
        gate.receive(message(PLANNER, .05))
        for v in [-.04] * 8 + [0.] * 8:
            self.now += .1
            gate.receive(message(PLANNER, v, .18))
            self.assertFalse(self.reader.run.revoked)
            self.assertEqual(publish.call_args.args[0].linear.x, 0.)
            self.assertEqual(publish.call_args.args[0].angular.z, 0.)
        for delay in (.1, .25):
            self.now += delay
            gate.receive(message(PLANNER, .05))
            self.assertEqual(publish.call_args.args[0].linear.x, 0.)
        self.now += .1
        gate.receive(message(PLANNER, .06))
        self.assertEqual([c.args[0].linear.x for c in publish.call_args_list], [.05, 0., .06])
        self.now += .25
        gate.watchdog()
        self.assertEqual(publish.call_args.args[0].linear.x, 0.)

    @patch.object(course, "CALIBRATED", True)
    def test_invalid_first_twist_is_never_forwarded(self):
        gate, publish = self.prepare_gate()
        for bad in (
            message("/foreign", 0.05),
            message(PLANNER, -0.05),
            message(PLANNER, float("nan")),
            message(PLANNER, 0.05, float("inf")),
            message(PLANNER, 0.19),
            message(PLANNER, 0.05, 0.9),
            message(PLANNER, 0, 0.1),
        ):
            self.reader.conflict_until = 0
            self.reader.run.revoked = False
            gate.receive(bad)
            self.assertTrue(self.reader.run.revoked)
            gate.receive(message(PLANNER, 0.05))
            publish.assert_not_called()

    @patch.object(course, "CALIBRATED", True)
    def test_planner_needs_current_goal_fresh_observation_and_lease(self):
        gate, publish = self.prepare_gate()
        self.reader.active_goal = "external"
        gate.receive(message(PLANNER, 0.05))
        self.reader.active_goal = "owned"
        self.now += 0.24
        gate.receive(message(PLANNER, 0.05))
        self.controls.sample(False)
        self.reader.run.deadline = self.now
        gate.receive(message(PLANNER, 0.05))
        self.reader.run.deadline += 0.4
        self.reader.run.authorized = lambda key: False
        gate.receive(message(PLANNER, 0.05))
        publish.assert_not_called()

    @patch.object(course, "CALIBRATED", True)
    def test_moving_planner_timeout_discards_speed_but_preserves_the_action(self):
        gate, publish = self.prepare_gate()
        gate.receive(message(PLANNER, 0.08, -0.09))
        self.assertEqual(publish.call_args[0][0].linear.x, 0.08)
        self.now += 0.24
        self.controls.sample(False)
        gate.watchdog()
        self.assertEqual(publish.call_args[0][0].linear.x, 0)
        self.assertFalse(self.reader.run.revoked)
        gate.watchdog()
        self.assertEqual(publish.call_count, 2)
        gate.receive(message(PLANNER, 0.04))
        self.assertEqual(publish.call_args[0][0].linear.x, .04)
        self.now += .24
        self.controls.sample(False)
        self.reader.run.deadline = self.now + .4
        gate.receive(message(PLANNER, 0.08))
        self.assertEqual(publish.call_args[0][0].linear.x, 0)
        self.assertFalse(self.reader.run.revoked)
        gate.receive(message(PLANNER, 0.03))
        self.assertEqual(publish.call_args[0][0].linear.x, .03)

    @patch.object(course, "CALIBRATED", True)
    def test_reverse_gate_and_manual_switch_brake(self):
        gate, publish = self.prepare_gate()
        mission = self.reader.run.mission
        mission.index = next(i for i, leg in enumerate(mission.legs) if leg.speed < 0)
        gate.receive(message(PLANNER, -0.05))
        self.assertEqual(publish.call_args[0][0].linear.x, -0.05)
        self.assertEqual(self.step(self.hand)["mission"]["state"], "STOPPING")
        self.assertEqual(publish.call_args[0][0].linear.x, 0)
        gate.receive(message(PLANNER, -0.05))
        self.assertEqual(publish.call_count, 2)

    @patch.object(course, "CALIBRATED", True)
    def test_stale_lease_or_direct_cmd_brakes_before_next_fsm_tick(self):
        gate, publish = self.prepare_gate()
        gate.receive(message(PLANNER, 0.05))
        self.reader.command(message(PLANNER, 0.01))
        gate.watchdog()
        self.assertEqual(publish.call_count, 2)
        self.assertEqual(publish.call_args[0][0].linear.x, 0)
