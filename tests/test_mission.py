import json
import math
from dataclasses import replace
from types import SimpleNamespace as Obj
from unittest import TestCase, skipUnless
from unittest.mock import Mock

from competition import check_map, course, move_base
from competition.mission import LIMIT, Mission
from competition.rehearsal import Rehearsal, SCENARIOS


class MissionTests(TestCase):
    def test_full_runs(self):
        for bay in "AB":
            run = Rehearsal(bay)
            out = run.finish()
            self.assertEqual(out["state"], "FINISHED")
            self.assertEqual(run.car.calls, [leg.key for leg in course.course(bay)])
            self.assertLess(out["time"], LIMIT)
            self.assertGreater(out["reverse"], 1.10)
            self.assertAlmostEqual(run.car.pose.distance(course.START), 0)
            self.assertEqual(run.car.speed, 0.0)
            for leg in ("load", "unload", "park", "home"):
                i = run.car.calls.index(leg)
                times = {e["state"]: e["t"] for e in out["events"] if e["index"] == i}
                self.assertGreaterEqual(times["REACHED"] - times["VERIFY"], 1.999)
            json.dumps(out, allow_nan=False)
            run.step()
            self.assertEqual(out, run.snapshot())

    def test_bays_and_bounds(self):
        self.assertNotEqual(course.course("A")[10].target, course.course("B")[10].target)
        for invalid in (None, "", "C"):
            with self.assertRaises(ValueError):
                Rehearsal(invalid)
        with self.assertRaises(ValueError):
            Rehearsal("B", "live")

    def test_replan(self):
        for bay in "AB":
            r = Rehearsal(bay, "detour")
            self.assertEqual(r.finish()["state"], "FINISHED")
            self.assertEqual(r.car.calls.count("inner"), 2)
            self.assertEqual(r.car.calls.count("load"), 1)

    def test_faults_latch(self):
        cases = {
            "alignment": "entry",
            "scan": "cross",
            "takeover": "load",
            "rear": "park",
            "slip": "park",
            "timeout": "load",
        }
        self.assertEqual(set(SCENARIOS), set(cases) | {"normal", "detour"})
        for scenario, last in cases.items():
            r = Rehearsal("B", scenario)
            out = r.finish()
            self.assertEqual(out["state"], "FAILED")
            self.assertEqual(r.car.calls[-1], last)
            self.assertLessEqual(r.car.calls.count(last), 2)
            self.assertTrue(out["reason"])

    def test_manual_abort(self):
        r = Rehearsal("A")
        for _ in range(20):
            r.step()
        r.step(abort=True)
        self.assertEqual(r.finish()["state"], "ABORTED")
        self.assertEqual(r.car.cancel_count, 1)
        with self.assertRaises(ValueError):
            r.mission.start(42, r.car.observe())

    def test_expired_stop_confirmation(self):
        r = Rehearsal("A")
        r.car.cancel = Mock()
        r.step(abort=True)
        r.mission.tick(3.2, r.car.observe())
        self.assertEqual(r.mission.state, "UNCONFIRMED")
        r.car.cancel.assert_called_once()

    def test_total_limit_precedes_leg_timeout(self):
        r = Rehearsal("A")
        r.mission.tick(300, r.car.observe())
        self.assertIn("300", r.mission.reason)
        self.assertEqual(r.car.cancel_count, 1)

    def test_preflight_no_send(self):
        r = Rehearsal("B")
        for change in (
            dict(map_matches=False),
            dict(owns_control=False),
            dict(avoidance_ready=False),
            dict(scan_age=float("nan")),
            dict(pose_age=2),
            dict(velocity=0.1),
            dict(pose=course.Pose(1, 2, 3)),
        ):
            nav = Mock()
            m = Mission("A", nav)
            m.start(0.0, replace(r.car.observe(), **change))
            self.assertEqual(m.state, "STOPPING")
            nav.send.assert_not_called()

    def test_bad_feedback_never_reissues(self):
        for status in ("LOST", "CANCELLED", "UNKNOWN"):
            r = Rehearsal("B")
            r.car.status = status
            r.step()
            self.assertEqual(r.mission.state, "STOPPING")
            self.assertEqual(len(r.car.calls), 1)

    def test_pose_jump_and_block(self):
        for change in (dict(pose=course.Pose(0.0, 0.0, 0.0)), dict(blocked=True), dict(odom_age=2)):
            r = Rehearsal("B")
            r.mission.tick(0.1, replace(r.car.observe(), **change))
            self.assertEqual(r.mission.state, "STOPPING")
            self.assertEqual(r.car.cancel_count, 1)

    def test_continuous_stop(self):
        r = Rehearsal("A")
        while r.mission.state != "VERIFY":
            r.step()
        for _ in range(15):
            r.step()
        r.steps += 1
        r.mission.tick(r.steps / 10, replace(r.car.observe(), velocity=0.1))
        for _ in range(16):
            r.step()
        self.assertEqual(r.mission.index, 0)
        self.assertEqual(r.finish()["state"], "FINISHED")

    def test_sweeps(self):
        for bay in "AB":
            previous = course.START
            for leg, trace in zip(course.course(bay), course.traces(bay)):
                self.assertAlmostEqual(previous.distance(trace[0]), 0.0)
                self.assertAlmostEqual(previous.error(trace[0]), 0.0)
                self.assertAlmostEqual(trace[-1].distance(leg.target), 0.0)
                self.assertAlmostEqual(trace[-1].error(leg.target), 0.0)
                self.assertLess(max(a.distance(b) for a, b in zip(trace, trace[1:])), 0.01251)
                previous = leg.target

    @skipUnless((check_map.MAP_DIR / "map.yaml").exists(), "需要本机期末图")
    def test_actual_map(self):
        for bay in "AB":
            for row in course.inspect(bay):
                self.assertEqual(row["conflicts"], 0)
                if row["radius"] is not None:
                    self.assertGreaterEqual(row["radius"], 0.25)
        self.assertTrue(course.check_detour())

    def test_action_contract(self):
        target = Obj(header=Obj(), pose=Obj(position=Obj(), orientation=Obj()))
        leg = course.course("A")[10]
        goal = move_base.build_goal(leg, lambda: Obj(target_pose=target), 123)
        self.assertEqual(goal.target_pose.header.frame_id, "map")
        self.assertEqual(target.pose.position.x, leg.target.x)
        self.assertAlmostEqual(target.pose.orientation.w, math.cos(leg.target.yaw / 2))
        self.assertTrue(move_base.profile(leg)["allow_init_with_backwards_motion"])
        client = Mock()
        with self.assertRaises(RuntimeError):
            move_base.MoveBase(client, Mock()).send(leg)
        client.send_goal.assert_not_called()
