"""Resident trial tests use the actual route and an in-memory planner, no ROS."""

from dataclasses import replace
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from competition.mission import LIMIT, TRIAL_LIMIT, Mission, TERMINAL
from competition.move_base import profile
from competition.rehearsal import VirtualCar
from telemetry.navigation import Run, blockers
from test_vehicle_runtime import observations


class TrialMission(TestCase):
    def setUp(self):
        self.now = 0.
        clock = patch("telemetry.navigation.time.monotonic", side_effect=lambda:self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.frame = dict(observations(), trial=True, calibrated=False, route="team",
                          amcl_covariance=[.00001,0.,0.,.00001,0.,.00001])
        self.cmd = dict(id="first", launch=True, bay="B", trial=True)
        self.car = VirtualCar("B", "normal")
        self.planner = Obj(nav=Obj(send=self.send, result=lambda:self.car.result(), cancel=lambda:self.car.cancel()),
                           close=Mock())
        self.run = Run(lambda:self.planner)
        self.run.resident = True

    def send(self, leg):
        self.car.mission = self.run.mission
        self.car.send(leg)

    def tick(self, dt=.1, **updates):
        self.now = round(self.now + dt, 5)
        self.car.advance()
        p = self.car.pose
        self.frame.update(mapped=[p.x,p.y,p.yaw], v=self.car.speed, w=self.car.turn)
        self.frame.update(updates)
        return self.run.step(self.cmd, self.frame.copy(), self.car.travel, True)

    def pause(self):
        for _ in range(3500):
            status = self.tick()
            if status["state"] in TERMINAL or status["state"] == "AWAITING":
                return status
        self.fail("trial leg did not end")

    def test_both_routes_confirm_only_before_ramp_and_parking(self):
        for bay in ("B","A"):
            self.cmd.update(id="trial" + bay, bay=bay)
            self.car = VirtualCar(bay, "normal")
            legs = course.course(bay)
            for i in (1, 9, 12):
                status = self.pause()
                self.assertEqual(status["state"], "FINISHED" if i == len(legs)-1 else "AWAITING", status)
                self.assertTrue(status["trial"])
                self.assertEqual(status["index"], i)
                self.assertEqual(self.car.calls, [item.key for item in legs[:i+1]])
                if status["state"] != "AWAITING":
                    break
                self.assertEqual(status["next_name"], legs[i+1].name)
                self.assertFalse(self.run.mission.active)
                self.assertFalse(self.run.permitted())
                # Wait over a minute at every stop despite the segment deadlines.
                for _ in range(701):
                    paused = self.tick()
                self.assertEqual(paused, status)
                self.assertEqual(len(self.car.calls), i+1)
                self.assertIn("已接受", self.run.continue_trial(self.cmd["id"], i))
                self.assertIn("拒绝", self.run.continue_trial(self.cmd["id"], i))
                self.assertEqual(len(self.car.calls), i+1)
                self.assertEqual(self.tick()["state"], "NAVIGATING")
            m = self.car.mission
            self.assertEqual([legs[e["index"]].key for e in m.events if e["state"] == "AWAITING"],
                             ["entry", "align"])
            for i, (leg, actual) in enumerate(zip(legs, m.legs)):
                if leg.key == "cross":
                    self.assertEqual(actual.speed, .14)
                    self.assertGreaterEqual(actual.timeout, 42)
                    self.assertEqual(profile(actual)["acc_lim_x"], .45)
                else:
                    self.assertLessEqual(abs(actual.speed), .08 if leg.speed > 0 else .05)
                    self.assertEqual(profile(actual)["acc_lim_x"], .35)
                self.assertEqual(profile(actual)["max_vel_x" if leg.speed > 0 else "max_vel_x_backwards"],
                                 abs(actual.speed))
                self.assertGreaterEqual(actual.timeout, leg.timeout)
                events = {e["state"]: e["t"] for e in m.events if e["index"] == i}
                hold = 0 if leg.key in ("outer", "inner", "gate", "turn") else max(.3, leg.dwell)
                self.assertAlmostEqual(events["REACHED"] - events["VERIFY"], hold)
            self.assertGreater(status["elapsed"], LIMIT)
            self.assertLess(status["elapsed"], TRIAL_LIMIT)
            self.assertNotIn("next_name", status)
            self.assertFalse(self.run.busy)
            self.assertIn("拒绝", self.run.continue_trial(self.cmd["id"], len(legs)-1))

    def test_reverse_waypoints_can_join_in_motion_but_never_skip_stop_checks(self):
        for index in (6, 7, 8):
            nav = Mock()
            nav.result.return_value = "SUCCEEDED"
            m = Mission("B", nav, trial=True)
            m.index, m.state, m.attempt = index, "NAVIGATING", 1
            m.last_pose, m.deadline, m.active = m.leg.target, 60, True
            obs = replace(self.car.observe(), pose=m.last_pose, velocity=-.04)
            m.tick(.1, obs)
            nav.send.assert_called_once_with(m.legs[index+1])

        for index, state, attempt, trial, rear in (
            (6, "REACHED", 0, True, True),   # changing direction
            (7, "RETRY", 1, True, True),     # new plan
            (7, "REACHED", 0, False, True),  # formal mission
            (7, "REACHED", 0, True, False),  # rear obstructed
            (10, "AWAITING", 0, True, True), # parking
        ):
            nav = Mock()
            m = Mission("A", nav, trial=trial)
            m.index, m.state, m.attempt = index, state, attempt
            m.dispatch(replace(self.car.observe(), pose=m.leg.start, velocity=-.04, rear_clear=rear))
            nav.send.assert_not_called()
            self.assertEqual(m.state, "STOPPING")

    def test_second_checkpoint_rejects_ramp_confirmation_and_unstable_parking_start(self):
        self.assertEqual(self.pause()["index"], 1)
        self.assertIn("已接受", self.run.continue_trial("first", 1))
        self.assertEqual(self.pause()["index"], 9)
        self.assertIn("拒绝", self.run.continue_trial("first", 1))
        self.assertEqual(self.tick()["state"], "AWAITING")
        self.assertIn("已接受", self.run.continue_trial("first", 9))
        self.assertEqual(self.tick(v=-.04)["state"], "STOPPING")
        self.assertNotIn("park", self.car.calls)

    def test_requires_two_true_flags_resident_and_full_existing_checks(self):
        self.assertFalse(blockers(self.frame))
        for n,(resident,request,frame) in enumerate([
            (True,True,False), (True,False,True), (False,True,True),
            (True,1,True), (True,True,1), (True,False,False)
        ]):
            self.run.resident = resident
            self.cmd.update(id="denied"+str(n),trial=request)
            self.assertEqual(self.tick(trial=frame)["state"], "FAILED")
        for bad in (dict(costmap=False),dict(conflict=True),dict(scan_issue="缺扫"),
                    dict(preview=True),dict(exclusive=False),dict(localization_issue="失效")):
            self.assertTrue(blockers(dict(self.frame, trial=True, **bad)))
        self.assertFalse(self.car.calls)
        self.assertEqual(Mission("A", Mock()).legs, course.course("A"))
        self.assertEqual(Mission("A", Mock()).limit, LIMIT)

    def test_stale_duplicate_or_wrong_confirmation_never_dispatches(self):
        self.assertEqual(self.pause()["state"],"AWAITING")
        for key,index in (("old",1),("first",0),("first",True),("first",1.0)):
            self.assertIn("拒绝", self.run.continue_trial(key,index))
        self.assertIn("已接受",self.run.continue_trial("first",1))
        self.assertEqual(self.tick(.30)["state"],"AWAITING")
        self.assertEqual(self.tick()["state"],"AWAITING")
        self.assertEqual(self.car.calls,["load","entry"])
        self.run.cancel("人工撤权")
        self.assertIn("拒绝",self.run.continue_trial("first",1))
        for _ in range(6):
            self.tick()
        self.assertEqual(self.run.status["state"],"ABORTED")

    def test_fresh_stop_and_authorization_required_after_click(self):
        for n,failed in enumerate((dict(v=.08),dict(odom_age=.30),dict(scan_issue="失效"),
                                    dict(trial=False),dict(costmap=False))):
            self.cmd.update(id="run"+str(n))
            self.car = VirtualCar("B","normal")
            self.assertEqual(self.pause()["state"], "AWAITING")
            self.assertIn("已接受", self.run.continue_trial(self.cmd["id"],1))
            self.assertEqual(self.tick(**failed)["state"],"STOPPING")
            self.frame.update(trial=True,scan_issue="",front_clear=True,costmap=True,odom_age=.01)
            for _ in range(6):
                self.tick()
            self.assertEqual(self.car.calls, ["load","entry"])

    def test_obstacle_while_parked_invalidates_click_without_losing_checkpoint(self):
        self.assertEqual(self.pause()["index"], 1)
        for fault in (dict(front_clear=False), dict(front_obstacle=True, front_clear=False)):
            self.assertIn("已接受", self.run.continue_trial("first", 1))
            status = self.tick(**fault)
            self.assertEqual(status["state"], "AWAITING")
            self.assertTrue(status["confirmation_issue"])
            self.assertIn("拒绝", self.run.continue_trial("first", 1))
            self.assertEqual(self.tick(front_clear=True, front_obstacle=False)["state"], "AWAITING")
            self.assertEqual(self.car.calls, ["load", "entry"])

    def test_ramp_boost_restricted_to_exact_axis_and_speed(self):
        from competition.move_base import MoveBase
        nav = MoveBase(Mock(), Mock(), Mock())
        nav.trial = True
        entry, cross = course.course("A")[1:3]
        for leg in (entry, replace(cross, speed=.141), replace(cross, axis_limit=0),
                    replace(cross, target=entry.target), replace(cross, via=entry.via)):
            with self.assertRaisesRegex(RuntimeError, "速度超限"):
                nav.send(leg)

    def test_trial_limits_survive_future_bay_and_dwell_changes(self):
        self.assertEqual(self.pause()["state"],"AWAITING")
        self.assertTrue(self.run.change_bay("first","A")[0])
        self.assertIn("已将", self.run.change_dwell("first",dict(leg="park",seconds=9)))
        self.assertEqual(self.run.mission.legs[10].dwell,9)
        self.assertEqual(self.run.mission.legs[2].speed, .14)
        self.assertTrue(all(-.05 <= l.speed <= .08 for l in self.run.mission.legs if l.key != "cross"))
        self.run.continue_trial("first",1)
        self.assertFalse(self.run.change_bay("first","B")[0])

    def test_reverse_sample_denies_motion_then_recovers_only_when_stopped(self):
        self.tick()
        self.assertTrue(self.tick(v=-.022)["trial_hold"])
        self.assertFalse(self.run.permitted())
        self.assertTrue(self.tick(v=0., w=0., odom_age=.01)["trial_hold"])
        self.assertTrue(self.tick(v=0., w=0., odom_age=.11)["trial_hold"])
        self.assertNotIn("trial_hold", self.tick(v=0., w=0., odom_age=.01))
        self.assertEqual(self.car.calls, ["load"])
        self.assertTrue(self.tick(v=-.022)["trial_hold"])
        self.assertEqual(self.tick(v=-.022)["state"], "STOPPING")

    def test_checkpoint_mismatch_discards_click_and_requires_new_confirmation(self):
        self.assertEqual(self.pause()["index"], 1)
        p = self.car.pose
        off = [p.x+.05, p.y, p.yaw]
        self.assertIn("已接受", self.run.continue_trial("first", 1))
        self.assertTrue(self.tick(mapped=off)["confirmation_issue"])
        self.assertEqual(self.tick()["state"], "AWAITING")
        self.assertEqual(self.car.calls, ["load", "entry"])
        for _ in range(5):
            status = self.tick(mapped=off)
        self.assertEqual(status["state"], "STOPPING")

    def test_one_bad_arrival_does_not_consume_retry(self):
        nav = Mock()
        nav.result.return_value = "SUCCEEDED"
        m = Mission("A", nav, trial=True)
        m.state, m.attempt, m.active, m.deadline = "NAVIGATING", 1, True, 50
        p = m.last_pose = m.leg.target
        good = replace(self.car.observe(), pose=p)
        off = replace(good, pose=replace(p, x=p.x+.12))
        m.tick(.1, off)
        self.assertEqual(m.state, "VERIFY")
        self.assertTrue(m.sample_hold)
        m.tick(.2, good)
        self.assertFalse(m.sample_hold)
        self.assertEqual(m.attempt, 1)
        for t in (.3, .4, .5, .6, .7):
            m.tick(t, off)
        self.assertEqual(m.state, "RETRY")
        nav.send.assert_not_called()
