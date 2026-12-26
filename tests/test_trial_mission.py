"""Resident trial tests use the actual route and an in-memory planner, no ROS."""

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
        for _ in range(1100):
            status = self.tick()
            if status["state"] in TERMINAL or status["state"] == "AWAITING":
                return status
        self.fail("trial leg did not end")

    def test_both_routes_pause_after_each_dwell_wait_time_excluded(self):
        for bay in ("B","A"):
            self.cmd.update(id="trial" + bay, bay=bay)
            self.car = VirtualCar(bay, "normal")
            legs = course.course(bay)
            for i, leg in enumerate(legs):
                status = self.pause()
                self.assertEqual(status["state"], "FINISHED" if i == len(legs)-1 else "AWAITING", status)
                self.assertTrue(status["trial"])
                self.assertEqual(status["index"], i)
                self.assertEqual(self.car.calls, [item.key for item in legs[:i+1]])
                actual = self.car.leg
                self.assertLessEqual(abs(actual.speed), .08 if leg.speed > 0 else .05)
                self.assertEqual(profile(actual)["max_vel_x" if leg.speed > 0 else "max_vel_x_backwards"],
                                 abs(actual.speed))
                self.assertGreaterEqual(actual.timeout, leg.timeout)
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
            self.assertGreater(status["elapsed"], LIMIT)
            self.assertLess(status["elapsed"], TRIAL_LIMIT)
            self.assertNotIn("next_name", status)
            self.assertFalse(self.run.busy)
            self.assertIn("拒绝", self.run.continue_trial(self.cmd["id"], len(legs)-1))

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
        for key,index in (("old",0),("first",1),("first",False),("first",.0)):
            self.assertIn("拒绝", self.run.continue_trial(key,index))
        self.assertIn("已接受",self.run.continue_trial("first",0))
        self.assertEqual(self.tick(.30)["state"],"AWAITING")
        self.assertEqual(self.tick()["state"],"AWAITING")
        self.assertEqual(self.car.calls,["load"])
        self.run.cancel("人工撤权")
        self.assertIn("拒绝",self.run.continue_trial("first",0))
        for _ in range(6):
            self.tick()
        self.assertEqual(self.run.status["state"],"ABORTED")

    def test_fresh_stop_and_authorization_required_after_click(self):
        for n,failed in enumerate((dict(v=.08),dict(odom_age=.30),dict(scan_issue="失效"),
                                    dict(trial=False),dict(front_clear=False),dict(costmap=False))):
            self.cmd.update(id="run"+str(n))
            self.car = VirtualCar("B","normal")
            self.assertEqual(self.pause()["state"], "AWAITING")
            self.assertIn("已接受", self.run.continue_trial(self.cmd["id"],0))
            self.assertEqual(self.tick(**failed)["state"],"STOPPING")
            self.frame.update(trial=True,scan_issue="",front_clear=True,costmap=True,odom_age=.01)
            for _ in range(6):
                self.tick()
            self.assertEqual(self.car.calls, ["load"])

    def test_trial_limits_survive_future_bay_and_dwell_changes(self):
        self.assertEqual(self.pause()["state"],"AWAITING")
        self.assertTrue(self.run.change_bay("first","A")[0])
        self.assertIn("已将", self.run.change_dwell("first",dict(leg="park",seconds=9)))
        self.assertEqual(self.run.mission.legs[10].dwell,9)
        self.assertTrue(all(-.05 <= l.speed <= .08 for l in self.run.mission.legs))
        self.run.continue_trial("first",0)
        self.assertFalse(self.run.change_bay("first","B")[0])
