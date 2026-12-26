"""One launch, no further host packets. Drive the resident threads on a virtual clock."""

import math
import threading
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from competition import course
from competition.mission import LIMIT
from competition.rehearsal import STEP, VirtualCar
from telemetry.navigation import GRID, Run
from telemetry.onboard import IDLE, Station
from telemetry.relocalize import Relocation
from telemetry.runtime import VehicleLoop
from telemetry.view import Controller, Topology


def twist(v=0.0, w=0.0):
    return Obj(linear=Obj(x=v), angular=Obj(z=w), _connection_header={"callerid": "/move_base"})


class Unplugged(TestCase):
    def snapshot(self):
        r = self.car.observe()
        self.reader.travel = r.travel
        self.reader.last_status = self.now
        return dict(
            grid=GRID, calibrated=True, costmap=True, conflict=False, front_clear=True,
            rear_clear=r.rear_clear, mapped=[r.pose.x, r.pose.y, r.pose.yaw],
            odom=[0, 0, 0], odom_age=r.odom_age, v=r.velocity, w=r.turn_rate,
            pose_age=r.pose_age, amcl_age=0.02, amcl_covariance=[1e-5, 0, 0, 1e-5, 0, 1e-5],
            scan_age=r.scan_age, scan=dict(seq=r.scan_seq, mount=[0, 0, 0],
                angle=-math.pi, step=math.pi / 180, mm=[900] * 360),
        )

    def send(self, leg):
        # Exercise Run.permitted and the real controller's final sensor check.
        if not self.car.permitted():
            raise RuntimeError("goal denied")
        self.car.mission = self.mission_run.mission
        VirtualCar.send(self.car, leg)
        self.reader.active_goal = self.goal.id = leg.key

    def simulate(self, scenario):
        self.now = 1000.0
        self.car = VirtualCar("B", scenario)
        self.goal = Obj(id=None)
        self.planner = Obj(nav=self.car, close=Mock(), client=Obj(
            gh=Obj(comm_state_machine=Obj(action_goal=Obj(goal_id=self.goal)))))
        self.car.send = self.send
        self.mission_run = Run(lambda: self.planner)
        self.reader = Obj(run=self.mission_run, snapshot=self.snapshot, shared=None, ros=None,
                          travel=0, planner_idle=True, conflict_until=0, active_goal=None)
        self.writes = []
        pub = Obj(get_num_connections=lambda: 1, unregister=Mock(),
                  publish=lambda msg: self.writes.append((self.goal.id, msg.linear.x, msg.angular.z)))
        controls = Controller(self.reader, True, lambda *args, **kw: pub, twist)
        loop = VehicleLoop(controls, autonomous=True)
        self.assertEqual(loop.PERIOD, STEP)
        graph = Topology(bridge=True, planner=True, global_planner=True, teb=True, exclusive=True)
        location = Relocation(self.reader, None, Obj(score=lambda p, s: 1.0), lambda: self.now)
        location.result = dict(state="READY", purpose="start")
        location.deadline = self.now + 12

        # Replace only the real-time sleeps. The worker, guard, input mailbox,
        # authorization, action cleanup and velocity gate all remain live.
        offline, done = threading.Event(), threading.Event()
        pulse, guarded = threading.Event(), threading.Event()
        inbox_get = loop.inbox.get

        def guard_wait(delay):
            guarded.set()
            while not loop.closed.is_set():
                if pulse.wait(0.02):
                    pulse.clear()
                    return loop.closed.is_set()
            return True

        def tick(timeout):
            if not offline.is_set():
                return inbox_get(timeout=timeout)
            if not self.mission_run.busy or self.now > 1000 + LIMIT + 5:
                done.set()
                return inbox_get(timeout=timeout)
            target = self.now + timeout
            for i in reversed(range(round(STEP / loop.WATCH))):
                self.now = target - i * loop.WATCH
                guarded.clear()
                pulse.set()
                if not guarded.wait(1):
                    raise RuntimeError("resident guard stopped")
            self.car.advance()
            if self.car.status == "ACTIVE":
                controls.gate.receive(twist(self.car.speed, self.car.turn))
            return None

        loop.closed.wait = guard_wait
        loop.inbox.get = tick
        with TemporaryDirectory() as tmp, patch.object(course, "CALIBRATED", True), \
                patch("telemetry.view.topology", lambda *args: graph), \
                patch("time.monotonic", lambda: self.now):
            station = Station(loop, location, Path(tmp))
            session = object()
            loop.start()
            try:
                self.assertTrue(guarded.wait(1))
                station.exchange(session, IDLE, self.now, -math.inf)
                start = dict(IDLE, mission=dict(id="lap1", bay="B", launch=True))
                frame = station.exchange(session, start, self.now, self.now)
                self.assertEqual(frame["mission"]["state"], "STARTING", frame)
                station.disconnect(session)
                self.mission_run.pending.result.result(timeout=1)
                offline.set()
                loop.inbox.put_nowait(None)  # Wake the timer without a control packet.
                self.assertTrue(done.wait(4), self.mission_run.status)
                self.assertFalse(self.mission_run.busy, self.mission_run.status)
                self.assertIsNone(loop.grant)
                self.assertGreater(self.now - controls.last, 0.45)
                station.reconcile()
                self.assertFalse(station.mark.exists())
                self.planner.close.assert_called_once()
                pub.unregister.assert_called_once()
                self.assertEqual(self.writes[-1][1:], (0.0, 0.0))
            finally:
                loop.close()

    def test_unplugged_lap(self):
        self.simulate("normal")
        self.assertEqual(self.mission_run.status["state"], "FINISHED", self.mission_run.status)
        self.assertEqual(len(self.car.calls), 13)
        self.assertEqual(self.car.calls, [leg.key for leg in course.course("B")])
        self.assertEqual({key for key, v, _ in self.writes if v}, set(self.car.calls))
        self.assertEqual(self.car.cancel_count, 0)
        self.assertAlmostEqual(self.car.pose.distance(course.START), 0.0)
        self.assertEqual(self.car.speed, 0.0)

    def test_unplugged_lidar_loss_on_ramp(self):
        self.simulate("scan")
        self.assertEqual(self.mission_run.status["state"], "FAILED", self.mission_run.status)
        self.assertIn("激光", self.mission_run.status["detail"])
        self.assertEqual(self.car.calls, ["load", "entry", "cross"])
        self.assertEqual(self.car.cancel_count, 1)
        self.assertTrue(any(key == "cross" and v > 0 for key, v, _ in self.writes))
        self.assertEqual(self.writes[-1], ("cross", 0.0, 0.0))
        self.assertEqual(self.car.speed, 0.0)
