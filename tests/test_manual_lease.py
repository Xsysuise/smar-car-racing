"""In-memory car arbiter, without SSH, ROS or a vehicle."""

from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from telemetry.navigation import Run
from telemetry.onboard import IDLE, STOP, Station, operation
from telemetry.runtime import VehicleLoop
from telemetry.view import Controller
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
        self.assertTrue(self.send(HELD, gap=.36)["manualPaused"])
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
