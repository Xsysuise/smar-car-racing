"""No network, hardware or ROS installation required."""

import csv
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

from console.exchange import Exchange, export
from telemetry import agent
from telemetry.signals import Signals
from telemetry.storage import BATCH, Store

SESSION = "1" * 32


class JournalTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.car = Store(self.root / "car", 300)
        self.pc = Store(self.root / "pc", 300)

    def add(self, count, session=SESSION):
        for i in range(count):
            self.car.append(session, 1700000000 + i, "team", {"speed": i * 0.01, "flags": ""})

    def test_batched_replay_and_restart(self):
        self.add(BATCH + 7)
        first = self.car.batch("-", 0)
        self.assertEqual(self.pc.accept(first), 7)
        self.assertEqual(self.pc.accept(first), 7)
        pc = Store(self.root / "pc", 300)
        self.assertEqual(pc.accept(self.car.batch(pc.meta()["origin"], int(pc.meta()["cursor"]))), 0)
        self.assertEqual(pc.sessions()[0]["count"], BATCH + 7)
        self.assertEqual(pc.recent()[-1]["seq"], BATCH + 7)

    def test_bad_batches_are_atomic(self):
        self.add(4)
        for bad in ("gap", "nan", "text", "truncated"):
            page = self.car.batch("-", 0)
            if bad == "gap":
                del page["rows"][2]
            elif bad == "nan":
                page["rows"][3]["values"]["speed"] = float("nan")
            elif bad == "text":
                page["rows"][2]["values"]["extra"] = "not in schema"
            else:
                page["rows"].pop()
            with self.assertRaises(ValueError):
                self.pc.accept(page)
            self.assertEqual(self.pc.recent(), [])
            self.assertNotIn("cursor", self.pc.meta())
        self.pc.accept(self.car.batch("-", 0))
        self.assertEqual(len(self.pc.recent()), 4)

    def test_retention_and_replacement(self):
        self.car.limit = 3
        self.add(6)
        self.pc.accept(self.car.batch("-", 0))
        self.assertEqual(self.pc.meta()["missed"], "3")
        self.assertEqual(self.pc.recent()[0]["seq"], 4)
        other = Store(self.root / "replacement", 3)
        other.append("2" * 32, 1700000030, "shared", dict(ros=False, flags="ROS_OFFLINE"))
        self.pc.accept(other.batch(self.pc.meta()["origin"], 6))
        self.assertEqual(self.pc.meta()["cursor"], "1")
        self.assertEqual(len(self.pc.sessions()), 2)
        self.assertEqual(self.pc.recent()[0]["profile"], "shared")
        self.assertEqual(len(self.pc.recent(SESSION)), 3)
        self.pc.limit = 2
        self.pc.accept(other.batch(self.pc.meta()["origin"], 1))
        self.assertEqual(sum(s["count"] for s in self.pc.sessions()), 2)

    def test_safe_exports(self):
        self.add(3)
        self.pc.accept(self.car.batch("-", 0))
        rows = self.pc.recent()
        self.assertEqual(rows, [json.loads(x) for x in export(rows, "jsonl").splitlines()])
        csvrows = list(csv.DictReader(export(rows, "csv").lstrip("\ufeff").splitlines()))
        self.assertEqual(len(csvrows), 3)
        self.assertEqual(csvrows[1]["speed"], "0.01")
        self.assertEqual(csvrows[1]["cmd_v"], "")
        with self.assertRaises(ValueError):
            self.pc.recent("bad-id")
        with self.assertRaises(ValueError):
            export(rows, "html")

    def test_link_loss_backfill_and_stop(self):
        address = "127.0.0.1"
        calls = []

        def fetch(ip, cmd, timeout):
            self.assertEqual(ip, address)
            verb, origin, cursor = cmd.split()[-3:]
            calls.append(verb)
            data = self.car.batch(origin, int(cursor))
            return json.dumps(dict(data, running=verb != "off", profile="team")), 0

        desk = Exchange(self.root / "client", address, fetch)
        desk.command(dict(action="team"))
        self.add(3)
        desk.sync()
        self.assertEqual(desk.status()["cursor"], 3)
        self.add(5)
        desk.transport = lambda *a, **k: ("", 255)
        with self.assertRaises(ConnectionError):
            desk.sync()
        self.assertEqual(desk.status()["cursor"], 3)
        desk = Exchange(self.root / "client", address, fetch)
        desk.sync()
        self.assertEqual(desk.status()["cursor"], 8)
        with self.assertRaises(ValueError):
            desk.command({"action": "shared"})
        desk.command(dict(action="stop"))
        desk.sync()
        self.assertEqual(desk.status()["desired"], "off")
        self.assertEqual(calls, ["team", "team", "off"])
        self.add(1)
        desk.command(dict(action="pull"))
        desk.sync()
        self.assertEqual(desk.status()["desired"], "off")
        self.assertEqual(desk.status()["cursor"], 9)
        self.assertEqual(calls[-1], "pull")
        self.assertEqual(Exchange(self.root / "client", "127.0.0.2", fetch).desired, "off")

    def test_only_fixed_actions(self):
        transport = Mock()
        desk = Exchange(self.root / "client", "", transport)
        with self.assertRaises(ValueError):
            desk.command(dict(action="team"))
        desk = Exchange(self.root / "client", "127.0.0.1", transport)
        for args in ({"action": "go"}, {"action": "shared", "args": "anything"}, {"action": "../"}, {}):
            with self.assertRaises(ValueError):
                desk.command(args)
        desk.sync()
        transport.assert_not_called()

    @patch.dict(os.environ)
    @patch.object(agent, "master_pid", return_value=None)
    def test_offline_master_and_lease(self, master):
        with patch.object(agent, "launch") as launch, patch.object(agent, "subscribe") as subscribe:
            agent.exchange(self.car, "pull", "-", 0)
            launch.assert_not_called()
            agent.exchange(self.car, "team", "-", 0)
            launch.assert_called_once()
            with patch.object(
                agent.time, "sleep", side_effect=lambda t: agent.exchange(self.car, "off", "-", 0)
            ):
                with patch.object(agent.signal, "signal"):
                    agent.record(self.car)
            subscribe.assert_not_called()
            self.assertFalse(agent.running(self.car))
            page = self.car.batch("-", 0)
            self.assertEqual(page["rows"][0]["values"]["flags"], "ROS_OFFLINE")
            with self.car.db() as db:
                self.car.put(db, "desired", "shared")
                self.car.put(db, "until", 0)
            with patch.object(agent.signal, "signal"):
                agent.record(self.car)
            self.assertEqual(self.car.batch("-", 0)["last"], 1)


class SignalTests(unittest.TestCase):
    def test_rates_and_missing_values(self):
        self.t = 0.0
        s = Signals(lambda: self.t)
        scan = Obj(ranges=[0.0, 1.0, float("inf"), float("nan")], range_min=0.1, range_max=10.0)
        s.scan(scan)
        s.command(Obj(linear=Obj(x=-0.1), angular=Obj(z=0.2)))
        self.assertEqual(s.snapshot(True)["cmd_v"], -0.1)
        self.t = 1.0
        s.scan(scan)
        row = s.snapshot(True)
        self.assertEqual(row["scan_valid"], 25)
        self.assertIn("SCAN_GAP", row["flags"])
        self.assertNotIn("cmd_v", row)
        self.t = 6.0
        row = s.snapshot(True)
        self.assertEqual(row["scan_hz"], 0.0)
        self.assertIn("SCAN_STALE", row["flags"])
        self.assertNotIn("scan_valid", row)
        self.assertIsNone(s.snapshot(False)["scan_hz"])

    def test_pose_frames(self):
        s = Signals()
        pose = Obj(position=Obj(x=2.0, y=3.0), orientation=Obj(x=0, y=0, z=0, w=1))
        msg = Obj(pose=Obj(pose=pose), twist=Obj(twist=Obj(linear=Obj(x=0.2), angular=Obj(z=0))))
        s.odom(msg)
        pose.position.x = 9
        s.amcl(msg)
        s.imu(Obj(orientation=pose.orientation, orientation_covariance=[0]))
        s.nav(Obj(status_list=[]))
        values = s.snapshot(True)
        self.assertEqual((values["map_x"], values["odom_x"], values["nav"]), (9, 2.0, "IDLE"))
        self.assertEqual(values["pitch"], 0)
        self.assertNotIn("map_x", s.snapshot(False))
