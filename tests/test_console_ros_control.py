"""Isolated unit and shell tests. No network, ROS, system manager or hardware."""
from contextlib import ExitStack
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from console import ros_control as ros
from telemetry.onboard import IDLE, STOP, Station, session_guard, waiting
from telemetry.view import CONVERTER, DRIVER


class RosControl(TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.tmp = Path(stack.enter_context(TemporaryDirectory()))
        self.track = dict(LoadState="not-found", ActiveState="inactive", MainPID="0")
        self.supervisor = dict(LoadState="loaded", ActiveState="active",
                               FragmentPath=str(ros.REPO / "scripts" / ros.SUPERVISOR))
        self.ports = set()
        for name, obj in dict(RUNTIME=self.tmp, DEGRADED=self.tmp / "degraded", RETRY=self.tmp / "retry",
                              _frame=Mock(return_value=waiting()), _hardware=Mock(return_value=True),
                              _topics=Mock(return_value=({"/ackermann_cmd": [CONVERTER]},
                                    {"/cmd_vel": [CONVERTER], "/ackermann_cmd": [DRIVER]})),
                              _listening=self.ports.__contains__, _run=Mock(),
                              _service=lambda n: self.track if n == ros.UNIT else self.supervisor).items():
            stack.enter_context(patch.object(ros, name, obj))
        stack.enter_context(patch("telemetry.onboard.RaceMatcher"))
        stack.enter_context(patch.object(ros.time, "sleep"))

    def live(self):
        self.track.update(ActiveState="active", LoadState="loaded", MainPID="1000",
                          Transient="yes", InvocationID="session")
        self.ports.add(11321)
        mock = patch.object(ros, "_mode", side_effect=lambda unit: "preview" if unit["MainPID"] == "1000" else "idle")
        mock.start()
        self.addCleanup(mock.stop)
        ros._frame.return_value = dict(waiting(), service="ready", v=0., w=0., odom=[0.,0.,0.],
                                       odom_age=.03, conflict=False, bridge=True, planner=False)

    def test_checks_never_start_and_detect_shared_or_unknown_master(self):
        self.assertTrue(ros._control("check")["canStart"])
        for port in (11311, 11321, 11342, 8180):
            self.ports.add(port)
            self.assertFalse(ros._inspect()["canStart"])
            with self.assertRaises(RuntimeError):
                ros._control("start")
            self.ports.clear()
        ros._run.assert_not_called()

    def test_start_once_preview_no_drive(self):
        def launch(*args, **kwargs):
            self.live()
            ros._frame.return_value.update(planner=True, teb=True)
        ros._run.side_effect = launch
        self.assertTrue(ros._control("start")["running"])
        ros._run.assert_called_once_with("bash", "scripts/track_session.sh", "--hardware-handover",
                                        "--preview", timeout=8)
        with self.assertRaises(RuntimeError):
            ros._control("start")
        self.assertEqual(ros._run.call_count, 1)

    def test_recover_only_missing_supervisor_and_refuse_unconfirmed(self):
        ros._control("recover")
        ros._run.assert_not_called()
        self.supervisor["ActiveState"] = "inactive"
        ros._run.side_effect = lambda *a, **kw: self.supervisor.update(ActiveState="active")
        ros._control("recover")
        ros._run.assert_called_once_with("systemctl", "--user", "start", ros.SUPERVISOR, timeout=6)
        (self.tmp / "active-run").touch()
        for action in ("recover", "start", "stop"):
            with self.assertRaises(RuntimeError):
                ros._control(action)
        self.assertEqual(ros._run.call_count, 1)

    def test_navigation_retry_only_same_preview_invocation(self):
        self.live()
        ros.DEGRADED.write_text("different:1")
        self.assertFalse(ros._inspect()["retryNavigation"])
        ros.DEGRADED.write_text("session:2")
        self.assertTrue(ros._inspect()["retryNavigation"])
        def consume(_):
            self.assertEqual(ros.RETRY.read_text(), "session:2\n")
            ros.RETRY.unlink()
            ros.DEGRADED.write_text("session:3")
        ros.time.sleep.side_effect = consume
        ros._control("recover")
        self.assertFalse(ros.RETRY.exists())
        ros._run.assert_not_called()

    def test_only_stopped_owned_session_may_stop(self):
        self.live()
        frame = ros._frame.return_value
        self.assertTrue(ros._inspect()["canStop"])
        for change in (dict(v=.1), dict(driving=True), dict(maintenanceGuard=False),
                       dict(odom_age=.26), dict(unconfirmed="previous"), dict(conflict=True),
                       dict(relocation={"state":"MATCHING"}), dict(mission={"state":"NAVIGATING"})):
            with patch.dict(frame, change), self.assertRaises(RuntimeError):
                ros._control("stop")
        ros._run.assert_not_called()
        def shutdown(*args, **kwargs):
            self.track.update(MainPID="0")
            self.ports.clear()
            ros._frame.return_value = waiting()
        ros._run.side_effect = shutdown
        self.assertFalse(ros._control("stop")["running"])
        ros._run.assert_called_once_with("systemctl", "--user", "stop", ros.UNIT, timeout=24)

    def test_concurrent_manual_or_launch_cannot_cross_shutdown(self):
        loop = Mock()
        loop.run = SimpleNamespace(busy=False, unconfirmed=False)
        loop.exchange.return_value = waiting()
        station = Station(loop, Mock(), self.tmp)
        with session_guard(self.tmp, exclusive=True):
            for cmd in (dict(manual=True, key=""), dict(IDLE, mission=dict(id="new", bay="B", launch=True))):
                with self.assertRaises(RuntimeError):
                    station.exchange(1, cmd, 0, 0)
            station.exchange(1, IDLE, 0, 0)
            station.exchange(1, STOP, 0, 0)
            loop.interrupt.assert_called_once()
        with session_guard(self.tmp):
            pass

    def test_fixed_ssh_request_no_untrusted_commands(self):
        with patch.object(ros.subprocess, "run", return_value=SimpleNamespace(
                returncode=0, stdout=json.dumps(dict(checks=[])))) as run:
            ros.check("192.168.0.8")
            self.assertIn("StrictHostKeyChecking=yes", run.call_args[0][0])
            self.assertIn("-m console.ros_control check", run.call_args[1]["input"])
            with self.assertRaises(ValueError):
                ros.start("127.0.0.1; date")
            self.assertEqual(run.call_count, 1)
