"""Exercise the control boundary with fake SSH, NetworkManager and hardware."""
import json
import tempfile
import threading
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch

from console import devices
from console.exchange import Exchange
from console.live import Live
from telemetry.onboard import IDLE, waiting

IP = "192.168.44.7"
OTHER = "192.168.33.1"


class DeviceTests(TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        root = Path(folder.name)
        self.config = root / "connection.env"
        self.config.write_text(f"OTHER=keep\nSCORPIO_WIRED_IP={IP}\n")
        with patch("console.live.reference", return_value=(None, [])):
            self.live = Live(IP, root / "fake-key", IP)
        self.live.recorder.data = {"state":"idle"}
        if hasattr(self.live, "ramp"):
            self.live.ramp.data = {"state":"idle"}
        self.live.accept(waiting(), self.live.clock())
        self.exchange = Exchange(root / "log", IP, None)
        self.d = devices.Devices(self.live, self.exchange, self.config)
        self.ros = self.mock("ros_control")
        self.net = self.mock("network")
        self.net.inspect.return_value = dict(interfaces=[], profiles=[])
        self.net.connect.return_value = OTHER
        self.ros.check.return_value = dict(checks=[], canStart=True, running=False, canRecover=False)
        self.ros.recover.return_value = self.ros.check.return_value
        self.ros.start.return_value = dict(checks=[], canStop=True, running=True)
        self.ros.stop.return_value = self.ros.check.return_value

    def mock(self, name):
        p = patch.object(devices, name)
        self.addCleanup(p.stop)
        return p.start()

    def complete(self, action, **kw):
        self.d.command(dict(action=action, **kw))
        self.d.worker.join(2)
        s = self.d.status()
        self.assertFalse(s["busy"])
        return s

    def test_status_uses_recent_receipts_and_first_connection_only_lists_local_interfaces(self):
        self.d.data["checks"] = [dict(name="传感器", state="error")] * 15
        self.assertTrue(self.d.status()["online"])
        self.assertTrue(self.d.status()["waiting"])
        self.live.received -= 1
        self.assertFalse(self.d.status()["online"])
        self.net.inspect.assert_not_called()
        data = self.d.command(dict(action="interfaces"))
        self.assertEqual(data["network"], self.net.inspect.return_value)
        self.net.inspect.assert_called_once_with(IP)
        self.ros.check.assert_not_called()
        self.assertIsNone(self.d.worker)

    def test_check_during_manual_control_is_cache_only(self):
        self.live.token = "holder"
        self.assertTrue(self.d.command(dict(action="check"))["blocked"])
        self.assertIsNone(self.d.worker)
        self.assertEqual(self.live.token, "holder")
        self.assertFalse(self.live.device_busy)
        self.ros.check.assert_not_called()

    def test_only_read_only_check_until_confirmed_and_target_bound(self):
        self.assertTrue(self.complete("check")["canStart"])
        self.ros.start.assert_not_called()
        for bad in [dict(action="start"), dict(action="start",confirm=True,ip=OTHER),
                    dict(action="stop",confirm=True,ip=IP), dict(action="connect",mode="wired")]:
            with self.assertRaises(ValueError):
                self.d.command(bad)
        self.live.token = "lease"
        with self.assertRaises(ValueError):
            self.d.command(dict(action="start", ip=IP, confirm=True))
        self.live.release()
        self.assertTrue(self.complete("start", confirm=True, ip=IP)["running"])
        self.assertFalse(self.complete("stop", confirm=True, ip=IP)["running"])
        self.ros.start.assert_called_once_with(IP)
        self.assertEqual(self.live.outgoing(self.live.clock()), IDLE)

    def test_switch_is_atomic_and_does_not_store_credentials(self):
        result = self.complete("connect", confirm=True, mode="wifi", password="test-pass", ssid="car")
        self.assertEqual((result["ip"], self.exchange.address, self.live.recorder.ip), (OTHER,)*3)
        self.assertEqual(self.live.link_epoch, 1)
        text = self.config.read_text()
        self.assertIn("OTHER=keep", text)
        self.assertIn(f"SCORPIO_WIFI_IP={OTHER}", text)
        self.assertIn(f"SCORPIO_WIRED_IP={IP}", text)
        self.assertNotIn("test-pass", text + json.dumps(result))
        self.assertIsNone(self.live.frame)
        self.assertFalse(self.live.token)
        self.ros.start.assert_not_called()

    def test_failed_connection_keeps_old_target_and_manual_path(self):
        self.net.connect.side_effect = ValueError("未验证")
        old = self.config.read_bytes()
        self.assertTrue(self.complete("connect", confirm=True, mode="wired")["error"])
        self.assertEqual(self.live.ip, IP)
        self.assertEqual(self.config.read_bytes(), old)
        self.assertEqual(self.live.link_epoch, 0)
        self.assertFalse(self.live.device_busy)

    def test_recovery_keeps_map_never_starts_chassis(self):
        self.live.renderer.load_map(dict(mode="blank"))
        self.assertTrue(self.complete("check")["canRecover"])
        self.complete("recover", confirm=True)
        self.assertEqual(self.live.link_epoch, 1)
        self.assertEqual(self.live.renderer.selected["mode"], "blank")
        self.ros.recover.assert_called_once_with(IP)
        self.ros.start.assert_not_called()

    def test_nonblocking_action_does_not_allow_new_authority(self):
        resume = threading.Event()
        self.net.connect.side_effect = lambda *a, **kw: resume.wait(1) and OTHER
        self.d.command(dict(action="connect", mode="wired", confirm=True))
        try:
            self.assertTrue(self.d.status()["busy"])
            self.live.command({"action": "watch"})
            with self.assertRaisesRegex(ValueError,"切换设备"):
                self.live.command(dict(action="arm",revision=self.live.revision))
            with self.assertRaises(ValueError):
                self.d.command(dict(action="start", ip=IP, confirm=True))
        finally:
            resume.set()
            self.d.worker.join(2)
