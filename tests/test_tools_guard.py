"""Exercise the device tools HTTP handler in memory, without sockets or SSH."""

import json
from email.message import Message
from io import BytesIO
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from console import server


class DeviceToolsTests(TestCase):
    def request(self, path, body=None):
        handler = server.Handler.__new__(server.Handler)
        handler.path = path
        handler.server = SimpleNamespace(server_port=8091)
        handler.headers = Message()
        handler.headers["Host"] = "127.0.0.1:8091"
        handler.headers["Origin"] = "http://127.0.0.1:8091"
        handler._json = Mock()
        if body is None:
            handler.do_GET()
        else:
            data = json.dumps(body).encode()
            handler.headers["Content-Type"] = "application/json"
            handler.headers["Content-Length"] = str(len(data))
            handler.rfile = BytesIO(data)
            handler.do_POST()
        handler._json.assert_called_once()
        return handler._json.call_args.args

    @patch.object(server, "ssh_run")
    @patch.object(server, "teleop_car_ip", return_value="127.0.0.1")
    def test_old_tab_cannot_enable_or_drive(self, car_ip, ssh):
        for linear in (0, 0.1, -0.1):
            payload = dict(linear=linear, angular=0, active=True)
            _, code = self.request("/api/teleop/cmd", payload)
            self.assertEqual(code, 410)
            with self.assertRaises(ValueError):
                server.remote_web_json("127.0.0.1", "/api/cmd", payload)
        car_ip.assert_not_called()
        ssh.assert_not_called()

    @patch.object(server, "teleop_car_ip", return_value="127.0.0.1")
    @patch.object(server, "remote_web_json", return_value={"enabled": False})
    def test_inspect_stop_and_save_still_available(self, remote, _car_ip):
        (result,) = self.request("/api/teleop/state")
        self.assertTrue(result["ok"])
        remote.assert_called_once_with("127.0.0.1", "/api/state", timeout=3.0)
        for op in ("stop", "save_map"):
            remote.reset_mock()
            (result,) = self.request(f"/api/teleop/{op}", {"linear": 0.1})
            self.assertTrue(result["ok"])
            remote.assert_called_once_with("127.0.0.1", f"/api/{op}", {}, timeout=3.0)
