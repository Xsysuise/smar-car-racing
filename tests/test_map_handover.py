"""No physical publishers, credentials, ROS master or HTTP server required."""

import base64
from math import nan
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from console import maps
from competition import check_map, course
from telemetry.handover import Handover, request
from telemetry.view import Reader, Manual


META = """image: ignored.pgm
resolution: 0.05
origin: [-1, -2, 0]
occupied_thresh: 0.65
free_thresh: 0.196
negate: 0
"""
PGM = b"P5\n2 2\n255\n" + bytes([0, 254, 205, 0])


class MapTests(unittest.TestCase):
    def test_import_does_not_open_yaml_paths(self):
        cfg = maps.selection(
            dict(
                mode="custom",
                yaml=META.replace("ignored.pgm", "/does/not/exist"),
                image=base64.b64encode(PGM).decode(),
            )
        )
        self.assertEqual(cfg["mode"], "custom")
        self.assertEqual(
            base64.b64decode(cfg["grid"]["cells"]), bytes([255, 100, 100, 0])
        )
        self.assertEqual(cfg["grid"]["origin"], [-1, -2])
        self.assertNotIn("seed", cfg)

    def test_unsupported_image_is_rejected_before_decoding(self):
        with patch("console.maps.Image.open") as decoder:
            with self.assertRaises(ValueError):
                maps.read_grid(META, b"GIF89a")
            decoder.assert_not_called()

    def test_invalid(self):
        for meta in [
            META.replace("0.05", "-1"),
            META.replace("0.05", ".nan"),
            META.replace("-2, 0", "-2, 1"),
            "{}",
        ]:
            with self.assertRaises(ValueError):
                maps.read_grid(meta, PGM)
        for p in ([nan, 0, 1], [1, 2, 9], [1], ["1", 1, 1], [False, 0, 0]):
            with self.assertRaises(ValueError):
                maps.pose_request(dict(pose=p))
        with self.assertRaises(ValueError):
            maps.selection(dict(mode="custom", image="/tmp/.", yaml=META))

    def test_blank_and_live_separate(self):
        self.assertEqual(maps.selection(dict(mode="blank"))["seed"], [0, 0, 0])
        self.assertNotIn("grid", maps.selection(dict(mode="live")))
        start = course.START
        self.assertEqual(maps.START_POSE, [start.x, start.y, start.yaw])

    @unittest.skipUnless((check_map.MAP_DIR / "map.yaml").is_file(), "需要本机期末图")
    def test_renamed_official_import(self):
        root = check_map.MAP_DIR
        config = maps.selection(
            dict(
                mode="custom",
                name="renamed.yaml",
                yaml=(root / "map.yaml").read_text(),
                image=base64.b64encode((root / "map.pgm").read_bytes()).decode(),
            )
        )
        self.assertEqual(config, maps.selection(dict(mode="race")))
        self.assertEqual(config["seed"], maps.START_POSE)
        config["seed"][2] += 1
        self.assertEqual(maps.selection(dict(mode="race"))["seed"][2], course.START.yaw)


class HandoverTests(unittest.TestCase):
    def setUp(self):
        self.now = 5.0
        self.operations = []
        self.state = dict(
            ros_ok=True,
            base_connected=True,
            enabled=False,
            linear=0,
            angular=0,
            target_linear=0,
            target_angular=0,
        )

        def api(path, payload=None):
            if path == "/api/cmd":
                self.state.update(
                    enabled=True,
                    target_linear=payload["linear"],
                    target_angular=payload["angular"],
                )
            elif path == "/api/stop":
                self.state.update(enabled=False, target_linear=0, target_angular=0)
            if payload is not None:
                self.operations.append((path, payload))
            return self.state.copy()

        self.clock = lambda: self.now
        self.shared = Handover(api, self.clock)
        self.driver = Manual(self.shared.send, self.clock)

    def test_zero_only_exemption_and_external_navigation(self):
        ros = Mock()
        ros.get_name.return_value = "/mine"
        r = Reader(ros, None)
        r.shared = self.shared
        r.conflict_until = 0

        def cmd(source, x=0):
            r.command(
                SimpleNamespace(
                    _connection_header={"callerid": source},
                    linear=SimpleNamespace(x=x),
                    angular=SimpleNamespace(z=0),
                )
            )

        cmd("/web_teleop")
        self.assertEqual(r.conflict_until, 0)
        cmd("/web_teleop", 0.01)
        self.assertGreater(r.conflict_until, 0)
        r.conflict_until = 0
        cmd("/different")
        self.assertGreater(r.conflict_until, 0)
        r.nav(SimpleNamespace(status_list=[SimpleNamespace(status=1)]))
        self.assertIn("导航", r.conflict_reason)
        self.assertFalse(self.operations)

    @patch("telemetry.handover.http.client.HTTPConnection")
    def test_loopback_only_and_no_post_on_check(self, make):
        import json

        client = make.return_value
        response = client.getresponse.return_value
        response.status = 200
        response.read.return_value = json.dumps(self.state).encode()
        self.assertTrue(Handover().check())
        make.assert_called_once_with("127.0.0.1", 8080, timeout=0.09)
        client.request.assert_called_once_with("GET", "/api/state")
        client.close.assert_called_once_with()
        response.status = 503
        with self.assertRaises(OSError):
            request("/api/state")

    def test_existing_target_not_overridden(self):
        self.state.update(enabled=True, target_linear=0.06)
        self.assertFalse(self.shared.check())
        with self.assertRaises(ValueError):
            self.shared.send(0.1, 0)
        self.assertFalse(self.operations)

    def test_changed_target_never_stopped_by_us(self):
        self.driver.update("wa", True)
        self.state.update(target_angular=-0.1)
        self.assertFalse(self.shared.check())
        self.driver.update()
        self.assertEqual([x[0] for x in self.operations], ["/api/cmd"])

    def test_watchdog_stop_and_release(self):
        self.driver.update("w", False)
        self.driver.update("", True)
        self.assertTrue(self.shared.check())
        self.assertFalse(self.operations)
        self.driver.update("sa", True)
        self.assertEqual(
            self.operations[0][1], dict(active=True, linear=-0.1, angular=-0.24)
        )
        self.now += 0.30
        self.driver.watchdog()
        self.driver.watchdog()
        self.assertEqual(self.operations[1:], [("/api/stop", {})])
        self.assertIsNone(self.shared.target)
        self.state["base_connected"] = False
        self.assertFalse(self.shared.check())
        self.shared.call = Mock(side_effect=TimeoutError())
        self.assertFalse(self.shared.check())
