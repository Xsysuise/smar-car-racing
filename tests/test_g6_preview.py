"""No ROS master or physical serial port. Exercise both verified G6 readbacks."""

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import MagicMock, Mock, patch
import xml.etree.ElementTree as ET

from car_packages.scorpio_web_teleop.scripts import g6_partial as g6
from test_g6_unpack import port_for


class Preview(TestCase):
    def test_modes_are_mutually_exclusive(self):
        launch = ET.parse(Path(g6.__file__).parent.parent / "launch/driver_fusion.launch")
        self.assertEqual(launch.find("arg[@name='preview']").get("default"), "false")
        sdk = launch.find("./group/include[@unless='$(arg preview)']")
        preview = launch.find("./group/group[@if='$(arg preview)']")
        self.assertEqual(sdk.find("arg").get("value"), "baseline")
        self.assertEqual(preview.find("include/arg").get("value"), "partial")
        self.assertEqual(preview.find("param[@name='/ydlidar_lidar_publisher/rotation_setting']").get("value"), "auto")

    def test_readback_selects_matching_window_without_a_rate_write(self):
        with patch.object(g6.time, "sleep"):
            for actual in (740, 1040):
                port = port_for(actual)
                self.assertEqual(g6.start(port, Mock(), "auto"), actual)
                self.assertEqual([c.args[0] for c in port.write.call_args_list],
                                 [bytes((0xa5, op)) for op in (0x65, 0x90, 0xd1, 0x93, 0x0d, 0x92, 0x60)])

    def test_observed_stop_codes_warn_but_hardware_errors_stop_before_scan(self):
        with patch.object(g6.time, "sleep"):
            for code in ("110000", "200000", "020000", "ff0000", "110100"):
                port, ros = port_for(1040), Mock()
                replies = list(port.read.side_effect)
                replies[-2] = bytes.fromhex(code)
                port.read.side_effect = replies
                if code in ("110000", "200000"):
                    self.assertEqual(g6.start(port, ros, "auto"), 1040)
                    self.assertEqual(ros.logwarn.call_args.args[-1], code)
                else:
                    with self.assertRaisesRegex(RuntimeError, "hardware error"):
                        g6.start(port, ros, "auto")
                    self.assertNotIn(b"\xa5\x60", [c.args[0] for c in port.write.call_args_list])

    def test_cleanup_after_failure_and_no_sdk_fallback(self):
        for actual in (740, 1040, 840):
            port = port_for(actual)
            serial = MagicMock()
            serial.Serial.return_value.__enter__.return_value = port
            graph, ros = Mock(), Mock()
            graph.MasterError = LookupError
            graph.Master.return_value.getSystemState.return_value = ([], [], [])
            graph.Master.return_value.lookupNode.side_effect = LookupError
            ros.get_param.side_effect = [True, "auto"]
            ros.get_published_topics.return_value = []
            packages = {"serial": serial, "rosgraph": graph, "rospy": ros,
                        "sensor_msgs": MagicMock(),
                        "sensor_msgs.msg": SimpleNamespace(LaserScan=Mock, PointCloud2=Mock),
                        "sensor_msgs.point_cloud2": SimpleNamespace(create_cloud_xyz32=Mock())}
            with patch.dict(sys.modules, packages), patch.object(g6.fcntl, "ioctl"), \
                    patch.object(g6.time, "sleep"), patch.object(g6, "stream", side_effect=RuntimeError("lost")) as stream:
                with self.assertRaises(RuntimeError):
                    g6.main()
                if actual in (740, 1040):
                    self.assertEqual(stream.call_args.args[4], actual)
                else:
                    stream.assert_not_called()
                    ros.Publisher.assert_not_called()
                    self.assertNotIn(b"\xa5\x60", [c.args[0] for c in port.write.call_args_list])
                port.write.assert_called_with(b"\xa5\x65")
                serial.Serial.return_value.__exit__.assert_called_once()
