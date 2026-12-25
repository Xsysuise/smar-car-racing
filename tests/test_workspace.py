"""Offline checks. Never connect to ROS or to the car."""
import os
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

from competition import check_map
from console import server

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "car_packages" / "scorpio_web_teleop"


class WorkspaceTests(unittest.TestCase):
    def test_launch_files(self):
        for path in (PACKAGE / "launch").glob("*.launch"):
            ET.parse(path)
            self.assertNotIn("/home/scorpio/scorpio", path.read_text())
        args = ET.parse(PACKAGE / "launch/web_teleop.launch")
        self.assertEqual(args.find(".//arg[@name='port']").get("default"), "8180")
        self.assertEqual(args.find(".//arg[@name='auto_save_interval']").get("default"), "0")
        nav = ET.parse(PACKAGE / "launch/nav_nodes.launch")
        self.assertIn("xsysuise_racing/run/maps/competition", nav.find(".//arg[@name='map_yaml']").get("default"))

    def test_no_implicit_car(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(server, "parse_env_file", return_value={}):
            self.assertEqual(server.choose_car(), ({}, [], None))

    def test_no_shared_actions(self):
        for name in ("mapping_start", "navigation_start", "wifi_join", "field_stop", "rviz_stop"):
            with self.assertRaises(ValueError):
                server.build_action(name, {})

    def test_only_team_ports(self):
        with patch.object(server, "ssh_run", return_value=('{"enabled":false}', 0)) as ssh:
            server.remote_web_json("127.0.0.1", "/api/state")
            self.assertIn("127.0.0.1:8180/api/state", ssh.call_args.args[1])
            server.basic_car("127.0.0.1")
            self.assertIn("xsysuise_racing/repo/scripts/team_env.bash", ssh.call_args.args[1])

    def test_map_geometry(self):
        square = {(i, j) for i in range(3) for j in range(3)}
        self.assertEqual(check_map.erode(square, 1, .6), {(1, 1)})
        self.assertEqual(check_map.connected({(0, 0), (1, 1)}, (0, 0)), {(0, 0)})
        self.assertEqual(check_map.connected(set(), (0, 0)), set())


if __name__ == "__main__":
    unittest.main()
