"""Private launch and navigation preflight. Never invoke ROS, sockets or hardware."""

import ast
import json
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock

from fusion.live import OWNERS, STATUS
from telemetry.view import CONVERTER, DRIVER


ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "car_packages/scorpio_web_teleop"
MASTER = "http://127.0.0.1:11321"


class FusionLaunch(TestCase):
    def test_one_chassis_no_second_tf_or_keyboard(self):
        launch = ET.parse(PKG / "launch/driver_fusion.launch")
        group = launch.find("group")
        self.assertIn("ROS_HOSTNAME", group.get("if"))
        self.assertIn(MASTER + "/", group.get("if"))
        self.assertEqual(
            {item.get("file").split("/")[-1] for item in group.findall("include")},
            {"scorpio_description_silver.launch", "d435.launch", "g6_lidar.launch",
             "car_rf2o.launch.xml", "ekf.launch"},
        )
        args = {a.get("name"): a.get("value") for a in group.findall("include/arg")}
        self.assertEqual(args, {"dp_rgist": "true", "profile": "baseline"})
        self.assertEqual(group.find("rosparam").get("file"), "$(find scorpio_base)/cfg/device_config.yaml")
        self.assertEqual(group.find("param[@name='/camera/realsense2_camera/publish_tf']").get("value"), "false")
        nodes = group.findall("node")
        self.assertEqual(len(nodes), 3)
        self.assertEqual({"/" + n.get("name") for n in nodes}, {CONVERTER, DRIVER, "/race_fusion"})
        self.assertTrue(all(n.get("required") == "true" for n in nodes))
        base = group.find("node[@type='run_encoder.sh']")
        self.assertEqual(base.get("args"), "/dev/ttyS0")
        self.assertEqual({p.get("name"): (p.get("type"), p.get("value"))
                          for p in base.findall("param")}, {
            "hall_encoder": ("bool", "false"), "static_test": ("bool", "false"),
            "limited_speed": ("double", "3.0"),
        })

    def test_wrappers_reject_non_team_context_and_relay_arguments(self):
        with tempfile.TemporaryDirectory() as home:
            root = Path(home) / "xsysuise_racing"
            (root / "repo").mkdir(parents=True)
            encoder = root / "run/build-encoder/scorpio_base_encoder_node"
            encoder.parent.mkdir(parents=True)
            for stub in (encoder, root / "python3"):
                stub.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
                stub.chmod(0o700)
            env = dict(HOME=home, PATH=str(root) + ":/usr/bin:/bin", ROS_HOSTNAME="127.0.0.1",
                       SCORPIO_TRACK_SESSION="local", ROS_MASTER_URI=MASTER)
            for name, args, prefix in (
                ("run_encoder.sh", ["/dev/ttyS0", "__name:=scorpio_base_driver"], []),
                ("run_fusion.sh", ["__name:=race_fusion"], ["-Bu", "-m", "fusion.live"]),
            ):
                cmd = [str(PKG / "scripts" / name)] + args
                for key, invalid in (("ROS_HOSTNAME", "localhost"), ("SCORPIO_TRACK_SESSION", ""),
                                     ("ROS_MASTER_URI", MASTER + "//"), ("ROS_MASTER_URI", "http://127.0.0.1:11311")):
                    out = subprocess.run(cmd, env={**env, key: invalid}, capture_output=True)
                    self.assertNotEqual(out.returncode, 0)
                    self.assertEqual(out.stdout, b"")
                for uri in (MASTER, MASTER + "/"):
                    out = subprocess.check_output(cmd, env=dict(env, ROS_MASTER_URI=uri), text=True)
                    self.assertEqual(out.splitlines(), prefix + args)


class NavigationPreflight(TestCase):
    def setUp(self):
        # Execute only the two preflight predicates from the embedded Python.
        # All graph data, status messages and clocks are local test doubles.
        shell = (ROOT / "scripts/race_stack.sh").read_text()
        code = shell.split('timeout 12s python3 -B - "$mode" <<\'PY\'\n')[1].split("\nPY\n")[0]
        tree = ast.parse(code)
        tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef) or
                     (isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "expected")]
        self.ros = Mock()
        self.ros.get_time.return_value = 10.0
        self.ros.get_param.return_value = False
        self.ros.get_master().getUri.return_value = (1, "", MASTER + "/")
        self.env = dict(rospy=self.ros, pid=1, master_pid=lambda uri: 1, uri=MASTER,
                        DRIVER=DRIVER, CONVERTER=CONVERTER, OWNERS=OWNERS, STATUS=STATUS,
                        automatic=True, json=json, time=time)
        exec(compile(tree, "race_stack.sh", "exec"), self.env)
        self.pubs = {k: [v] for k, v in self.env["expected"].items()}
        self.subs = {"/cmd_vel": [CONVERTER], "/ackermann_cmd": [DRIVER]}
        self.ros.get_master().getSystemState.side_effect = lambda: (
            1, "", [list(self.pubs.items()), list(self.subs.items()), []])

    def test_conflicting_or_missing_sources_and_broken_converter(self):
        check = self.env["inspect_graph"]
        check()
        for topic in ("/scan", "/odom_rf2o", "/fusion/raw/encoder", "/imu_data",
                      "/fusion/rear/odometry", "/fusion/scan", "/odometry/filtered", STATUS, "/ackermann_cmd"):
            source = self.pubs.pop(topic)
            for bad in ([], ["/other"], source + ["/other"]):
                self.pubs[topic] = bad
                with self.assertRaises(SystemExit):
                    check()
            self.pubs[topic] = source
        self.pubs["/cmd_vel"] = ["/teleop"]
        with self.assertRaises(SystemExit):
            check()
        self.pubs.pop("/cmd_vel")
        self.subs.clear()
        with self.assertRaises(SystemExit):
            check()

    def test_status_requires_owner_freshness_and_automatic_continuity(self):
        def valid(owner="/race_fusion", **changes):
            payload = dict(dict(stamp=9.9, ready=True, continuity=True, scan_issue=""), **changes)
            self.env["fusion_status"](Obj(data=json.dumps(payload), _connection_header={"callerid": owner}))
            return self.env["last_fusion"] > 0

        self.assertTrue(valid())
        self.assertFalse(valid(owner="/other"))
        self.assertFalse(valid(ready=False))
        self.assertFalse(valid(stamp=9.0))
        self.assertFalse(valid(stamp=11.0))
        self.assertFalse(valid(continuity=False))
        self.assertFalse(valid(scan_issue="覆盖不足"))
        self.env["automatic"] = False
        self.assertTrue(valid(continuity=False))
