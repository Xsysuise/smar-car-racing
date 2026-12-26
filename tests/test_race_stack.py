"""Cross-check the team navigation profile against the mission without ROS."""

import ast
import os
import stat
import subprocess
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock

import yaml

from competition import course, move_base
from telemetry.navigation import TEB, Planner

PACKAGE = Path(__file__).resolve().parents[1] / "car_packages" / "scorpio_web_teleop"


def params(name):
    return yaml.safe_load((PACKAGE / "config" / "race" / (name + ".yaml")).read_text())


class RaceStack(unittest.TestCase):
    def test_only_team_nodes_and_preview_by_default(self):
        launch = ET.parse(PACKAGE / "launch" / "race_navigation.launch")
        self.assertEqual(
            launch.find("arg[@name='enable_drive']").get("default"), "false"
        )
        group = launch.find("group")
        self.assertIn(
            "env('ROS_MASTER_URI') == 'http://127.0.0.1:11321'", group.get("if")
        )
        self.assertEqual(
            {node.get("name") for node in launch.findall(".//node")},
            {"map_server", "amcl", "move_base", "trial_anchor"},
        )
        self.assertEqual(group.find("node[@name='trial_anchor']").get("if"), "$(arg segmented)")
        self.assertEqual(group.find("node[@name='amcl']/param[@name='tf_broadcast']").get("value"), "false")
        self.assertFalse(launch.findall(".//include"))
        amcl = group.find("node[@name='amcl']")
        loads = amcl.findall("rosparam")
        self.assertEqual([item.get("file") for item in loads],
                         ["$(arg config)/amcl.yaml", "$(arg config)/amcl_trial.yaml"])
        self.assertEqual(loads[1].get("if"), "$(arg segmented)")
        self.assertEqual(params("amcl_trial")["odom_model_type"], "omni-corrected")
        self.assertTrue(all(k.startswith("odom_") for k in params("amcl_trial")))
        rules = {r.get("to"): r for r in amcl.findall("remap[@from='scan']")}
        self.assertEqual(set(rules), {"/scan", "/fusion/scan"})
        self.assertEqual(rules["/scan"].get("unless"), "$(arg enable_drive)")
        self.assertEqual(rules["/fusion/scan"].get("if"), "$(arg enable_drive)")
        planner = group.find("node[@name='move_base']")
        self.assertEqual(launch.find("arg[@name='trial']").get("default"), "false")
        self.assertEqual(launch.find("arg[@name='segmented']").get("value"),
                         "$(eval not arg('enable_drive') and arg('trial'))")
        self.assertEqual(launch.find("arg[@name='use_arbiter']").get("value"),
                         "$(eval arg('enable_drive') or arg('segmented'))")
        trial = planner.find("param[@name='xsysuise_segmented_trial']")
        self.assertEqual((trial.get("type"), trial.get("value")), ("bool", "$(arg segmented)"))
        routes = {r.get("to"): r for r in planner.findall("remap[@from='/cmd_vel']")}
        self.assertEqual(set(routes), {"/xsysuise_racing/preview/cmd_vel", "/xsysuise_racing/planner/cmd_vel"})
        self.assertEqual(routes["/xsysuise_racing/preview/cmd_vel"].get("unless"), "$(arg use_arbiter)")
        self.assertEqual(routes["/xsysuise_racing/planner/cmd_vel"].get("if"), "$(arg use_arbiter)")
        self.assertIsNotNone(planner.find("remap[@from='/move_base_simple/goal']"))
        self.assertIsNotNone(planner.find("rosparam[@ns='TebLocalPlannerROS']"))

    def test_trial_marker_must_match_current_hardware_session_and_lidar(self):
        script = (PACKAGE.parents[1] / "scripts/race_stack.sh").read_text()
        code = script.split('timeout 12s python3 -B - "$mode" <<\'PY\'\n')[1].split("\nPY\n")[0]
        tree = ast.parse(code)
        tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "verify_trial"]
        env = dict(os=os, stat=stat)
        exec(compile(tree, "race_stack.sh", "exec"), env)
        check = env["verify_trial"]
        invocation = "12ab" * 8
        with TemporaryDirectory() as root:
            marker = Path(root) / "segmented-trial"
            with self.assertRaises(SystemExit):
                check(marker, invocation, True)
            for value in (invocation, invocation + "\n"):
                marker.write_text(value)
                check(marker, invocation, True)
            for bad in (False, 1, "true", None):
                with self.assertRaises(SystemExit):
                    check(marker, invocation, bad)
            for bad in ("", "3" * 32, invocation + "\n\n", invocation + "\n" + invocation):
                marker.write_text(bad)
                with self.assertRaises(SystemExit):
                    check(marker, invocation, True)
            marker.write_text(invocation)
            link = Path(root) / "symlink"
            link.symlink_to(marker)
            with self.assertRaises(SystemExit):
                check(link, invocation, True)

    def test_new_trial_marker_lifetime_without_hardware(self):
        scripts = PACKAGE.parents[1] / "scripts"
        track = (scripts / "track_session.sh").read_text()
        race = (scripts / "race_stack.sh").read_text()
        # Run only marker setup and teardown in a temporary directory, without
        # evaluating the system manager, hardware preflight or launch commands.
        snippet = ("set -eo pipefail\nmode=$1\n"
                   + track[track.index("session_mode=$mode"):track.index("python3 -B - ")]
                   + track[track.index("\ndrivers=\n"):track.index("roslaunch -p 11321")]
                   + race[race.index("trial=false"):race.index("SCORPIO_TRIAL_REQUEST=")]
                   + 'echo "$mode $preview_arg $trial"\n'
                   + 'if [[ "$2" == replace ]]; then rm "$marker"; echo replacement > "$marker"; fi\n')
        with TemporaryDirectory() as root:
            marker = Path(root) / "run/segmented-trial"
            marker.parent.mkdir()
            def simulate(mode, action=""):
                return subprocess.run(["/bin/bash", "-c", snippet, "test", mode, action],
                                      capture_output=True, text=True, timeout=3,
                                      env=dict(PATH="/usr/bin:/bin", TEAM_ROOT=root, INVOCATION_ID="ba" * 16))
            for _ in range(2):
                self.assertEqual(simulate("--trial").stdout.strip(), "--preview preview:=true true")
                self.assertFalse(marker.exists())
            marker.write_text("7" * 32)
            self.assertEqual(simulate("--preview").stdout.strip(), "--preview preview:=true false")
            self.assertNotEqual(simulate("--trial").returncode, 0)
            self.assertEqual(marker.read_text(), "7" * 32)
            marker.unlink()
            self.assertEqual(simulate("--trial", "replace").returncode, 0)
            self.assertEqual(marker.read_text().strip(), "replacement")
            self.assertFalse(list(marker.parent.glob(".segmented-trial.*")))

    def test_move_base_noetic_planner_abort_is_distinct_from_control_abort(self):
        client = Mock()
        client.get_state.return_value = 4
        nav = move_base.MoveBase(client, Mock(), via=Mock())
        for why, expected in (("plan", True), ("control", False)):
            nav.sent = True
            client.get_goal_status_text.return_value = (
                "Failed to find a valid " + why + ". Even after executing recovery behaviors.")
            self.assertEqual(nav.result(), "ABORTED")
            self.assertEqual(nav.no_global_plan, expected)

    def test_segment_switch_and_restore_both_planners(self):
        p = Planner.__new__(Planner)
        p.local = Mock()
        p.global_planner = Mock()
        p.grid_planner = Mock()
        p.original = {}
        for client, defaults in (
            (p.local, params("teb")),
            (p.global_planner, params("move_base")["GlobalPlanner"]),
            (p.grid_planner, params("move_base")["GlobalPlannerGrid"]),
        ):
            client.get_configuration.return_value = defaults
            client.update_configuration.side_effect = lambda config: dict(config)
        for leg in course.course("B"):
            self.assertTrue(
                p.apply(move_base.profile(leg), move_base.global_profile(leg))
            )
            self.assertEqual(p.grid_planner.update_configuration.call_args,
                             p.global_planner.update_configuration.call_args)
            reverse = leg.speed < 0
            preserve_heading = reverse or leg.key == "exit"
            local = p.local.update_configuration.call_args.args[0]
            self.assertEqual(local["global_plan_overwrite_orientation"], not preserve_heading)
            self.assertEqual(local["allow_init_with_backwards_motion"], reverse)
            curve = reverse and leg.key != "park"
            self.assertEqual(local["dt_ref"], 0.15 if leg.key == "turn" else 0.20)
            self.assertEqual(local["min_turning_radius"], 0.35 if curve else 0.30)
            self.assertEqual(local["max_global_plan_lookahead_dist"], 1.10 if curve else 1.60)
            self.assertEqual(local["max_vel_theta"], 0.30 if curve else 0.60)
            self.assertEqual(local["weight_kinematics_turning_radius"], 200 if curve else 40)
            self.assertEqual(local["max_vel_x_backwards" if reverse else "max_vel_x"], abs(leg.speed))
            self.assertEqual(
                p.global_planner.update_configuration.call_args.args[0],
                {
                    "orientation_mode": 2 if leg.key in ("park", "exit") else 4 if reverse else 1,
                    "cost_factor": 0.01 if leg.axis_limit else 3.0,
                },
            )
        p.close()
        p.grid_planner.update_configuration.assert_called_with(
            {"orientation_mode": 1, "cost_factor": 3.0}
        )
        p.global_planner.update_configuration.assert_called_with(
            {"orientation_mode": 1, "cost_factor": 3.0}
        )
        saved = p.local.update_configuration.call_args.args[0]
        for k, v in saved.items():
            self.assertEqual(v, params("teb")[k])

    def test_localization_and_live_costmaps(self):
        amcl, layers, mb = params("amcl"), params("costmap"), params("move_base")
        self.assertEqual(
            [amcl["initial_pose_" + key] for key in ("x", "y", "a")],
            [course.START.x, course.START.y, course.START.yaw],
        )
        self.assertEqual(amcl["base_frame_id"], layers["robot_base_frame"])
        self.assertEqual(amcl["global_frame_id"], mb["global_costmap"]["global_frame"])
        self.assertEqual(amcl["odom_frame_id"], mb["local_costmap"]["global_frame"])
        self.assertFalse(mb["GlobalPlanner"]["allow_unknown"])
        self.assertFalse(mb["clearing_rotation_allowed"])
        self.assertFalse(mb["recovery_behavior_enabled"])
        self.assertTrue(mb["local_costmap"]["always_send_full_costmap"])
        self.assertLess(1 / mb["local_costmap"]["publish_frequency"], 0.75)
        self.assertEqual(layers["walls"]["map_topic"], "/map")
        laser = layers["obstacles"][layers["obstacles"]["observation_sources"]]
        self.assertEqual(laser["topic"], "/scan")
        self.assertTrue(laser["marking"] and laser["clearing"])
        self.assertTrue(0 < laser["expected_update_rate"] <= 0.75)

    def test_teb_can_accept_every_leg(self):
        teb = params("teb")
        self.assertEqual(TEB, "/move_base/TebLocalPlannerROS")
        self.assertEqual(
            params("move_base")["base_local_planner"],
            "teb_local_planner/TebLocalPlannerROS",
        )
        self.assertFalse(teb["cmd_angle_instead_rotvel"])
        self.assertEqual(teb["odom_topic"], "/odometry/filtered")
        self.assertEqual(teb["min_turning_radius"], course.MIN_TURNING_RADIUS)
        footprint = params("costmap")["footprint"]
        self.assertEqual(teb["footprint_model"]["vertices"], footprint)
        for index, size in enumerate((course.LENGTH, course.WIDTH)):
            axis = [point[index] for point in footprint]
            self.assertAlmostEqual(max(axis) - min(axis), size)
        for bay in "AB":
            for leg in course.course(bay):
                profile = move_base.profile(leg)
                self.assertTrue(profile.keys() <= teb.keys())
                for name in ("max_vel_x", "max_vel_x_backwards"):
                    self.assertLess(teb["penalty_epsilon"], profile[name])
                    self.assertLessEqual(profile[name], teb["max_vel_trans"])
                self.assertLessEqual(profile["xy_goal_tolerance"], leg.tolerance)
                self.assertLessEqual(profile["yaw_goal_tolerance"], leg.heading)
                if leg.key == "park":
                    approach = next(p for p in course.course(bay) if p.key == "align")
                    depth = leg.target.distance(approach.target)
                    self.assertGreater(
                        teb["costmap_obstacles_behind_robot_dist"], depth
                    )
                    self.assertGreater(teb["max_global_plan_lookahead_dist"], depth)
