"""Exercise the real local mirror callbacks with no ROS graph or child processes."""

import importlib.util
import json
import math
import signal
import subprocess
import sys
import threading
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from console.rviz import amcl


class Stamp(float):
    def __sub__(self, other):
        return Stamp(float(self) - other)

    def to_sec(self):
        return float(self)

    def to_nsec(self):
        return int(self * 1e9)


def mirror():
    modules = {
        name: Mock()
        for name in (
            "geometry_msgs.msg",
            "nav_msgs.msg",
            "rospy",
            "scipy.ndimage",
            "sensor_msgs.msg",
            "std_msgs.msg",
            "survey",
            "tf.transformations",
            "tf2_ros",
        )
    }
    modules["rospy"].Duration.side_effect = float
    modules["std_msgs.msg"].String = str
    spec = importlib.util.find_spec("console.rviz.localization")
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules, amcl=amcl, numpy=math):
        spec.loader.exec_module(module)
    return module


class TrackingHandoffTests(TestCase):
    def setUp(self):
        m = self.mirror = mirror()
        m.time = Mock()
        self.advance(100)
        with patch.object(threading, "Thread"):
            n = self.node = m.Localization(Mock())
        self.child = Mock()
        self.child.poll.return_value = None
        n.matcher = amcl.Matcher(m.time.monotonic, Mock(return_value=self.child))
        n.mode, n.epoch, n.task = "race", 2, True
        n.grid = object()
        n.extent = [0, 0, 8, 8]
        n.free, n.score = Mock(return_value=True), Mock(return_value=0.9)
        n.base = Mock(return_value=(0, 0, 0))
        n.reset([1, 2, 0])
        n.seed_sent = True
        n.tick()

    def advance(self, now):
        self.mirror.time.monotonic.return_value = now
        self.mirror.rospy.Time.now.return_value = Stamp(now)

    def estimate(self, now, x=1.1):
        self.advance(now)
        msg = Mock()
        msg.header.stamp = Stamp(now)
        msg._connection_header = {"callerid": "/race_amcl_1"}
        msg.pose.pose.position = SimpleNamespace(x=x, y=2)
        msg.pose.pose.orientation = SimpleNamespace(x=0, y=0, z=0, w=1)
        msg.pose.covariance = [0] * 36
        self.node.on_scan(SimpleNamespace(header=msg.header))
        self.node.on_estimate(msg)

    def prepare(self):
        for t in (101, 101.1, 101.2):
            self.estimate(t)
        self.assertTrue(self.node.verified)
        self.assertEqual(self.node.matcher.status()["remaining"], 45)

    def action(self, action, command, **extra):
        self.node.relocate(dict(id=2, action=action, command=command, **extra))

    def status(self):
        self.node.tick()
        return json.loads(self.node.status.publish.call_args.args[0])

    def test_stop_keeps_view_and_tf_while_amcl_exits(self):
        self.prepare()
        n = self.node
        self.action("track", 1, attempt=1)
        self.assertEqual(n.matcher.purpose, "tracking")
        grid, scan, offset = n.grid, n.scan, n.offset
        released = threading.Event()
        self.child.wait.side_effect = lambda timeout: released.wait(2)
        try:
            self.action("stop", 2)
            self.child.send_signal.assert_called_once_with(signal.SIGINT)
            self.assertTrue(n.matcher.reaper.is_alive())
            self.assertIs(n.grid, grid)
            self.assertIs(n.scan, scan)
            self.assertFalse(n.task)
            self.estimate(102, x=1.4)  # Late output of the cancelled process.
            n.base.return_value = (0.3, 0, 0)
            state = self.status()
            self.assertEqual((state["id"], state["attempt"]), (2, 1))
            self.assertEqual(state["mode"], "race")
            self.assertEqual(state["extent"], n.extent)
            self.assertEqual(n.offset, offset)
            self.assertAlmostEqual(state["pose"][0], 1.4)
            self.assertTrue(state["verified"])
            self.assertFalse(state["running"])
            self.assertIsNone(state["matchAge"])
            self.assertIsNone(state["quality"])
            self.assertNotEqual(state["purpose"], "tracking")
            self.assertEqual(n.broadcaster.sendTransform.call_count, 2)
            n.display.publish.assert_not_called()
        finally:
            released.set()
        n.reset(state["pose"])
        self.assertIsNone(n.matcher.reaper)
        self.assertEqual(n.matcher.purpose, "once")
        self.assertEqual(n.matcher.status()["remaining"], 12)

    def test_blocked_launch_and_late_track_do_not_reuse_match(self):
        self.prepare()
        self.action("stop", 2, task=True)
        self.action("track", 1, attempt=1)
        self.action("track", 3, attempt=1)
        self.assertFalse(self.node.matcher.running)
        self.assertTrue(self.node.verified)
        self.assertEqual(self.node.count, 0)
        self.assertIsNone(self.status()["matchAge"])

    def test_retry_reaps_only_the_previous_process_before_launch(self):
        old = self.child
        old.wait.side_effect = [subprocess.TimeoutExpired("amcl", 0.65), 0]
        new = Mock()
        new.poll.return_value = None

        def launch(*args, **kwargs):
            old.kill.assert_called_once()
            self.assertEqual(old.wait.call_count, 2)
            return new

        self.node.matcher.launch = launch
        self.action("stop", 1)
        self.node.relocate({"id": 2, "command": 2, "pose": [1, 2, 0]})
        self.assertIs(self.node.matcher.child, new)
        new.kill.assert_not_called()
        self.assertFalse(self.node.verified)
        self.assertEqual(self.node.matcher.purpose, "once")

    def test_recent_but_lost_match_cannot_enable_tracking(self):
        self.prepare()
        self.node.score.return_value = 0.1
        self.estimate(101.3)
        self.action("track", 1, attempt=1)
        self.assertEqual(self.node.matcher.purpose, "prepare")
        self.assertEqual(self.status()["state"], "weak")

    def test_stale_or_replaced_match_cannot_enable_tracking(self):
        self.prepare()
        self.action("track", 1)
        self.action("track", 2, attempt=2)
        self.advance(102)
        self.action("track", 3, attempt=1)
        self.assertEqual(self.node.matcher.purpose, "prepare")
        self.advance(147)
        self.assertEqual(self.status()["state"], "timeout")
        self.assertFalse(self.node.matcher.running)

    def test_expired_third_estimate_cannot_move_or_verify_seed(self):
        self.estimate(101)
        self.estimate(101.1)
        self.estimate(112)
        self.action("stop", 1)
        state = self.status()
        self.assertFalse(state["verified"])
        self.assertEqual(state["pose"], [1, 2, 0])
        self.assertEqual(state["state"], "timeout")
