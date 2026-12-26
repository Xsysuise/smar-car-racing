"""No sockets or devices. Exercise asynchronous timing and autonomy-only health checks."""

import json
import math
import time
from types import SimpleNamespace as Obj
from unittest import TestCase

from fusion.live import Stream, decode
from telemetry.view import Reader, manual_ready


def encoder(t, ds=.01):
    return dict(kind="encoder", t=t, ds=ds, dt=.1, valid=True)


def gyro(t):
    return dict(kind="imu", t=t, w=.001)


def scan(partial=False, sparse=False):
    return Obj(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.tau/359,
               range_min=.05, range_max=10, scan_time=.1, time_increment=0 if partial else .1/359,
               ranges=[0 if sparse and i % 4 == 0 else 2 for i in range(360)])


class Live(TestCase):
    def pair(self, t, ds=.01):
        s = self.stream
        s.enqueue(gyro(t+.002), t+.004)
        s.enqueue(encoder(t, ds), t+.005)
        return s.drain(t+.02)

    def setUp(self):
        self.stream = Stream()

    def test_start_and_loss_do_not_pass_predictions(self):
        s = self.stream
        s.enqueue(gyro(1), 1.001)
        self.assertEqual(s.drain(1.04), [])
        self.assertFalse(s.accept_output(1.02, 1.04))
        self.assertEqual([r["kind"] for r in self.pair(1.5)], ["wheel", "imu"])
        self.assertTrue(s.accept_output(1.51, 1.54))
        self.assertFalse(s.accept_output(1.51, 1.55))
        self.assertTrue(s.status(1.54)["ready"])
        s.enqueue(gyro(1.7), 1.71)
        s.drain(1.76)
        self.assertFalse(s.accept_output(1.75, 1.76))
        self.assertFalse(s.status(1.76)["continuity"])
        self.assertFalse(s.status(1.76)["ready"])
        self.pair(2)
        self.pair(2.1)
        self.assertTrue(s.accept_output(2.11, 2.14))
        self.assertTrue(s.status(2.14)["ready"])
        self.assertFalse(s.status(2.14)["continuity"])

    def test_static_bias_and_reverse(self):
        s = self.stream
        for i in range(18):
            pair = self.pair(1 + i / 10, 0)
        self.assertEqual(pair[-1]["w"], 0)
        self.assertTrue(s.status(2.75)["stationary"])
        self.assertAlmostEqual(self.pair(2.8, -.01)[0]["v"], -.1)
        self.assertFalse(s.status(2.85)["stationary"])

    def test_invalid_pair_and_duplicate_never_count_as_zero(self):
        for bad in (encoder(1.1, math.nan), encoder(1.1, .2), encoder(1), gyro(2), None):
            self.stream = Stream()
            self.pair(1)
            self.stream.enqueue(bad, 1.11)
            self.stream.drain(1.13)
            self.assertFalse(self.stream.continuity)
            self.assertFalse(self.stream.accept_output(1.12, 1.13))

    def test_rf2o_delayed_and_missing_angles(self):
        s = self.stream
        def laser(t):
            return dict(kind="laser", t=t, pose=[.1*t, 0, 0])
        for i in range(5):
            t = 1+i/10
            self.pair(t)
            s.observe(t, scan(partial=i == 4, sparse=i == 1))
        self.assertIsNone(s.rf2o(laser(1.2), 1.42))
        obs = s.rf2o(laser(1.3), 1.43)
        self.assertAlmostEqual(obs["v"], .1)
        self.assertGreater(obs["variance_scale"], 1)
        self.assertIsNone(s.rf2o(laser(1.4), 1.45))
        self.assertTrue(s.status(1.45)["scan_issue"])
        self.assertIsNone(s.rf2o(laser(1.3), 1.46))
        self.assertTrue(s.continuity)
        self.assertAlmostEqual(s.primary.now, 1.402)

    def test_frame_transform_and_unavailable_gyro(self):
        msg = Obj(header=Obj(stamp=Obj(to_sec=lambda: 1.), frame_id="IMU_link"),
                  angular_velocity=Obj(z=.1), angular_velocity_covariance=[0],
                  orientation_covariance=[0],
                  orientation=Obj(x=0, y=math.sin(.15), z=0, w=math.cos(.15)))
        value = decode("imu", msg)
        self.assertAlmostEqual(value["pitch"], -.3)
        self.assertAlmostEqual(value["w"], .1)
        msg.angular_velocity_covariance[0] = -1
        self.assertIsNone(decode("imu", msg))
        msg.header.frame_id = "base_link"
        self.assertIsNone(decode("encoder", msg))

    def test_scan_or_continuity_loss_blocks_auto_but_preserves_manual(self):
        r = Reader(None, None)
        frame = dict(scan_issue="", odom=[0.,0.,0.], v=0., w=0., conflict=False,
                     odom_age=.05, bridge=True, localization_issue="")
        state = dict(stamp=2., ready=True, continuity=False, scan_issue="缺角")
        msg = Obj(_connection_header=dict(callerid="/race_fusion"), data=json.dumps(state))
        r.fusion_status(msg)
        r.check_fusion(frame, time.monotonic(), 2.1)
        self.assertIn("中断", frame["localization_issue"])
        self.assertEqual(frame["scan_issue"], "缺角")
        self.assertTrue(manual_ready(frame))
        msg.data = json.dumps(dict(state, ready=False, continuity=True, coverage=0.3667))
        r.fusion_status(msg)
        r.check_fusion(frame, time.monotonic(), 2.1)
        self.assertEqual(frame["fusion"]["coverage"], 0.3667)
        self.assertIn("不可用", frame["localization_issue"])
        msg._connection_header["callerid"] = "/other"
        r.fusion_status(msg)
        r.check_fusion(frame, time.monotonic(), 2.1)
        self.assertNotIn("fusion", frame)
        self.assertIn("不可用", frame["localization_issue"])
