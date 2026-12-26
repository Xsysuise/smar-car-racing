"""Geometry, covariance, and raw JZD event checks independent of ROS."""

import math
from types import SimpleNamespace as Obj
from unittest import TestCase

from fusion.kinematics import (
    REAR_OFFSET,
    center_odometry,
    center_to_rear,
    centered_track_pose,
    rear_to_center,
)
from fusion.scenarios import scenarios
from fusion.score import reference
from fusion.sensors import Inputs, prepare


def odometry(yaw):
    pose = Obj(
        position=Obj(x=0.0, y=0.0),
        orientation=Obj(x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
    )
    twist = Obj(linear=Obj(x=-0.1, y=0.0), angular=Obj(z=-0.3))
    # Correlated lateral and yaw errors in a row-major 6x6 ROS matrix.
    p = [0.0] * 36
    p[0], p[7], p[35] = 0.06, 0.04, 0.09
    p[11] = p[31] = 0.01
    return Obj(
        header=Obj(frame_id="odom"),
        child_frame_id="rear_axle",
        pose=Obj(pose=pose, covariance=tuple(p)),
        twist=Obj(twist=twist, covariance=tuple(p)),
    )


def encoder(t, ds=-0.01, dt=0.1, valid=True):
    return dict(kind="encoder", t=t, ds=ds, dt=dt, valid=valid)


class Geometry(TestCase):
    def test_turn_and_fixed_parent_frame(self):
        p = (2, -1, math.pi / 2)
        for actual, expected in zip(center_to_rear(rear_to_center(p)), p):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(rear_to_center(p)[1], -1 + 0.1575)
        self.assertAlmostEqual(centered_track_pose(p)[0], 2 - 0.1575)
        self.assertEqual(centered_track_pose((0, 0, 0)), (0, 0, 0))
        msg = odometry(math.pi / 2)
        out = center_odometry(msg, zero_initial_center=True)
        self.assertEqual(out.child_frame_id, "base_footprint")
        self.assertAlmostEqual(out.pose.pose.position.x, -0.1575)
        self.assertAlmostEqual(out.pose.pose.position.y, 0.1575)
        self.assertAlmostEqual(out.twist.twist.linear.y, -0.3 * 0.1575)
        self.assertEqual(msg.twist.twist.linear.y, 0)
        self.assertEqual(msg.child_frame_id, "rear_axle")
        with self.assertRaises(ValueError):
            center_odometry(out)

    def test_covariance_propagates_yaw_and_cross_terms(self):
        out = center_odometry(odometry(math.pi / 2))
        d = REAR_OFFSET
        p, v = out.pose.covariance, out.twist.covariance
        self.assertAlmostEqual(p[0], 0.06 + d * d * 0.09)
        self.assertAlmostEqual(p[1], -d * 0.01)
        self.assertAlmostEqual(p[1], p[6])
        self.assertAlmostEqual(p[5], -d * 0.09)
        self.assertAlmostEqual(v[7], 0.04 + 2 * d * 0.01 + d * d * 0.09)
        self.assertAlmostEqual(v[11], 0.01 + d * 0.09)
        self.assertAlmostEqual(v[11], v[31])
        msg = odometry(0)
        msg.pose.covariance = (math.nan,) * 36
        with self.assertRaises(ValueError):
            center_odometry(msg)

    def test_laser_differences_compensate_lever_arm(self):
        f = Inputs()
        # With a 1.2 rad/s yaw rate, centre vy would exceed the 0.18 m/s
        # jump gate. This is valid motion of a non-slipping rear axle.
        for t in (0, 0.1):
            f.push({"kind": "wheel", "t": t, "v": -0.48})
            f.push({"kind": "imu", "t": t, "w": 1.2})
            a = t * 1.2
            rear = -0.4 * math.sin(a), -0.4 * (1 - math.cos(a)), a
            obs = f.push({"kind": "laser", "t": t, "pose": rear_to_center(rear)})
        self.assertAlmostEqual(obs["v"], -0.48)
        self.assertAlmostEqual(obs["w"], 1.2)


class Encoder(TestCase):
    def test_raw_asynchronous_trial_and_absent_reference(self):
        rows = scenarios()["encoder_turn"]
        clean, stats = prepare(rows)
        self.assertFalse(stats["lost_encoder_interval"])
        self.assertEqual(stats["encoder"], 180)
        self.assertEqual(stats["imu"], 379)
        self.assertTrue(any(e.get("v", 0) < 0 for e in clean))
        self.assertEqual(reference(rows, "bag"), [])
        before, after = [e["pose"] for e in rows if e["kind"] == "truth" and e["t"] in (13, 17)]
        self.assertAlmostEqual(after[2] - before[2], -0.35 / 0.45)

    def test_reject_bad_intervals_without_synthesizing_stops(self):
        rows = [
            encoder(0, 0, 0, False),
            {"t": 0.01, "kind": "imu", "w": 0.0},
            encoder(0.1),
            encoder(0.2, 0, 0, False),
            encoder(0.3, math.nan),
            encoder(0.4, 0.2),
            encoder(0.5, dt=0.2),
            encoder(0.7, 0.005),
        ]
        clean, stats = prepare(rows)
        self.assertEqual(stats["encoder_baseline"], 1)
        self.assertEqual(stats["encoder_invalid"], 3)
        self.assertEqual(stats["encoder_overlap"], 1)
        self.assertEqual(stats["encoder_missing"], 1)
        self.assertTrue(stats["lost_encoder_interval"])
        speeds = [e["v"] for e in clean if e["kind"] == "wheel"]
        self.assertAlmostEqual(speeds[0], -0.1)
        self.assertAlmostEqual(speeds[1], 0.05)
        self.assertEqual(len(speeds), 2)
        with self.assertRaises(ValueError):
            prepare(rows + [{"kind": "wheel", "t": 0.8, "v": 0}])
