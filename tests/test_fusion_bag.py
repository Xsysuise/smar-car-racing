"""Scorpio event conversion tests using ROS-shaped values, without a master."""

import json
import math
from types import SimpleNamespace as Obj
from unittest import TestCase

from fusion.bag import ENCODER_TOPIC, _events


def header(stamp, frame):
    return Obj(frame_id=frame, stamp=Obj(to_nsec=lambda: stamp), seq=5)


def wheel(stamp, v=-0.22):
    return (
        "/odom",
        Obj(
            header=header(stamp, "/odom"),
            child_frame_id="/base_footprint",
            pose=Obj(
                pose=Obj(
                    position=Obj(x=4.0, y=-3.0),
                    orientation=Obj(x=0, y=0, z=1, w=0),
                )
            ),
            twist=Obj(twist=Obj(linear=Obj(x=v))),
        ),
        None,
    )


def imu(stamp):
    return (
        "/imu_data",
        Obj(
            header=header(stamp, "IMU_link"),
            angular_velocity=Obj(z=-0.15),
            angular_velocity_covariance=[0.01] * 9,
            orientation=Obj(x=0, y=0, z=-1, w=0),
            orientation_covariance=[0.01] * 9,
        ),
        None,
    )


class CourseBag(TestCase):
    def test_header_order_signed_velocity_and_wrapped_heading_comparison(self):
        start = 1771037418385848885
        events, meta = _events([wheel(start + 33491), imu(start)])
        self.assertEqual(events[0]["kind"], "imu")
        self.assertEqual(events[0]["t"], 0.0)
        self.assertEqual(events[0]["w"], -0.15)
        self.assertAlmostEqual(events[1]["t"], 0.000033491, places=12)
        self.assertEqual(events[1]["v"], -0.22)
        self.assertEqual(events[1]["pose"], [4.0, -3.0, math.pi])
        self.assertFalse(meta["pose_is_ground_truth"])
        self.assertEqual(meta["yaw_pairs"], 1)
        self.assertAlmostEqual(meta["max_yaw_difference_rad"], 0)

    def test_invalid_data_does_not_replace_valid_samples_or_fake_a_stop(self):
        no_gyro, no_pose, no_pitch = imu(1), wheel(7), imu(8)
        no_gyro[1].angular_velocity_covariance[0] = -1
        no_pose[1].pose.pose.orientation.z = 0
        no_pitch[1].orientation_covariance[0] = -1
        events, meta = _events(
            [imu(0), no_gyro, wheel(5, math.nan), no_pose, no_pitch, imu(8)]
        )
        self.assertEqual(
            meta["dropped"], {"imu_rate": 1, "wheel_speed": 1, "imu_stamp": 2}
        )
        self.assertEqual(meta["missing"], {"pitch": 1, "pose": 1})
        self.assertEqual(len(events), 2)
        self.assertNotIn("pitch", events[1])
        self.assertNotIn("pose", events[0])
        self.assertEqual(events[0]["v"], -0.22)
        json.dumps((events, meta), allow_nan=False)

    def test_encoder_interval_frame_and_status_are_preserved(self):
        msg = Obj(header=header(1, "/rear_axle"), vector=Obj(x=-0.01, y=0.1, z=1.0))
        events, _ = _events([(ENCODER_TOPIC, msg, None), imu(2)])
        self.assertEqual(
            events[0], dict(t=0.0, kind="encoder", ds=-0.01, dt=0.1, valid=True)
        )
        msg.header.frame_id = "base_footprint"
        with self.assertRaisesRegex(ValueError, "encoder_frame"):
            _events([(ENCODER_TOPIC, msg, None), imu(2)])

    def test_pitch_mount_and_wrong_frame(self):
        tilt = imu(2)
        tilt[1].orientation = Obj(x=0, y=math.sin(0.08), z=0, w=math.cos(0.08))
        events, _ = _events([tilt, wheel(3)])
        self.assertAlmostEqual(events[0]["pitch"], -0.16)
        tilt[1].header.frame_id = "camera_imu"
        with self.assertRaisesRegex(ValueError, "imu_frame"):
            _events([tilt, wheel(3)])
