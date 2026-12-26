"""Small reproducible optical-frame motion tests. No D435 or ROS required."""

import json
import math
import unittest
from unittest.mock import patch

from perception.odometry import estimate_motion

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = np = None


@unittest.skipIf(cv2 is None, "requires the offline OpenCV + NumPy environment")
class RGBDMotion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rng = np.random.default_rng(17)
        texture = rng.integers(0, 256, (240, 320, 3), dtype=np.uint8)
        cls.a = cv2.GaussianBlur(texture, (5, 5), 1)
        cls.depth = np.full((240, 320), 1.5, dtype=np.float32)
        cls.K = np.array([[300, 0, 160], [0, 300, 120], [0, 0, 1]], float)
        # Plane at 1.5 m, 300 px focal length, camera translates right 2 cm.
        cls.b = cv2.warpAffine(cls.a, np.float32([[1, 0, -4], [0, 1, 0]]), (320, 240))

    def estimate(self, **changes):
        args = dict(previous_bgr=self.a, previous_depth_m=self.depth,
                    current_bgr=self.b, K=self.K, dt=0.1)
        result = estimate_motion(**{**args, **changes})
        json.dumps(result, allow_nan=False)
        if not result["valid"]:
            self.assertIsNone(result["translation_m"])
            self.assertIsNone(result["rotation_vector_rad"])
        return result

    def test_camera_translation_has_inverse_pnp_sign(self):
        result = self.estimate()
        self.assertTrue(result["valid"], result)
        self.assertGreater(result["inliers"], 100)
        np.testing.assert_allclose(result["translation_m"], [0.02, 0, 0], atol=0.002)
        self.assertLess(result["reprojection_rmse_px"], 0.2)
        # A 3 cm forward step makes the plane appear larger.
        m = cv2.getRotationMatrix2D((160, 120), 0, 1.5 / 1.47)
        frame = cv2.warpAffine(self.a, m, (320, 240))
        result = self.estimate(current_bgr=frame)
        self.assertTrue(result["valid"], result)
        np.testing.assert_allclose(result["translation_m"], [0, 0, 0.03], atol=0.002)

    def test_rotation_in_camera_coordinates(self):
        m = cv2.getRotationMatrix2D((160, 120), 2, 1)
        frame = cv2.warpAffine(self.a, m, (320, 240))
        result = self.estimate(current_bgr=frame)
        self.assertTrue(result["valid"], result)
        np.testing.assert_allclose(
            result["rotation_vector_rad"], [0, 0, math.radians(2)], atol=0.002
        )

    def test_time_depth_and_displacement_rejection(self):
        for bad in (math.nan, -0.1, 0.0, 0.26):
            self.assertEqual(self.estimate(dt=bad)["reason"], "invalid_time")
        self.assertEqual(self.estimate(dt=0.01)["reason"], "implausible_motion")
        self.assertEqual(self.estimate(K=np.eye(4))["reason"], "invalid_intrinsics")
        mm = (self.depth * 1000).astype(np.uint16)
        self.assertEqual(self.estimate(previous_depth_m=mm)["reason"], "invalid_depth")
        holes = np.full_like(self.depth, np.nan)
        self.assertEqual(self.estimate(previous_depth_m=holes)["reason"], "few_depth_points")
        self.assertEqual(self.estimate(previous_bgr=self.a * 0)["reason"], "few_features")

    def test_inlier_ratio_and_post_fit_reprojection_gate(self):
        # Force a plausible fit with too few supporting correspondences,
        # then a poorly refined pose after a successful real RANSAC fit.
        z = np.zeros((3, 1))
        with patch.object(cv2, "solvePnPRansac", return_value=(True, z, z, np.arange(24))):
            self.assertEqual(self.estimate()["reason"], "few_inliers")
        with patch.object(cv2, "solvePnPRefineLM", return_value=(z, z)):
            self.assertEqual(self.estimate()["reason"], "high_reprojection_error")
