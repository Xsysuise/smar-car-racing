import unittest

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None


@unittest.skipUnless(cv2, "需要 OpenCV 与 NumPy")
class FrontChecks(unittest.TestCase):
    def setUp(self):
        from perception.replay import synthetic, process
        self.process = process
        self.frames = list(synthetic())

    def test_incline_and_near_box(self):
        rows = list(self.process(self.frames))
        obs = rows[0]["front"]
        self.assertAlmostEqual(obs["nearest_raised_x_m"], 0.61, places=2)
        self.assertAlmostEqual(obs["ramp"]["entry_x_m"], 0.80, places=2)
        self.assertAlmostEqual(obs["ramp"]["visible_center_y_m"], 0.03, places=2)
        self.assertEqual(list(dict.fromkeys(r["phase"] for r in rows)),
                         ["search", "approach", "ascending", "descending", "passed"])

    def test_no_forward_evidence_never_passes(self):
        for f in self.frames:
            f["metres"] = 0
        self.assertNotEqual(list(self.process(self.frames))[-1]["phase"], "passed")
        self.frames[4]["depth_m"].fill(np.nan)
        rows = list(self.process(self.frames))
        self.assertFalse(rows[4]["front"]["valid"])
        self.assertEqual(rows[-1]["phase"], "unknown")

    def test_plane_color_and_timing_guards(self):
        self.frames[0]["bgr"].fill(180)
        self.frames[1]["depth_stamp"] = 0
        rows = list(self.process(self.frames))
        self.assertIsNone(rows[0]["front"]["ramp"])
        self.assertFalse(rows[1]["front"]["valid"])
        self.frames[0]["base_from_optical"] = np.eye(4)
        with self.assertRaises(ValueError):
            list(self.process(self.frames))

    def test_amber_floor_is_not_a_ramp(self):
        f = self.frames[0]
        v = np.arange(240).reshape(-1, 1)
        f["depth_m"][:] = 0.25 / np.maximum((v - 120) / 205, 0.01)
        f["bgr"][:] = [97, 163, 210]
        row = next(self.process([f]))["front"]
        self.assertIsNone(row["ramp"])
        self.assertIsNone(row["nearest_raised_x_m"])

    def test_lateral_observations_never_repair_stale_scans(self):
        self.frames[1]["scan_stamp"] = 0
        rows = list(self.process(self.frames[:2]))
        self.assertAlmostEqual(rows[0]["corridor"]["lateral_m"], -0.21)
        self.assertFalse(rows[1]["corridor"]["valid"])
        self.assertTrue(rows[1]["front"]["valid"])

    def test_optical_motion_to_base_replay(self):
        from unittest.mock import patch
        response = dict(valid=True, translation_m=[0., 0., .025],
                        rotation_vector_rad=[0., 0., 0.])
        with patch("perception.odometry.estimate_motion", return_value=response):
            rows = list(self.process(self.frames[:2], True))
        move = rows[1]["motion"]
        self.assertAlmostEqual(move["encoder_delta_m"], .024)
        self.assertAlmostEqual(move["base_translation_m"][0], .025)
        self.assertAlmostEqual(move["base_yaw_rad"], 0.)
