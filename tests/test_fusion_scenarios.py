"""Independent scoring checks for synthetic wheel and IMU trials."""

import math
from unittest import TestCase

from fusion.kinematics import center_to_rear
from fusion.scenarios import scenarios


class ScenarioTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.trials = scenarios()

    def test_order_repeatability_and_initial_rest(self):
        self.assertEqual(self.trials, scenarios())
        for events in self.trials.values():
            self.assertEqual(events, sorted(events, key=lambda e: e["t"]))
            for e in events:
                if e["kind"] == "truth" and e["t"] <= 2:
                    self.assertEqual(e["pose"], [0, 0, 0])

    def test_faults_keep_reference_and_other_sensor_data_identical(self):
        reference = self.trials["turn_reverse"]
        for name, source in (("laser_fault", "laser"), ("wheel_dropout", "wheel")):
            expected = [
                e for e in reference if e["kind"] != source or not 6 <= e["t"] < 8
            ]
            trial = self.trials[name]
            self.assertEqual(len(expected), len(trial))
            differences = [a for a, b in zip(trial, expected) if a != b]
            if source == "laser":
                self.assertEqual(
                    [(e["kind"], e["t"]) for e in differences], [("laser", 10)]
                )
            else:
                self.assertEqual(differences, [])

    def test_signed_distance_and_horizontal_projection(self):
        truth = {
            e["t"]: e["pose"]
            for e in self.trials["turn_reverse"]
            if e["kind"] == "truth"
        }
        # The missing 6 cm is measured at the driven rear axle. The centre
        # traces a longer arc and has a nonzero lateral velocity in a turn.
        path = [center_to_rear(p) for t, p in truth.items() if 6 <= t <= 8]
        distance = sum(math.dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))
        self.assertAlmostEqual(0.14 * 2 - distance, 0.06, places=4)
        self.assertAlmostEqual(truth[18][2], math.pi / 2)
        self.assertAlmostEqual(truth[18][1] - truth[13][1], -0.35)
        self.assertAlmostEqual(truth[18][0], truth[13][0])
        ramp = self.trials["ramp"]
        self.assertLess(ramp[-1]["pose"][0], 0.14 * 16.5)
        pitch = [e["pitch"] for e in ramp if e["kind"] == "imu"]
        self.assertGreater(max(pitch), 0.18)
        self.assertLess(min(pitch), -0.18)
