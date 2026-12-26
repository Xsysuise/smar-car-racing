"""Direction changes and rear visibility on the closed-course rehearsal."""

from dataclasses import replace
from math import ceil
from unittest import TestCase

from competition.course import course
from competition.mission import TERMINAL
from competition.rehearsal import Rehearsal

REVERSE = ["inner", "gate", "turn", "align", "park"]


class ReverseTests(TestCase):
    def reach(self, key, state="NAVIGATING"):
        run = Rehearsal("B")
        m = run.mission
        while m.state not in TERMINAL and (m.leg.key, m.state) != (key, state):
            run.step()
        self.assertEqual((m.leg.key, m.state), (key, state), m.reason)
        return run

    def test_turnaround_requires_stop_and_clear_rear(self):
        for bay in "AB":
            self.assertEqual([leg.key for leg in course(bay) if leg.speed < 0], REVERSE)
        run = self.reach("island", "VERIFY")
        m, car = run.mission, run.car
        for _ in range(5):
            m.tick(m.last + 0.1, replace(car.observe(), velocity=0.03))
        self.assertEqual(m.state, "VERIFY")
        for _ in range(ceil(m.leg.dwell * 10) + 1):
            m.tick(m.last + 0.1, replace(car.observe(), rear_clear=False))
        self.assertEqual(m.state, "STOPPING")
        self.assertNotIn("inner", car.calls)

    def test_reverse_faults_cancel_without_resuming(self):
        for key in REVERSE:
            for fault in ({"rear_clear": False}, {"velocity": 0.03}, {"scan_age": 0.8}):
                with self.subTest(key=key, fault=fault):
                    run = self.reach(key)
                    m, car = run.mission, run.car
                    m.tick(m.last + 0.1, replace(car.observe(), **fault))
                    self.assertEqual(m.state, "STOPPING")
                    self.assertEqual(car.cancel_count, 1)
                    for _ in range(12):
                        m.tick(m.last + 0.1, car.observe())
                    self.assertEqual(m.state, "FAILED")
                    self.assertEqual(car.calls.count(key), 1)

    def test_reverse_distance_starts_over_at_parking_approach(self):
        run = self.reach("park")
        self.assertEqual(run.mission.reverse, 0.0)
        self.assertEqual(run.mission.origin, run.car.travel)
        run.step()
        self.assertAlmostEqual(run.mission.reverse, run.mission.origin - run.car.travel)
        self.assertGreater(run.mission.reverse, 0.0)
        self.assertLess(run.mission.reverse, 0.02)
