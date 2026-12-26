import math
from unittest import TestCase

from telemetry.anchor import Anchor, compose, inverse, wrap
from telemetry.trial import tracking, projected_uncertainty

GOOD = [.002,0.,0.,.002,0.,.005]
# Captured failure while wheel odometry was still fresh.
POOR = [.024954,.004881,0.,.001931,0.,.026161]


class MapAnchor(TestCase):
    def test_narrow_leg_bridge_grows_and_expires(self):
        fix = [.00005, 0., 0., .00005, 0., .0001]
        v = [[.002, 0., 0., .0024, 0., .00001]]
        first = projected_uncertainty(fix, v, .1, .008)
        second = projected_uncertainty(fix, v, .2, .016)
        self.assertGreater(first[0], fix[0])
        self.assertGreater(second[3], first[3])
        self.assertIsNone(projected_uncertainty(fix, v, .6, .02))
        self.assertIsNone(projected_uncertainty(fix, [None], .1, .01))

    def test_pose_chain_and_wrapped_angles(self):
        for p in [(1.,2.,3.14), (-1.,4.,-3.14), (1.,0.,0.)]:
            for val in compose(p,inverse(p)):
                self.assertAlmostEqual(val,0.)
        self.assertAlmostEqual(wrap(2*math.pi+.03),.03)

    def test_rejected_measurement_does_not_move_map_or_erase_ekf_motion(self):
        a = Anchor()
        self.assertTrue(a.correct(3.,(-1.,5.,0.),(0.,0.,0.),GOOD))
        old = a.transform
        delta = (.07278,.01078,.05864)
        self.assertFalse(a.correct(3.2,(-1.085,5.296,.0789),delta,POOR))
        self.assertFalse(a.correct(3.3,(1.,5.,0.),delta,GOOD))
        self.assertEqual(a.transform, old)
        self.assertEqual(a.accepted,3.)
        self.assertAlmostEqual(compose(a.transform,delta)[0],-.92722)
        self.assertTrue(a.correct(3.4,(-.90,5.01,.06),delta,GOOD))
        self.assertLess(compose(a.transform,delta)[0],-.90)
        self.assertFalse(a.correct(3.35,(-.90,5.,.059),delta,GOOD))

    def test_seed_and_aged_corrections(self):
        a = Anchor()
        a.correct(1.,(1.,1.,0.),(0.,0.,0.),GOOD)
        a.reset(2.)
        self.assertFalse(a.correct(1.9,(1.,1.,0.),(0.,0.,0.),GOOD))
        self.assertFalse(a.correct(2.1,(2.,2.,0.),(0.,0.,0.),POOR))
        self.assertEqual(a.accepted,0)
        self.assertTrue(a.correct(2.2,(2.,2.,0.),(0.,0.,0.),GOOD))
        self.assertEqual(a.transform,(2.,2.,0.))

    def test_scan_checked_ekf_continues_even_if_amcl_rejects_updates(self):
        f=dict(method="TF",odom_age=.08,front_clear=True,front_obstacle=False,
               map_verified=True,anchor_stamp=10.,
               uncorrected_distance=.073,uncorrected_turn=.0586,correction_age=1.4,
               localization_issue="AMCL 位置或航向不确定度过高",amcl_issue="AMCL 位置或航向不确定度过高")
        for change in [dict(correction_age=99),dict(uncorrected_turn=1.),dict(uncorrected_distance=3.)]:
            moving = dict(f, **change)
            tracking(moving)
            self.assertEqual(moving["tracking"], "ekf")
            self.assertFalse(moving["localization_issue"])
            self.assertNotIn("trial_hold", moving)
        for change in [dict(anchor_stamp=0), dict(map_verified=False), dict(front_clear=False)]:
            stale=dict(f,**change)
            tracking(stale)
            self.assertEqual(stale["tracking"],"hold")
            self.assertTrue(stale["trial_hold"])
        for change in [dict(odom_age=1),dict(localization_issue="融合中断"),dict(method="AMCL"),
                       dict(front_clear=False,front_obstacle=True),dict(scan_issue="数据过期")]:
            stale=dict(f,**change)
            tracking(stale)
            self.assertTrue(stale["localization_issue"])
            self.assertNotIn("trial_hold",stale)
        tracking(f)
        self.assertFalse(f["localization_issue"])
        self.assertEqual(f["tracking"],"ekf")
        self.assertNotIn("trial_hold",f)
