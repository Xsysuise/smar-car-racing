"""Test directional range evidence and run-bound clock/ownership checks offline."""
import math
import time
from types import SimpleNamespace as Obj
from unittest import TestCase

from telemetry.trial import corridors, TrialScans, PARTIAL_REASON, SCAN_WAIT, epoch, trial_graph, PLANNER_INPUT
from telemetry.onboard import operation, IDLE
from telemetry.runtime import VehicleLoop
from telemetry.gate import VelocityGate
from telemetry.lidar import g6_issue


class TrialChecks(TestCase):
    def test_output_handshake_never_writes_or_relies_on_self_subscription(self):
        from unittest.mock import Mock
        factory = Mock()
        factory.return_value.get_num_connections.side_effect = [0, 1, 2]
        gate = VelocityGate(factory, Mock(), Mock(), Mock())
        self.assertFalse(gate.prepare_trial())
        self.assertFalse(gate.prepare_trial())
        self.assertTrue(gate.prepare_trial())
        factory.assert_called_once()
        factory.return_value.publish.assert_not_called()

    def test_observed_free_space_obstacles_and_blind_sectors(self):
        base = [0, 0, 0]
        rays = [(1.2, .08*i+.04) for i in range(-4,4)]
        turns = [(0,1,base,rays[::2]),(.1,2,base,rays[1::2])]
        self.assertEqual(corridors(turns, base, base), (True,False))
        self.assertTrue(corridors(turns[:1], base, base)[0])
        # Observed +10 to +16 degree gap. The outer left bin never fills.
        sectors = []
        self.assertTrue(corridors([(0,1,base,rays[:-1])], base, base, sectors=sectors)[0])
        self.assertEqual(sectors, [0x7f, 0])
        for group, mask in ((rays[:4], 0x0f), (rays[4:], 0xf0)):
            self.assertTrue(corridors([(0,1,base,group)], base, base, sectors=sectors)[0])
            self.assertEqual(sectors, [mask, 0])
            self.assertFalse(corridors([(0,1,base,group+[(.4,-.12)])], base, base)[0])
        self.assertTrue(corridors([(0,1,base,[(.53,.02),(.53,.05)])], base, base)[0])
        self.assertFalse(corridors([(0,1,base,[(.5,.40),(.7,.58)])], base, base)[0])
        self.assertFalse(corridors([(0,1,base,rays[:1])], base, base)[0])
        self.assertFalse(corridors([(0,1,base,[])], base, base)[0])
        self.assertFalse(corridors(turns+[(.2,3,base,[(.38,.16)])], base, base)[0])
        self.assertTrue(corridors([(0,1,base,[(-x,y) for x,y in rays])],base,base)[1])

    def test_history_cannot_replace_live_scans_or_bridge_an_ekf_gap(self):
        t = TrialScans()
        scan = dict(mm=[1800,0]*909, angle=-math.pi, step=math.tau/1817,
                    issue=g6_issue(.1,0,1818),mount=[-.042,0,0])
        fusion = dict(counts=dict(imu=2,encoder=2,wheel=2), continuity=False,
                      scan_issue=PARTIAL_REASON, ready=True)
        f = dict(scan=scan, scan_issue=scan["issue"], odom=[0,0,0], fusion=fusion,
                 odom_age=.05, scan_age=.14, amcl_issue="", localization_issue="prior gap")
        for i in (1,2,3):
            scan["seq"]=i
            t.push(i*.1,scan,(Obj(stamp=Obj(to_sec=lambda:i*.1)),0,f["odom"]))
        t.confirmed = epoch(fusion)
        t.qualify(f,.44,True)
        self.assertEqual(f["scan_issue"], "")
        self.assertTrue(f["front_clear"] and f["rear_clear"])
        self.assertEqual(f["raw_scan_issue"], scan["issue"])
        fusion["counts"]["primary_gap"]=1
        t.qualify(f,.45,True)
        self.assertIn("中断", f["localization_issue"])
        t.qualify(f,1.1,False)
        self.assertTrue(f["scan_issue"])
        self.assertFalse(f["front_clear"])

    def test_short_turn_and_delayed_fusion_scan_report_use_real_current_ranges(self):
        t = TrialScans()
        scan = dict(mm=[1800 if i % 8 == 0 else 0 for i in range(1818)],
                    angle=-math.pi, step=math.tau/1817, seq=10,
                    issue=g6_issue(.1,0,1818), mount=[-.042,0,0])
        fusion = dict(counts=dict(imu=2, encoder=2, wheel=2), continuity=True,
                      scan_issue="无新鲜扫描", ready=True)
        data = dict(scan=scan, scan_issue=scan["issue"], odom=[0,0,0], fusion=fusion,
                    odom_age=.05, scan_age=.14, amcl_issue="")
        t.confirmed = epoch(fusion)
        t.push(1., scan, (Obj(stamp=Obj(to_sec=lambda:1.)),0,data["odom"]))
        f = data.copy()
        t.qualify(f, 1.14, True)
        self.assertLess(f["ray_count"], 300)
        self.assertTrue(f["front_clear"] and f["rear_clear"])
        self.assertEqual(f["scan_issue"], "")
        f = dict(data, scan_age=.45)
        t.qualify(f, 1.45, True)
        self.assertEqual(f["trial_hold"], SCAN_WAIT)
        self.assertFalse(f["front_clear"])
        for bad in (dict(scan_age=.8), dict(odom_age=.5), dict(fusion=dict(fusion,ready=False)),
                    dict(scan=dict(scan,mm=[0]*1818)), dict(scan=dict(scan,issue="invalid"))):
            f = dict(data, **bad)
            t.qualify(f, 1.14, True)
            self.assertTrue(f["scan_issue"])
            self.assertNotIn("trial_hold", f)
            self.assertFalse(f["front_clear"])

    def test_only_trial_graph_with_one_arbiter(self):
        ros=Obj(get_name=lambda:"/team",get_param=lambda key,default:key!="/amcl/tf_broadcast")
        p={PLANNER_INPUT:["/move_base"],"/map":["/map_server"],"/amcl_pose":["/amcl"],
           "/scan":["/ydlidar_lidar_publisher"],"/odometry/filtered":["/race_fusion"],
           "/fusion/status":["/race_fusion"],"/xsysuise_racing/map_correction":["/trial_anchor"]}
        s={PLANNER_INPUT:["/team"],"/scan":["/amcl"]}
        self.assertTrue(trial_graph(ros,p,s))
        s[PLANNER_INPUT].append("/other")
        self.assertFalse(trial_graph(ros,p,s))

    def test_expired_local_supervisor_and_malformed_confirmations(self):
        from threading import Event
        loop=VehicleLoop.__new__(VehicleLoop)
        loop.epoch=4
        loop.grant=("r",4)
        loop.autonomous=True
        loop.closed=Event()
        loop.run=Obj(revoked=False)
        loop.last_poll=loop.last_watch=time.monotonic()
        self.assertTrue(loop.authorized("r"))
        loop.last_watch-=1
        self.assertFalse(loop.authorized("r"))
        self.assertEqual(operation(dict(IDLE,trial_continue=0,run_id="r")),"trial_continue")
        with self.assertRaises(ValueError):
            operation(dict(IDLE,trial_continue=False,run_id="r"))
        m=dict(id="r",launch=True,bay="A",trial=True)
        self.assertEqual(operation(dict(IDLE, mission=m)), "launch")
        with self.assertRaises(ValueError):
            operation(dict(IDLE, mission=dict(m,trial=1)))
