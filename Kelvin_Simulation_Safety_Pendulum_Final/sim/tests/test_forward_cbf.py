"""No radio: restricted forward CBF math, health and stop/release ownership."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from safety import SafetyConfig
from safety.forward import ForwardConfig,ForwardSafety,solve_forward
from test_safety import observe,frame


class ForwardTests(unittest.TestCase):
    def make(self,method='cbf',auto=False):
        return ForwardSafety(method,SafetyConfig(noise_std=.002),origin=(0,0),auto_resume=auto)

    def obs(self,v=(.1,0,0),p=(0,0,.3)):
        return observe(position=p,velocity=v)

    def test_affine_constraint_and_optimal_projection(self):
        c=ForwardConfig();rng=np.random.default_rng(1226)
        for _ in range(500):
            v=rng.uniform(0,.12);g=rng.uniform(.01,.6)
            u,h,res,reason=solve_forward(g,v,.1,c)
            if reason:continue
            self.assertGreaterEqual(u,0);self.assertLessEqual(u,.1)
            self.assertGreaterEqual(res,-1e-9)
            if u<.1-1e-8:self.assertAlmostEqual(res,0,places=9)
        u,_,_,reason=solve_forward(.5,.1,.1,c)
        self.assertEqual(u,.1);self.assertEqual(reason,'')

    def test_outside_set_and_unavoidable_one_step_error_fail_closed(self):
        c=ForwardConfig()
        self.assertEqual(solve_forward(.01,.1,.1,c)[3],'cbf_outside_set')
        self.assertEqual(solve_forward(0,-.02,.1,c)[3],'cbf_infeasible')

    def test_invalid_settings_and_intent(self):
        for kw in ({'tau':.001},{'horizon':.01},{'stop_exit':.02},{'reserve':.01}):
            with self.assertRaises(ValueError):ForwardConfig(**kw)
        self.assertTrue(solve_forward(.5,.1,float('nan'),ForwardConfig())[3])

    def test_health_and_domain_failures_latch_even_in_off(self):
        for method in ('off','rule','cbf'):
            for o,f in ((self.obs(p=(0,.2,.3)),frame()),(self.obs(),frame(ranges=[np.nan,4,4,4]))):
                s=self.make(method);d=s.step(o,f,.2)
                self.assertEqual(d.state,'ABORT');self.assertEqual(d.command,0)
                self.assertEqual(s.step(self.obs(),frame(.22,3),.22).state,'ABORT')

    def test_stale_changed_packet_and_missed_control_slot(self):
        s=self.make();self.assertEqual(s.step(self.obs(),frame(),1.).state,'ABORT')
        s=self.make();s.step(self.obs(),frame(),.2)
        self.assertEqual(s.step(self.obs(),frame(ranges=[3,4,4,4]),.22).reason,'nonmonotonic_frame')
        s=self.make();s.step(self.obs(),frame(),.2)
        self.assertEqual(s.step(self.obs(),frame(.4,4),.4).reason,'control_tick_timeout')
        s=self.make();s.step(self.obs(),frame(),.2)
        self.assertEqual(s.step(self.obs(),frame(.24,4),.24).reason,'control_period_mismatch')

    def test_lateral_noise_below_boundary_is_not_blind_sector_trip(self):
        s=self.make();d=s.step(self.obs(v=(.04,.02,0)),frame(),.2)
        self.assertEqual(d.state,'RUN');self.assertGreater(d.command,0)

    def test_stop_dwell_hold_and_distinct_fresh_packets(self):
        s=self.make('rule',True)
        self.assertEqual(s.step(self.obs(),frame(.2,2,[.18,4,4,4]),.2).state,'BRAKE')
        for k in range(1,23):
            t=.2+k*.02;d=s.step(self.obs(v=(0,0,0)),frame(t,2+k,[.18,4,4,4]),t)
        self.assertEqual(d.state,'HOLD');self.assertTrue(d.stopped)
        # One new clear frame held repeatedly does not count as three.
        t=.66;f=frame(t,30);s.step(self.obs(v=(0,0,0)),f,t)
        for t in (.68,.70):self.assertEqual(s.step(self.obs(v=(0,0,0)),f,t).state,'HOLD')
        self.assertEqual(s.step(self.obs(v=(0,0,0)),frame(.72,31),.72).state,'HOLD')
        self.assertEqual(s.step(self.obs(v=(0,0,0)),frame(.74,32),.74).state,'RUN')

    def test_manual_hold_cannot_auto_release(self):
        s=self.make('rule');s.state='HOLD'
        for k in range(30):d=s.step(self.obs(v=(0,0,0)),frame(.2+k*.02,k+2),.2+k*.02)
        self.assertEqual(d.state,'HOLD');self.assertEqual(d.command,0)

    def test_stop_requires_dwell_then_uses_exit_hysteresis(self):
        s=self.make('off')
        for k in range(25):
            t=.2+k*.02;speed=.035 if k%10==9 else .02
            d=s.step(self.obs(v=(speed,0,0)),frame(t,k+2),t)
            self.assertFalse(d.stopped)
        for k in range(25,45):
            t=.2+k*.02;d=s.step(self.obs(v=(.02,0,0)),frame(t,k+2),t)
        self.assertTrue(d.stopped)
        self.assertTrue(s.step(self.obs(v=(.035,0,0)),frame(1.1,100),1.1).stopped)
        self.assertFalse(s.step(self.obs(v=(.05,0,0)),frame(1.12,101),1.12).stopped)

    def test_uncertainty_sized_boundary_stop_precedes_set_exit(self):
        s=self.make();c=s.config;sc=s.sensing;v=.08
        # Construct raw range corresponding to a positive barrier of 4 mm.
        desired=c.reserve+c.horizon*(v+c.velocity_error)+.004
        raw=(desired+sc.radius+sc.noise_sigma*sc.noise_std)/np.cos(sc.half_fov)-sc.offsets[0]
        d=s.step(self.obs(v=(v,0,0)),frame(.2,2,[raw,4,4,4]),.2)
        self.assertEqual(d.reason,'cbf_boundary_stop');self.assertGreater(d.barrier,0)
        self.assertEqual(d.command,0);self.assertGreater(d.boundary_buffer,d.barrier)

    def test_late_qp_uses_zero_target(self):
        s=self.make()
        with patch('safety.forward.time.perf_counter',side_effect=[0.,.1]):
            d=s.step(self.obs(),frame(),.2)
        self.assertEqual(d.command,0);self.assertEqual(d.reason,'cbf_deadline')


if __name__=='__main__':unittest.main()
