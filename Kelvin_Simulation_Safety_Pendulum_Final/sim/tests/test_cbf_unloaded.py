"""No radio: analytic QP, 3-D cone bounds and control ownership tests."""
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from safety import SafetyConfig,SafetySupervisor
from safety.cbf import project_2d,cone_supports,filter_command
from safety.core import primary_monitor
from test_safety import observe,frame,FakeNavigator


class QPTests(unittest.TestCase):
    def test_triangle_projection_and_empty_set(self):
        A=np.array([[-1,0],[0,-1],[1,1]],float);b=np.array([0,0,1.])
        np.testing.assert_allclose(project_2d([1,1],A,b),[.5,.5])
        self.assertIsNone(project_2d([0,0],np.array([[1,0],[-1,0]]),np.array([-1,-1])))
        self.assertIsNone(project_2d([0,0],np.array([[0,0]]),np.array([-1.])))

    def test_cone_enclosure_over_tilted_random_directions(self):
        rng=np.random.default_rng(712)
        for _ in range(50):
            n=rng.normal(size=3);n/=np.linalg.norm(n)
            v=rng.normal(size=2);angle=math.acos(np.clip(n@np.r_[v,0]/np.linalg.norm(v),-1,1))
            exact=max(np.linalg.norm(v)*math.cos(max(angle-math.radians(13.5),0)),0)
            bound=max(cone_supports(n,math.radians(13.5))@v)
            self.assertGreaterEqual(bound+1e-12,exact)


class FilterTests(unittest.TestCase):
    def test_solver_deadline_configuration_does_not_restrict_legacy_heartbeat(self):
        SafetyConfig(heartbeat_timeout=.01)
        with self.assertRaises(ValueError):SafetyConfig(filter_method='cbf_scalar',heartbeat_timeout=.01)

    def test_late_solver_result_is_rejected_even_if_geometrically_feasible(self):
        c=SafetyConfig(filter_method='cbf_scalar',cruise_speed=.1)
        f=frame()
        with patch('safety.cbf.time.perf_counter',side_effect=[0.,.1]):
            _,info=filter_command(f,f.ranges,observe(),np.array([.1,0]),.2,c)
        self.assertFalse(info.feasible);self.assertEqual(info.reason,'cbf_deadline')

    def test_clear_command_and_unknown_frame(self):
        c=SafetyConfig(filter_method='cbf_vector',cruise_speed=.1)
        f=frame();o=observe();u,d=filter_command(f,f.ranges,o,np.array([.1,0]),.2,c)
        self.assertTrue(d.feasible);np.testing.assert_allclose(u,[.1,0],atol=1e-10)
        f.ranges[0]=np.nan
        _,d=filter_command(f,f.ranges,o,np.array([.1,0]),.2,c)
        self.assertFalse(d.feasible)

    def test_wall_projection_reduces_before_backup_and_respects_barrier(self):
        for method in ('cbf_scalar','cbf_vector'):
            c=SafetyConfig(filter_method=method,cruise_speed=.1,half_fov=0.)
            raw=.1+c.radius-c.offsets[0]
            f=frame(ranges=[raw,4,4,4]);o=observe(velocity=(.1,0,0))
            u,d=filter_command(f,f.ranges,o,np.array([.1,0]),.2,c)
            self.assertTrue(d.feasible);self.assertGreater(u[0],0);self.assertLess(u[0],.1)
            self.assertGreaterEqual(min(d.residual),-1e-8)
            self.assertFalse(primary_monitor(f,f.ranges,o,u,.2,c).trip)

    def test_outside_set_returns_failure_to_supervisor(self):
        c=SafetyConfig(filter_method='cbf_vector');f=frame(ranges=[.1,4,4,4])
        s=SafetySupervisor(c);s.state='NORMAL'
        u,_=s.step(observe(velocity=(.5,0,0)),f,.2,FakeNavigator())
        np.testing.assert_array_equal(u,[0,0]);self.assertFalse(s.accepted)


class PauseTests(unittest.TestCase):
    def setup_pause(self):
        s=SafetySupervisor(SafetyConfig(require_motion_coverage=True,preserve_coverage_plan=True))
        s.state='NORMAL';o=observe(velocity=(.025,.025,0));f=frame()
        n=FakeNavigator((0,.3));s.step(o,f,.2,n)
        self.assertIsNotNone(s.coverage_pause);self.assertFalse(s.need_replan)
        return s,n

    def test_pause_retains_plan_but_does_not_release_without_healthy_frames(self):
        s,n=self.setup_pause()
        for seq in (3,4,5):s.step(observe(),frame(seq*.1,seq),seq*.1,n)
        self.assertEqual(s.state,'RECOVER');self.assertEqual(n.resumes,0)

    def test_distance_or_timeout_invalidates_plan(self):
        s,n=self.setup_pause();s.step(observe(),frame(.3,3,[.05,4,4,4]),.3,n)
        self.assertTrue(s.need_replan);self.assertIsNone(s.coverage_pause)
        s,n=self.setup_pause();s.step(observe(),frame(1.3,8),1.3,n)
        self.assertTrue(s.need_replan);self.assertIsNone(s.coverage_pause)


if __name__=='__main__':unittest.main()
