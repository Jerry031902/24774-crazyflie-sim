"""Independent force/geometry checks; no process launches or aircraft I/O."""
from pathlib import Path
import sys
import unittest
import math
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from cpu_pid_cbf import RigidBody,measurement


class PlantTests(unittest.TestCase):
    def test_balanced_hover_force_has_no_translation_or_rotation(self):
        b=RigidBody()
        for _ in range(100):b.step(np.full(4,b.mass*9.81/4))
        np.testing.assert_allclose(b.p,[0,0,.3],atol=1e-12)
        np.testing.assert_allclose(b.omega,[0,0,0],atol=1e-12)

    def test_positive_pitch_accelerates_in_positive_world_x(self):
        b=RigidBody();angle=.1;b.q=np.array([math.cos(angle/2),0,math.sin(angle/2),0])
        b.step(np.full(4,b.mass*9.81/(4*math.cos(angle))))
        self.assertAlmostEqual(b.v[0],9.81*math.tan(angle)*.001,places=10)
        self.assertAlmostEqual(b.v[2],0,places=10)

    def test_virtual_wall_front_range_uses_sensor_offset_and_unique_sequence(self):
        b=RigidBody();rng=np.random.default_rng(713)
        a=measurement(b,1.,6.,1,0.,rng);c=measurement(b,1.,6.1,2,.1,rng)
        self.assertAlmostEqual(a.ranges[0],1-.01625,delta=.008)
        self.assertGreater(c.sample_time,a.sample_time)
        self.assertGreater(c.seq,a.seq)


if __name__=='__main__':unittest.main()
