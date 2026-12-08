import json,math,unittest
from pathlib import Path
import numpy as np
from .payload_length_safety import LengthSafety,nominal_distance
from .loaded_isaac.geometry import kinematics,score,ANCHOR

ROOT=Path(__file__).resolve().parents[2]

def fixture():
    return dict(body_mass_kg=.03,load_mass_kg=.005,anchor_body_m=[0,0,-.015],distance_margin_m=.01,max_speed_m_s=1,
                records=[dict(length_m=L,gain_s=.33,calibration_passed=True,validation_passed=True) for L in (.1,.2,.25)])

class LengthTests(unittest.TestCase):
    def test_longer_cable_rejects_same_command_in_extra_band(self):
        short=LengthSafety(fixture(),.2);long=LengthSafety(fixture(),.25)
        self.assertFalse(short.check(0,.56,.3,.3)[0]);self.assertTrue(long.check(0,.56,.3,.3)[0])
    def test_existing_budget_and_length_growth(self):
        a,b,c=[LengthSafety(fixture(),L) for L in (.1,.2,.25)]
        for v in (0,.1,.5,1):
            self.assertAlmostEqual(a.distance(v),.335+.35*v+nominal_distance(v))
            self.assertAlmostEqual(b.distance(v),a.distance(v));self.assertAlmostEqual(c.distance(v)-b.distance(v),.02)
        self.assertAlmostEqual(b.recovery_config().scan_front_range_m,.45)
        self.assertAlmostEqual(c.recovery_config().scan_front_range_m,.47)
    def test_geometry_uses_requested_length(self):
        state=dict(position_m=np.array([3.,4.,.3]),orientation_wxyz=np.array([1.,0,0,0]),angular_velocity_rad_s=np.zeros(3))
        load=dict(position_m=state['position_m']+ANCHOR+[0,0,-.25])
        self.assertAlmostEqual(kinematics(state,load,.25)['length_error_m'],0)
        self.assertAlmostEqual(score(state,load,length_limit=.25)['payload_floor_gap_m'],.025)
    def test_no_echo_is_not_failure_and_calibration_required(self):
        s=LengthSafety(fixture(),.2);self.assertFalse(s.check(0,math.inf,.3,.3)[0]);self.assertFalse(s.events)
        self.assertFalse(s.check(0,.1,.3,0)[0]);self.assertTrue(s.check(0,.2,.3,.3)[0])
        with self.assertRaisesRegex(ValueError,'Uncalibrated'):LengthSafety(fixture(),.3)
        with self.assertRaisesRegex(ValueError,'domain'):s.distance(1.2)
    def test_matlab_exported_parity(self):
        out=ROOT/'output/payload_length_final_20261207'
        fixtures=out/'PYTHON_PARITY_FIXTURES.json'
        if not fixtures.exists():self.skipTest('MATLAB campaign export not generated yet')
        for r in json.loads(fixtures.read_text()):
            s=LengthSafety(out/'CALIBRATION.json',r['length_m'])
            np.testing.assert_allclose([s.distance(v) for v in r['velocities_m_s']],r['distances_m'],rtol=0,atol=1e-12)
            for k,v in r['recovery'].items():self.assertAlmostEqual(getattr(s.recovery_config(),k),v,places=11)

if __name__=='__main__':unittest.main()
