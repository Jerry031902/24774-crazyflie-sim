"""Focused front-distance/staleness tests; no broad simulation or hardware."""
import ctypes as ct
import math,subprocess,tempfile,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
SRC=ROOT/'real/jerry_native_pair/firmware/src'
PIN=ROOT/'apps/wedgebug'

class FrontOnlyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory();p=Path(cls.tmp.name)/'front.so'
        subprocess.run(['gcc','-std=c11','-Wall','-Wextra','-Werror','-shared','-fPIC','-O2',
            '-I',str(SRC),str(Path(__file__).with_name('front_only_harness.c')),
            str(SRC/'front_safety.c'),str(SRC/'wedgebug.c'),'-lm','-o',str(p)],check=True)
        cls.lib=ct.CDLL(str(p));cls.lib.reset_front.argtypes=[ct.c_int]
        cls.lib.reset_front_freeze.argtypes=[ct.c_int]
        cls.lib.request_front.argtypes=[ct.c_float]*3
        cls.lib.step_front.argtypes=[ct.c_int,ct.c_int,*([ct.c_float]*3),ct.POINTER(ct.c_float)]
        cls.lib.frontSafetyStopDistance.argtypes=[ct.c_float];cls.lib.frontSafetyStopDistance.restype=ct.c_float
    @classmethod
    def tearDownClass(cls):cls.tmp.cleanup()
    def setUp(self):self.lib.reset_front(1)
    def step(self,t=0,sample=None,front=1.5,speed=.1,yaw=0.):
        u=(ct.c_float*3)();self.lib.step_front(t,t if sample is None else sample,front,speed,yaw,u);return list(u)

    def test_front_clear_sides_close_and_changing_yaw_preserve_jerry_commands(self):
        self.lib.request_front(.1,-.02,.7)
        for i,yaw in enumerate((0.,-.45,-.60,-1.62)):
            np.testing.assert_allclose(self.step(t=i*100,yaw=yaw),[.1,-.02,.7],atol=1e-7)
    def test_forward_braking_never_overwrites_yaw_or_side_command(self):
        self.lib.request_front(.1,-.02,.7)
        np.testing.assert_allclose(self.step(front=.4),[0.,-.02,.7],atol=1e-7)
    def test_scan_keeps_original_yaw_even_with_close_front(self):
        self.lib.scan_front();self.lib.request_front(0.,0.,-.8)
        np.testing.assert_allclose(self.step(front=.2,speed=0.),[0.,0.,-.8],atol=1e-7)
    def test_brake_requests_original_stop_scan_once(self):
        self.step(front=.4,speed=.1)
        self.assertEqual(self.lib.resumes_front(),1)
        self.lib.request_front(0.,0.,.7)
        self.step(t=100,front=.37,speed=0.)
        self.assertEqual(self.lib.resumes_front(),1);self.assertEqual(self.lib.mode_front(),2)
        self.lib.request_front(0.,0.,.7)
        for t in (200,300,400):self.step(t=t,front=.3,speed=0.)
        self.assertEqual(self.lib.resumes_front(),1)
    def test_real_jerry_scan_stop_handles_motion_before_turning(self):
        self.lib.real_nav_front()
        self.step(front=.4,speed=.1)
        self.assertEqual(self.lib.resumes_front(),1)
        self.assertEqual(self.step(t=20,front=.4,speed=.1),[0.,0.,0.])
        self.assertEqual(self.lib.resumes_front(),1)
    def test_fresh_no_return_preserves_speed(self):
        self.assertAlmostEqual(self.step(front=math.inf)[0],.1,places=6)
    def test_stale_ranger_stops_and_lands(self):
        self.assertEqual(self.step(t=360,sample=0),[0.,0.,0.]);self.assertEqual(self.lib.landed_front(),17)
    def test_off_bypasses_the_new_safety_hook(self):
        self.lib.reset_front(0)
        np.testing.assert_allclose(self.step(t=1000,sample=0,front=.1),[.1,0.,.7],atol=1e-7)
        self.assertEqual(self.lib.landed_front(),0)
    def test_injected_freeze_expires_consumer_frame_while_live_samples_continue(self):
        self.lib.reset_front_freeze(1)
        for t in range(0,10241,20):
            self.step(t=t,sample=(t//100)*100,front=math.inf)
            self.assertEqual(self.lib.landed_front(),0)
        self.assertEqual(self.step(t=10260,sample=10200,front=math.inf),[0.,0.,0.])
        self.assertEqual(self.lib.landed_front(),17)
    def test_stop_requirement_grows_with_forward_speed(self):
        distances=[self.lib.frontSafetyStopDistance(v) for v in (0.,.1,.2)]
        self.assertLess(distances[0],distances[1]);self.assertLess(distances[1],distances[2])
        self.assertAlmostEqual(distances[1],.41368957,places=6)
    def test_original_jerry_navigation_takeoff_pid_and_guards_unchanged(self):
        for name in ('wedgebug.c','wedgebug.h'):
            self.assertEqual((SRC/name).read_bytes(),(PIN/'src'/name).read_bytes())
        self.assertEqual((SRC.parent/'app-config').read_bytes(),(PIN/'app-config').read_bytes())
        old=(PIN/'src/wedgebug_app.c').read_text();new=(SRC/'wedgebug_app.c').read_text()
        for a,b in [('static void guards(','static void step('),
                    ('    case STATE_TAKEOFF:','    case STATE_NAVIGATE:'),
                    ('static void sendHover(','static void stopMotors(')]:
            self.assertEqual(old[old.index(a):old.index(b)],new[new.index(a):new.index(b)])

if __name__=='__main__':unittest.main()
