import unittest
import numpy as np
from sim.hardware_alignment.recovery import RetreatRecovery


class RecoveryTests(unittest.TestCase):
    def begin(self):
        r=RetreatRecovery();self.assertTrue(r.trigger(0,{'safety_state':2}))
        return r

    def test_no_command_limit_before_emergency(self):
        r=RetreatRecovery();np.testing.assert_array_equal(r.filter([.8,0]),[.8,0])
        self.assertEqual(r.state,'RUN')

    def test_confirm_stop_then_restore_clearance_then_confirm_stop_and_rescan(self):
        r=self.begin();ranges=[.12,1.,1.,1.]
        for t in (0.,.1,.2):
            u,scan=r.update(t,[0,0],[0,0],ranges,1,0)
            np.testing.assert_array_equal(u,[0,0]);self.assertFalse(scan)
        r.update(.3,[0,0],[0,0],ranges,2,0)
        self.assertEqual(r.state,'BACKOFF')
        u,scan=r.update(.32,[-.001,0],[-.01,0],ranges,2,.02)
        np.testing.assert_array_equal(u,[-.1,0]);self.assertFalse(scan)
        r.update(4.,[-.35,0],[-.1,0],[.45,1,1,1],40,0)
        self.assertEqual(r.state,'BACKOFF_STOP')
        r.update(4.1,[-.37,0],[0,0],[.47,1,1,1],41,0)
        _,scan=r.update(4.4,[-.37,0],[0,0],[.47,1,1,1],44,0)
        self.assertTrue(scan);self.assertEqual(r.state,'RECOVER');self.assertEqual(r.scan_requests,1)
        np.testing.assert_allclose(r.filter([.8,0]),[.2,0])

    def test_rear_obstacle_prevents_retreat(self):
        r=self.begin();ranges=[.12,1,.3,1]
        r.update(0,[0,0],[0,0],ranges,1,0)
        u,scan=r.update(.3,[0,0],[0,0],ranges,4,0)
        self.assertEqual(r.state,'FAILED');self.assertEqual(r.reason,'back_not_clear')
        np.testing.assert_array_equal(u,[0,0]);self.assertFalse(scan)

    def test_stale_data_fails_without_blind_retreat(self):
        r=self.begin();u,_=r.update(.36,[0,0],[0,0],[.1,1,1,1],1,.36)
        self.assertEqual(r.reason,'stale_ranger');np.testing.assert_array_equal(u,[0,0])

    def test_retreat_distance_and_time_are_bounded(self):
        r=self.begin();ranges=[.1,1,1,1]
        r.update(0,[0,0],[0,0],ranges,1,0);r.update(.3,[0,0],[0,0],ranges,4,0)
        r.update(6,[-.51,0],[-.1,0],ranges,60,0)
        self.assertEqual(r.reason,'retreat_distance_limit')
        r=self.begin();r.update(8.01,[0,0],[.1,0],ranges,81,0)
        self.assertEqual(r.reason,'recovery_timeout')


if __name__=='__main__':unittest.main()
