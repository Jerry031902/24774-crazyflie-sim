"""Scientific-control checks for the simulation-only popup transfer."""
from copy import deepcopy
import unittest
from sim.hardware_alignment.popup_case import appearance_time,protocol
from sim.hardware_alignment.check_popup_pair import summarize


def fixture():
    off=dict(status='measured',method='off',protocol=protocol(.8,.29),model={'mass':.03},
             source_sha256={'runner':'a'},native_v5={'firmware_sha256':{'c':'b'}},firmware_binding_sha256='binary',
             popup=dict(appearance_requested_world_s=10.198,box_center_m=[8.,4.,.3],nav_start_world_s=8.16),
             pre_popup_state_motor_sha256='prefix',interventions_before_popup=0,collision=True,arrived=False,
             terminal_phase='navigate',final_true_goal_distance_m=7.,final_true_horizontal_speed_m_s=.3)
    on=deepcopy(off);on.update(method='on',collision=False,arrived=True,terminal_phase='hold',
                              final_true_goal_distance_m=.08,final_true_horizontal_speed_m_s=.001)
    return off,on


class PopupPairTests(unittest.TestCase):
    def test_matching_pair_can_show_protection_and_completion(self):
        self.assertTrue(summarize(*fixture())['protection_with_completion'])

    def test_different_world_box_invalidates_contrast(self):
        off,on=fixture();on['popup']['box_center_m'][0]+=.01
        r=summarize(off,on);self.assertFalse(r['experimental_controls_passed']);self.assertFalse(r['collision_contrast_observed'])

    def test_earlier_safety_floor_intervention_invalidates_matched_encounter(self):
        off,on=fixture();on['interventions_before_popup']=1;on['pre_popup_state_motor_sha256']='changed'
        r=summarize(off,on);self.assertFalse(r['experimental_controls_passed']);self.assertFalse(r['protection_with_completion'])

    def test_no_collision_with_timeout_is_not_completion(self):
        off,on=fixture();on.update(arrived=False,terminal_phase='navigate')
        r=summarize(off,on);self.assertTrue(r['collision_contrast_observed']);self.assertFalse(r['on_safe_completion'])

    def test_enable_request_precedes_normal_sample_by_two_physics_ticks(self):
        for start in (1.94,8.16,8.2,8.26):
            t=appearance_time(start)
            self.assertGreaterEqual(t+.002+1e-9,start+2.)
            self.assertAlmostEqual((t+.002)/.1,round((t+.002)/.1),places=9)


if __name__=='__main__':unittest.main()
