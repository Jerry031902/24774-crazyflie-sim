"""Offline checks only. GPU/PhysX model checks run in the overnight job."""
import json,tempfile,unittest,io
from unittest.mock import Mock,patch
from pathlib import Path
import numpy as np
from .native_pid import LoadedPID
from .geometry import score,kinematics,LENGTH,ANCHOR
from .overnight import model_gate,pair_review
from .recording import HDRecording,encode_saved_capture
class OfflineTests(unittest.TestCase):
 def test_saved_capture_survives_renderer_cleanup_error(self):
  with tempfile.TemporaryDirectory() as tmp:
   recorder=HDRecording.__new__(HDRecording);recorder.out=Path(tmp);recorder.stream=io.StringIO();recorder.ffmpeg='ffmpeg';recorder.fps=20;recorder.count=41;recorder.dims={'close':(1920,1080),'overview':(1280,720)}
   recorder.products={n:Mock() for n in recorder.dims};recorder.annotators={n:Mock() for n in recorder.dims}
   recorder.annotators['overview'].detach.side_effect=TypeError('Invalid NodeObj object in Py_Node in getAttributes')
   def encoded(*args):
    for p in recorder.products.values():p.destroy.assert_not_called()
    for a in recorder.annotators.values():a.detach.assert_not_called()
    return dict(status='encoded',frames=41)
   with patch('sim.hardware_alignment.loaded_isaac.recording.encode_saved_capture',side_effect=encoded):result=recorder.finish()
   self.assertEqual(result['status'],'encoded');self.assertEqual(len(result['cleanup_warnings']),1)
   self.assertEqual(json.loads((Path(tmp)/'capture.json').read_text())['status'],'encoded')
   for p in recorder.products.values():p.destroy.assert_called_once()
 def test_missing_camera_frame_is_not_encoded_success(self):
  with tempfile.TemporaryDirectory() as tmp:
   folder=Path(tmp);(folder/'frames.csv').write_text('frame,t\n0,0\n');(folder/'close_frames').mkdir()
   with self.assertRaisesRegex(RuntimeError,'Missing or extra'):
    encode_saved_capture(folder,'unused',20,1)
 def test_pid_matches_256_matlab_calls(self):
  f=json.loads(Path(__file__).with_name('pid_fixture.json').read_text());p=LoadedPID();p.trim(f['initial'],f['trim_target'],f['trim_force'])
  for r in f['records']:np.testing.assert_allclose(p.step(r['state'],r['target']),r['expected'],rtol=0,atol=1e-7)
 def test_equilibrium_total_force(self):
  p=LoadedPID();s=np.array([3,4,.3,0,0,0,1,0,0,0,0,0,0.]);u=np.array([0,0,.3,0,0.]);p.trim(s,u,.035*9.81);out=p.step(s,u)
  self.assertAlmostEqual(out[0],.035*9.81,places=4);self.assertTrue(np.all(out[4:8]>0))
 def test_load_can_hit_while_body_clear(self):
  state=dict(position_m=np.array([6.495,4,.3]),orientation_wxyz=np.array([1.,0,0,0]),angular_velocity_rad_s=np.zeros(3))
  load=dict(position_m=state['position_m']+ANCHOR+LENGTH*np.array([.5,0,-np.sqrt(.75)]))
  g=score(state,load,[6.9,4,.3]);self.assertGreater(g['body_box_gap_m'],0);self.assertLess(g['load_box_gap_m'],0);self.assertAlmostEqual(kinematics(state,load)['length_error_m'],0,places=12)
 def test_hover_gate_rejects_constraint_or_render_failure(self):
  good=dict(status='measured',collision=False,max_rope_error_m=.0001,max_height_error_m=.001,min_payload_floor_gap_m=.074,final_horizontal_speed_m_s=.001,capture=dict(status='encoded'))
  self.assertTrue(model_gate(good,'hover')['passed']);self.assertFalse(model_gate(dict(good,max_rope_error_m=.02),'hover')['passed']);self.assertFalse(model_gate(dict(good,capture={}),'hover')['passed'])
 def fixture(self,folder,on_arrived=True,prefix_delta=0):
  for mode in ('off','on'):
   p=folder/mode;p.mkdir();r=dict(status='measured',protocol={'same':True},pid={'same':True},model={'same':True},native_v5={'same':True},first_box_packet={'sample_s':3.1,'delivery_s':3.2,'range_mm':484},source_sha256={'same':True},interventions_before_popup=0,collision=mode=='off',arrived=mode=='on' and on_arrived,outcome='goal_reached' if mode=='on' and on_arrived else 'timeout',physical_box_contact={'load':True} if mode=='off' else None,min_body_box_gap_m=.02,min_load_box_gap_m=-.001 if mode=='off' else .02,min_cable_box_gap_m=.01)
   (p/'result.json').write_text(json.dumps(r));a=np.zeros((3020,33));a[0,0]=prefix_delta if mode=='on' else 0;np.save(p/'pre_event_physics.npy',a)
 def test_contrast_requires_arrival_and_matching_prefix(self):
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);self.fixture(p);self.assertTrue(pair_review(p)['collision_contrast'])
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);self.fixture(p,on_arrived=False);self.assertFalse(pair_review(p)['collision_contrast'])
  with tempfile.TemporaryDirectory() as tmp:
   p=Path(tmp);self.fixture(p,prefix_delta=.01);self.assertFalse(pair_review(p)['controls_valid'])
if __name__=='__main__':unittest.main()
