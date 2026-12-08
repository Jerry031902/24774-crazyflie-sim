"""Recording must not advance the controller's physical experiment."""
import io,tempfile,unittest
import numpy as np
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from sim.hardware_alignment.viewport_recording import ViewportRecording,frame_due
from sim.hardware_alignment.compose_viewport_pair import BUNDLED_FONTS,font

class BundledFontTests(unittest.TestCase):
    def test_regular_and_bold_load_when_container_has_no_system_fonts(self):
        original=Path.is_file
        def project_assets_only(path):
            return original(path) if path.is_relative_to(BUNDLED_FONTS) else False
        font.cache_clear()
        try:
            with patch.object(Path,'is_file',project_assets_only):
                for bold in (False,True):
                    loaded=font(20,bold)
                    self.assertTrue(Path(loaded.path).is_relative_to(BUNDLED_FONTS))
        finally:font.cache_clear()

class RecordingTests(unittest.TestCase):
    def test_navigation_start_offset_does_not_shift_video_clock(self):
        # Navigation begins at 7.920 s, not on a global 50 ms boundary.
        ticks=[t for t in range(7920,8121) if frame_due(t,7920,20)]
        self.assertEqual(ticks,[7920,7970,8020,8070,8120])

    def make_recorder(self,folder,advance):
        r=ViewportRecording.__new__(ViewportRecording)
        r.last_tick=None;r.count=0;r.frames=Path(folder);r.stream=io.StringIO();r.writer=None;r.fps=20
        r.circle=[(0,0)];r.ring=SimpleNamespace(GetPointsAttr=lambda:SimpleNamespace(Set=lambda x:None))
        r.world_to_clip=SimpleNamespace(Transform=lambda x:(0,0,0));r.viewport=object()
        r.sim=SimpleNamespace(current_time_step_index=100)
        r.app=SimpleNamespace(is_running=lambda:True);r.render_calls=[]
        def render(**kwargs):
            r.render_calls.append(kwargs);r.sim.current_time_step_index+=advance
        r.rep=SimpleNamespace(orchestrator=SimpleNamespace(step=render))
        r.render_product=SimpleNamespace(hydra_texture=SimpleNamespace(set_updates_enabled=lambda enabled:None))
        r.annotator=SimpleNamespace(get_data=lambda:np.zeros((720,1280,4),dtype=np.uint8))
        return r

    def test_capture_is_observational_and_rejects_physics_advance(self):
        row=dict(t=1.,phase='navigate',recovery_state='RUN',x=0.,y=0.,z=.3,vx=.1,vy=0.,
                 body_gap_m=.3,command_forward_m_s=.1,command_left_m_s=0.)
        gf=SimpleNamespace(Vec3f=lambda *x:x,Vec3d=lambda *x:x)
        with tempfile.TemporaryDirectory() as folder,patch.dict('sys.modules',{'pxr':SimpleNamespace(Gf=gf)}):
            r=self.make_recorder(folder,0);r.capture(100,row)
            self.assertEqual(r.sim.current_time_step_index,100);self.assertEqual(r.count,1)
            self.assertEqual(r.render_calls,[dict(rt_subframes=4,delta_time=0.,pause_timeline=False)])
            r.capture(100,row);self.assertEqual(r.count,1)
            bad=self.make_recorder(folder,1)
            with self.assertRaisesRegex(RuntimeError,'advanced physics'):bad.capture(100,row)
if __name__=='__main__':unittest.main()
