"""Optional actual Isaac RTX camera capture; no command/physics changes.

Uses a headless Replicator RGB render product, not desktop viewport capture.
Capture advances rendering only, checks the physics step counter, and preserves
raw PNGs plus frame timestamps. The writer is inactive in ordinary experiments.
"""
import csv
import hashlib
import json
from pathlib import Path
import subprocess


def frame_due(tick,start_tick,fps):
    """Integer physics ticks, including the first navigation state."""
    step=1000//fps
    return tick>=start_tick and (tick-start_tick)%step==0


class ViewportRecording:
    def __init__(self,sim,app,output,fps,ffmpeg):
        from isaacsim.core.utils.stage import get_current_stage
        import omni.replicator.core as rep
        from pxr import Gf,Usd,UsdGeom
        self.sim,self.app,self.output,self.fps=sim,app,Path(output),fps
        self.ffmpeg=Path(ffmpeg);self.rep=rep
        self.frames=self.output/'viewport_frames';self.frames.mkdir()
        self.stage=get_current_stage();self.Gf=Gf;self.Usd=Usd
        self.camera=UsdGeom.Camera.Define(self.stage,'/World/PopupRecordingCamera')
        self.camera.CreateFocalLengthAttr(28.)
        self.camera.CreateHorizontalApertureAttr(36.);self.camera.CreateVerticalApertureAttr(20.25)
        self.camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100.))
        self.eye=(10.4,1.,10.);self.target=(10.4,4.,.1)
        look=Gf.Matrix4d().SetLookAt(Gf.Vec3d(*self.eye),Gf.Vec3d(*self.target),Gf.Vec3d(0,0,1))
        UsdGeom.Xformable(self.camera).MakeMatrixXform().Set(look.GetInverse())
        import math
        # Curves are visual-only; no collision API or sensor state is modified.
        self.ring=UsdGeom.BasisCurves.Define(self.stage,'/World/RecordingBodyEnvelope')
        self.ring.CreateTypeAttr('linear');self.ring.CreateCurveVertexCountsAttr([49])
        self.ring.CreateWidthsAttr([.004]);self.ring.CreateDisplayColorAttr([Gf.Vec3f(.9,.05,.15)])
        self.circle=[(.07*math.cos(math.tau*i/48),.07*math.sin(math.tau*i/48)) for i in range(49)]
        self.ring.CreatePointsAttr([Gf.Vec3f(0,0,-10) for _ in self.circle])
        goal=UsdGeom.BasisCurves.Define(self.stage,'/World/RecordingGoal')
        goal.CreateTypeAttr('linear');goal.CreateCurveVertexCountsAttr([49]);goal.CreateWidthsAttr([.015])
        goal.CreateDisplayColorAttr([Gf.Vec3f(.1,.8,.3)])
        goal.CreatePointsAttr([Gf.Vec3f(15+.18*math.cos(math.tau*i/48),4+.18*math.sin(math.tau*i/48),.015) for i in range(49)])
        transform=UsdGeom.Xformable(self.camera).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse()
        self.world_to_clip=transform*self.camera.GetCamera(Usd.TimeCode.Default()).frustum.ComputeProjectionMatrix()
        self.stream=(self.output/'viewport_frames.csv').open('w',newline='')
        self.writer=None;self.count=0;self.last_tick=None
        rep.orchestrator.set_capture_on_play(False)
        self.render_product=rep.create.render_product(str(self.camera.GetPath()),(1280,720))
        self.annotator=rep.AnnotatorRegistry.get_annotator('rgb')
        self.annotator.attach(self.render_product)
        self.render_product.hydra_texture.set_updates_enabled(False)
        self.render_rgb()  # Initialize and check the camera before the flight starts.
        self.metadata=dict(status='capturing',source='Actual Isaac RTX camera images during fresh closed-loop execution',backend='replicator_rgb_headless',
            replay=False,fps=fps,resolution=[1280,720],camera_eye=self.eye,camera_target=self.target,
            visual_additions='Goal marker and 7 cm scoring envelope; no added colliders',physics_step_advanced_by_capture=False)

    def render_rgb(self):
        """Render the current state without advancing physics or needing an X window."""
        import numpy as np
        if not self.app.is_running():raise RuntimeError('Isaac renderer stopped')
        before=self.sim.current_time_step_index
        self.render_product.hydra_texture.set_updates_enabled(True)
        try:
            # NVIDIA 5.1 event-driven SDG pattern: zero timeline delta, no pause.
            self.rep.orchestrator.step(rt_subframes=4,delta_time=0.0,pause_timeline=False)
            raw=np.asarray(self.annotator.get_data())
            if raw.dtype!=np.uint8 or raw.ndim!=3 or raw.shape[:2]!=(720,1280) or raw.shape[2] not in (3,4):
                raise RuntimeError(f'Invalid rendered RGB buffer: shape={raw.shape}, dtype={raw.dtype}')
            result=np.ascontiguousarray(raw[:,:,:3])
        finally:self.render_product.hydra_texture.set_updates_enabled(False)
        if self.sim.current_time_step_index!=before:raise RuntimeError('Offscreen capture unexpectedly advanced physics')
        return result

    def capture(self,tick,row):
        if tick==self.last_tick:return
        from pxr import Gf
        # Horizontal scoring envelope is drawn near the floor, not a physical body.
        self.ring.GetPointsAttr().Set([Gf.Vec3f(row['x']+x,row['y']+y,.012) for x,y in self.circle])
        before=self.sim.current_time_step_index
        from PIL import Image
        p=self.frames/f'{self.count:05d}.png'
        Image.fromarray(self.render_rgb()).save(p)
        if self.sim.current_time_step_index!=before:raise RuntimeError('Viewport capture unexpectedly advanced physics')
        clip=self.world_to_clip.Transform(Gf.Vec3d(row['x'],row['y'],row['z']))
        line=dict(frame=self.count,world_time_s=row['t'],phase=row['phase'],recovery_state=row['recovery_state'],
            x=row['x'],y=row['y'],z=row['z'],true_vx=row['vx'],true_vy=row['vy'],body_gap_m=row['body_gap_m'],
            command_forward_m_s=row['command_forward_m_s'],command_left_m_s=row['command_left_m_s'],
            screen_x_px=(clip[0]+1)*640,screen_y_px=(1-clip[1])*360)
        if self.writer is None:self.writer=csv.DictWriter(self.stream,fieldnames=list(line));self.writer.writeheader()
        self.writer.writerow(line);self.stream.flush();self.last_tick=tick;self.count+=1
        if self.count%self.fps==0:print(f'VIEWPORT_CAPTURE frames={self.count} world_time={row["t"]:.2f}s',flush=True)

    def finish(self):
        self.stream.close()
        self.annotator.detach(self.render_product)
        self.render_product.destroy()
        self.metadata['frames']=self.count
        if self.count:
            subprocess.run([str(self.ffmpeg),'-y','-loglevel','error','-framerate',str(self.fps),'-i',str(self.frames/'%05d.png'),
                '-frames:v',str(self.count),'-an','-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p',
                '-threads','2','-movflags','+faststart',str(self.output/'viewport.mp4')],check=True)
            self.metadata.update(status='encoded',video_sha256=hashlib.sha256((self.output/'viewport.mp4').read_bytes()).hexdigest(),
                timing='Regular frame grid plus the terminal state; actual timestamps retained in viewport_frames.csv')
        (self.output/'viewport_capture.json').write_text(json.dumps(self.metadata,indent=2)+'\n')
        return self.metadata
