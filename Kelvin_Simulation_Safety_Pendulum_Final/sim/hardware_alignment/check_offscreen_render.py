#!/usr/bin/env python3
"""Short GPU recording preflight, with no flight and no physics stepping."""
import argparse,json,sys,traceback
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT),str(ROOT/'sim')]

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    app=None;capture=None;report=dict(status='failed')
    try:
        from isaacsim import SimulationApp
        app=SimulationApp({'headless':True,'disable_viewport_updates':True,'width':1280,'height':720})
        import numpy as np
        import run_sim as runtime
        from navigation.missions import Mission
        from build_mission_scene import build_mission_scene
        from sim.hardware_alignment.viewport_recording import ViewportRecording
        scene=args.output/'scene.usd'
        mission=Mission('render_check','Offscreen render check',(0.,24.),(0.,8.),
            (dict(kind='box',name='Box',center=(8.4,4.),size=(.6,.6)),),(7.5,4.),(),(15.,4.),str(scene),obstacle_height=.6)
        build_mission_scene(mission,scene)
        sim,_=runtime.setup_simulation('firmware_pid',target_z_m=.3,scene_path=scene,initial_position=(7.5,4.,.3))
        before=runtime.read_state(0.)
        capture=ViewportRecording(sim,app,args.output,20,ROOT/'build/video_tools/ffmpeg')
        for i in range(3):
            row=dict(t=0.,phase='render_check_no_flight',recovery_state='DISABLED',x=7.5,y=4.,z=.3,vx=0.,vy=0.,
                body_gap_m=.53,command_forward_m_s=0.,command_left_m_s=0.)
            capture.capture(i*50,row)
        after=runtime.read_state(0.)
        same={k:bool(np.allclose(before[k],after[k],rtol=0.,atol=1e-9)) for k in
            ('position_m','orientation_wxyz','linear_velocity_m_s','angular_velocity_rad_s')}
        if not all(same.values()):raise RuntimeError('Render preflight changed physical state: '+str(same))
        from PIL import Image
        image=np.asarray(Image.open(args.output/'viewport_frames/00000.png').convert('RGB'))
        if image.mean()<1. or image.std()<1.:raise RuntimeError('Rendered frame is black or uniform')
        meta=capture.finish();capture=None
        report=dict(status='passed',capture=meta,physical_state_unchanged=same,
            image_mean=float(image.mean()),image_std=float(image.std()),scope='No flight and no physics step; rendering/PNG/MP4 preflight only')
        print('ISAAC_OFFSCREEN_RENDER_READY',flush=True)
    except BaseException as error:
        report.update(error=f'{type(error).__name__}: {error}');traceback.print_exc()
    finally:
        if capture is not None:
            try:capture.finish()
            except Exception:traceback.print_exc()
        (args.output/'render_check.json').write_text(json.dumps(report,indent=2)+'\n')
        if app is not None:app.close()
    return 0 if report['status']=='passed' else 1
if __name__=='__main__':raise SystemExit(main())
