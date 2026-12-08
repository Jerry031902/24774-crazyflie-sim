"""Large actual RTX tracking and overview cameras; capture never steps physics."""
import csv,json,hashlib,subprocess
from pathlib import Path
import numpy as np

CAMERA_DIMS={'close':(1920,1080),'overview':(1280,720)}

def encode_saved_capture(out,ffmpeg,fps,count,dims=None):
 """Encode and decode-check existing RTX PNGs without importing Isaac."""
 from PIL import Image
 out=Path(out);dims=dims or CAMERA_DIMS
 result=dict(status='no_frames',frames=count,fps=fps,resolution=dims,actual_rtx=True,tracking_camera=True,geometry_scaled=False)
 if count:
  with (out/'frames.csv').open() as stream:
   rows=list(csv.DictReader(stream))
  if len(rows)!=count or [int(r['frame']) for r in rows]!=list(range(count)):
   raise RuntimeError('Camera frames and recorded timestamps do not match')
  for name,size in dims.items():
   frames=sorted((out/(name+'_frames')).glob('*.png'))
   if [p.name for p in frames]!=[f'{i:05d}.png' for i in range(count)]:
    raise RuntimeError('Missing or extra saved camera frames: '+name)
   digest=hashlib.sha256()
   for frame in frames:
    with Image.open(frame) as im:
     if im.size!=tuple(size):raise RuntimeError('Incorrect camera resolution: '+str(frame))
     im.verify()
    digest.update(frame.read_bytes())
   target=out/('close_1920x1080.mp4' if name=='close' else 'overview.mp4')
   subprocess.run([str(ffmpeg),'-y','-v','error','-framerate',str(fps),'-i',str(out/(name+'_frames')/'%05d.png'),'-frames:v',str(count),'-an','-c:v','libx264','-preset','fast','-crf','17','-pix_fmt','yuv420p','-threads','2','-movflags','+faststart',str(target)],check=True)
   with subprocess.Popen([str(ffmpeg),'-v','error','-xerror','-i',str(target),'-map','0:v:0','-f','rawvideo','-pix_fmt','rgb24','-'],stdout=subprocess.PIPE) as probe:
    decoded_bytes=0
    while True:
     chunk=probe.stdout.read(4*1024*1024)
     if not chunk:break
     decoded_bytes+=len(chunk)
    if probe.wait():raise RuntimeError('Encoded video failed decoding: '+name)
   if decoded_bytes!=count*size[0]*size[1]*3:
    raise RuntimeError('Encoded video frame count/resolution mismatch: '+name)
   result[name+'_sha256']=hashlib.sha256(target.read_bytes()).hexdigest()
   result[name+'_frames_sha256']=digest.hexdigest()
  result['status']='encoded'
 return result

class HDRecording:
 def __init__(self,sim,app,out,ffmpeg,fps=20):
  from isaacsim.core.utils.stage import get_current_stage
  from pxr import UsdGeom,Gf,Usd
  import omni.replicator.core as rep
  self.sim,self.app,self.out,self.ffmpeg,self.fps=sim,app,Path(out),str(ffmpeg),fps;self.rep=rep;self.Gf=Gf;self.Usd=Usd;self.stage=get_current_stage();self.count=0;self.last_tick=None;self.writer=None
  self.cameras={};self.camera_ops={};self.products={};self.annotators={};self.dims=CAMERA_DIMS.copy()
  rep.orchestrator.set_capture_on_play(False)
  for name,size in self.dims.items():
   (self.out/(name+'_frames')).mkdir();camera=UsdGeom.Camera.Define(self.stage,'/World/LoadedCamera_'+name)
   camera.CreateFocalLengthAttr(45. if name=='close' else 28.);camera.CreateHorizontalApertureAttr(36.);camera.CreateVerticalApertureAttr(20.25);camera.CreateClippingRangeAttr(Gf.Vec2f(.005,100.));self.cameras[name]=camera
   self.camera_ops[str(camera.GetPath())]=UsdGeom.Xformable(camera).MakeMatrixXform()
   product=rep.create.render_product(str(camera.GetPath()),size);ann=rep.AnnotatorRegistry.get_annotator('rgb');ann.attach(product);product.hydra_texture.set_updates_enabled(False);self.products[name]=product;self.annotators[name]=ann
  self.cable=UsdGeom.BasisCurves.Define(self.stage,'/World/LoadVisualCable');self.cable.CreateTypeAttr('linear');self.cable.CreateCurveVertexCountsAttr([2]);self.cable.CreateWidthsAttr([.001]);self.cable.CreateDisplayColorAttr([Gf.Vec3f(.05,.65,.15)])
  self.stream=(self.out/'frames.csv').open('w',newline='');self.writer=None
 def camera_pose(self,camera,eye,target):
  look=self.Gf.Matrix4d().SetLookAt(self.Gf.Vec3d(*eye),self.Gf.Vec3d(*target),self.Gf.Vec3d(0,0,1));self.camera_ops[str(camera.GetPath())].Set(look.GetInverse())
 def capture(self,tick,row,anchor):
  if self.last_tick==tick:return
  from PIL import Image
  p=np.array([row['x'],row['y'],row['z']]);lp=np.array([row['load_x'],row['load_y'],row['load_z']])
  self.camera_pose(self.cameras['close'],p+[-.55,-.85,.45],p+[.10,0,-.08]);self.camera_pose(self.cameras['overview'],(6.,.2,5.),(6.,4.,.15))
  self.cable.GetPointsAttr().Set([self.Gf.Vec3f(*anchor),self.Gf.Vec3f(*lp)])
  before=self.sim.current_time_step_index
  for product in self.products.values():product.hydra_texture.set_updates_enabled(True)
  try:
   buffers={}
   for attempt in range(3 if self.count==0 else 1):
    self.rep.orchestrator.step(rt_subframes=4,delta_time=0.0,pause_timeline=False);buffers={}
    for name,ann in self.annotators.items():
     image=np.asarray(ann.get_data());w,h=self.dims[name]
     if image.dtype==np.uint8 and image.ndim==3 and image.shape[:2]==(h,w) and image.shape[2] in (3,4):buffers[name]=np.ascontiguousarray(image[:,:,:3])
    if len(buffers)==len(self.annotators) and all(b.mean()>=1 and b.std()>=1 for b in buffers.values()):break
   if len(buffers)!=len(self.annotators):raise RuntimeError('Renderer did not initialize both RGB buffers')
   for name,rgb in buffers.items():
    if self.count==0 and (rgb.mean()<1 or rgb.std()<1):raise RuntimeError('Black/uniform rendered camera: '+name)
    Image.fromarray(rgb).save(self.out/(name+'_frames')/f'{self.count:05d}.png')
  finally:
   for product in self.products.values():product.hydra_texture.set_updates_enabled(False)
  if self.sim.current_time_step_index!=before:raise RuntimeError('Capture advanced physics')
  record=dict(frame=self.count,**row)
  if self.writer is None:self.writer=csv.DictWriter(self.stream,fieldnames=list(record));self.writer.writeheader()
  self.writer.writerow(record);self.stream.flush();self.last_tick=tick;self.count+=1
  if self.count%self.fps==0:print(f'HD_CAPTURE frames={self.count} nav_t={row["t"]:.2f}',flush=True)
 def finish(self):
  self.stream.close();warnings=[]
  try:
   # Shared SyntheticData nodes can disappear during teardown. Saved frames
   # must be encoded before touching any renderer/annotator resources.
   result=encode_saved_capture(self.out,self.ffmpeg,self.fps,self.count,self.dims)
  finally:
   for name,ann in self.annotators.items():
    try:ann.detach(self.products[name])
    except Exception as e:warnings.append(f'{name} detach: {type(e).__name__}: {e}')
   for name,product in self.products.items():
    try:product.destroy()
    except Exception as e:warnings.append(f'{name} destroy: {type(e).__name__}: {e}')
   if warnings:
    (self.out/'capture_cleanup_warnings.json').write_text(json.dumps(warnings,indent=2)+'\n')
    print('HD_CAPTURE_CLEANUP_WARNINGS='+json.dumps(warnings),flush=True)
  result['cleanup_warnings']=warnings
  (self.out/'capture.json').write_text(json.dumps(result,indent=2)+'\n');return result
