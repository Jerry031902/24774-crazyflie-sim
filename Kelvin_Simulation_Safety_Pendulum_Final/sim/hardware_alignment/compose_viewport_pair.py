#!/usr/bin/env python3
"""Compose only actual viewport PNGs; never synthesize flight motion."""
import argparse,bisect,csv,hashlib,json,math,subprocess
from functools import lru_cache
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
ROOT=Path(__file__).resolve().parents[2]
BUNDLED_FONTS=Path(__file__).resolve().parent/'assets/fonts'
RESAMPLE=Image.Resampling.LANCZOS

def read(p):return json.loads(p.read_text())
@lru_cache(maxsize=32)
def font(size,bold=False):
 bundled=BUNDLED_FONTS/('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf')
 if bundled.is_file():return ImageFont.truetype(str(bundled),size)
 for directory in ['/usr/share/fonts/truetype/dejavu','/usr/share/fonts/truetype/liberation2','/usr/share/fonts/truetype/liberation']:
  name=('DejaVuSans'+('-Bold' if bold else '') if 'dejavu' in directory else 'LiberationSans-'+('Bold' if bold else 'Regular'))+'.ttf'
  path=Path(directory)/name
  if path.is_file():return ImageFont.truetype(str(path),size)
 raise RuntimeError('Presentation font missing; expected project asset: '+str(bundled))

def load(directory):
 r=read(directory/'result.json');meta=read(directory/'viewport_capture.json')
 if r['status']!='measured' or meta['status']!='encoded':raise ValueError('Incomplete capture: '+str(directory))
 with (directory/'viewport_frames.csv').open() as stream:rr=list(csv.DictReader(stream))
 if len(rr)!=meta['frames'] or not rr:raise ValueError('Frame count mismatch')
 for i,row in enumerate(rr):
  if int(row['frame'])!=i or not (directory/'viewport_frames'/f'{i:05d}.png').is_file():raise ValueError('Missing viewport frame')
 times=[float(row['world_time_s']) for row in rr]
 if any(y<=x for x,y in zip(times,times[1:])):raise ValueError('Capture timestamps must increase')
 return dict(directory=directory,result=r,meta=meta,rows=rr,times=times)

def compose(cases,time):
 im=Image.new('RGB',(1280,720),'white');d=ImageDraw.Draw(im)
 d.rectangle((0,0,1280,7),fill='#c41230')
 d.text((30,22),'Isaac Sim | Sudden obstacle: Safety OFF vs ON',font=font(29,True),fill='#172a45')
 d.text((30,67),'Actual Isaac RTX camera frames | ON = native v5 + recovery extension',font=font(17),fill='#42546c')
 for j,m in enumerate(['off','on']):
  case=cases[m];idx=max(0,bisect.bisect_right(case['times'],time)-1);row=case['rows'][idx];ended=time>case['times'][-1]+1e-8
  left=25+j*635;color='#2374ab' if m=='off' else '#c41230'
  d.text((left,103),'SAFETY OFF' if m=='off' else 'SAFETY ON + RECOVERY',font=font(22,True),fill=color)
  with Image.open(case['directory']/'viewport_frames'/f'{idx:05d}.png') as f:raw=f.convert('RGB')
  im.paste(raw.resize((600,338),RESAMPLE),(left,140));d.rectangle((left,140,left+600,478),outline='#cbd3df',width=1)
  cx,cy=float(row['screen_x_px']),float(row['screen_y_px'])
  # Display-only locator around the projected body; does not replace its pixels.
  px,py=left+cx*600/raw.width,140+cy*338/raw.height
  if left+12<px<left+588 and 152<py<466:
   for sx in (-1,1):
    for sy in (-1,1):
     xx,yy=px+sx*9,py+sy*9
     d.line((xx,yy,xx-sx*5,yy),fill=color,width=2)
     d.line((xx,yy,xx,yy-sy*5),fill=color,width=2)
  # The close-up is enlarged pixels of the SAME viewport frame, never scaled USD geometry.
  crop_w,crop_h=60,45;xx=max(0,min(raw.width-crop_w,round(cx-crop_w/2)));yy=max(0,min(raw.height-crop_h,round(cy-crop_h/2)))
  im.paste(raw.crop((xx,yy,xx+crop_w,yy+crop_h)).resize((180,135),RESAMPLE),(left,490))
  d.text((left,631),'Same-frame close-up',font=font(13),fill='#59677a')
  if ended and case['result']['collision']:state='ENVELOPE OVERLAP'
  elif row['phase']=='hold':state='GOAL REACHED / HOLD'
  elif m=='on':state=row['recovery_state']
  else:state='JERRY NAVIGATION'
  d.text((left+195,491),state,font=font(18,True),fill=color)
  delta=float(row['world_time_s'])-case['result']['popup']['appearance_requested_world_s']
  speed=math.hypot(float(row['true_vx']),float(row['true_vy']))
  gap=float(row['body_gap_m']) if row['body_gap_m'] else math.nan
  label=(f'{1000*gap:.2f} mm' if abs(gap)<.01 else f'{100*gap:.2f} cm') if math.isfinite(gap) else 'not present'
  d.text((left+195,524),f'Time since appearance: {delta:+.2f} s',font=font(16),fill='#273b56')
  d.text((left+195,553),f'True speed: {speed:.3f} m/s',font=font(16),fill='#273b56')
  d.text((left+195,582),f'Geometric body gap: {label}',font=font(16),fill='#273b56')
  if ended:d.text((left+195,615),'Record ended; final captured frame held',font=font(13),fill='#59677a')
 rate='1x simulation time'
 d.text((30,665),'0.8 m/s initial cruise | 0.29 m appearance gap | no random noise | '+rate,font=font(16),fill='#42546c')
 d.text((30,693),'Collision = 7 cm envelope overlap, not measured PhysX body contact. Red floor ring = scoring envelope.',font=font(14),fill='#59677a')
 return im

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);p.add_argument('--ffmpeg',type=Path,default=ROOT/'build/video_tools/ffmpeg');p.add_argument('--output',type=Path);args=p.parse_args()
 cases={m:load(args.directory/m) for m in ['off','on']}
 fps=cases['on']['meta']['fps'];assert fps==cases['off']['meta']['fps']
 start=min(c['times'][0] for c in cases.values());end=max(c['times'][-1] for c in cases.values());count=math.ceil((end-start)*fps)+1
 target=args.output or args.directory/'comparison_viewport.mp4'
 target.parent.mkdir(parents=True,exist_ok=True)
 cmd=[str(args.ffmpeg),'-y','-loglevel','error','-f','rawvideo','-pixel_format','rgb24','-video_size','1280x720','-framerate',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','fast','-crf','20','-pix_fmt','yuv420p','-threads','2','-movflags','+faststart',str(target)]
 proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
 try:
  for i in range(count):proc.stdin.write(compose(cases,min(start+i/fps,end)).tobytes())
  proc.stdin.close()
  if proc.wait(timeout=60):raise RuntimeError('Comparison encoder failed')
 except BaseException:proc.kill();proc.wait();raise
 t=cases['off']['result']['popup']['appearance_requested_world_s']+.6
 compose(cases,t).save(target.with_name(target.stem+'_preview.png'))
 subprocess.run([str(args.ffmpeg),'-v','error','-i',str(target),'-f','null','-'],check=True)
 report=dict(source='Actual Isaac RTX camera PNGs from the new closed-loop pair',replay=False,comparison_video=target.name,fps=fps,frames=count,
  duration_s=count/fps,sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
  timing='Frames selected using recorded world timestamps; OFF stops at overlap and its last captured frame is held without extrapolation.',
  image_scope='Main images are uncropped camera frames with display-only body locators. Close-ups enlarge pixels from the same frame. No body/box geometry is scaled.',
  collision_definition='7 cm geometric envelope overlap; not a PhysX contact-event measurement')
 manifest=target.with_name(target.stem+'_manifest.json') if args.output else args.directory/'video_manifest.json'
 manifest.write_text(json.dumps(report,indent=2)+'\n')
 print('ISAAC_VIEWPORT_VIDEO='+str(target),flush=True)
if __name__=='__main__':main()
