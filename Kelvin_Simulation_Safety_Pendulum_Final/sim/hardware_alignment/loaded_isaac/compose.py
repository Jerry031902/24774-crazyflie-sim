"""4K split-screen composition from actual captured RTX PNGs only."""
import bisect,csv,json,math,subprocess,hashlib,shutil
from pathlib import Path
from PIL import Image,ImageDraw
from sim.hardware_alignment.compose_viewport_pair import font

def compose_pair(folder,ffmpeg,keep_frames=False):
 folder=Path(folder);cases={}
 for mode in ('off','on'):
  p=folder/mode;r=json.loads((p/'result.json').read_text());meta=json.loads((p/'capture.json').read_text());rows=list(csv.DictReader((p/'frames.csv').open()))
  if meta['status']!='encoded' or not rows:raise RuntimeError('Incomplete camera capture: '+str(p))
  cases[mode]=dict(path=p,result=r,rows=rows,times=[float(x['t']) for x in rows]);fps=meta['fps']
 start=min(c['times'][0] for c in cases.values());end=max(c['times'][-1] for c in cases.values());n=math.ceil((end-start)*fps)+1
 movie=folder/'comparison_4k.mp4';cmd=[str(ffmpeg),'-y','-v','error','-f','rawvideo','-pixel_format','rgb24','-video_size','3840x2160','-framerate',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','fast','-crf','18','-pix_fmt','yuv420p','-threads','4','-movflags','+faststart',str(movie)]
 proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
 def frame(t):
  im=Image.new('RGB',(3840,2160),'white');d=ImageDraw.Draw(im);d.rectangle((0,0,3840,16),fill='#c41230')
  d.text((60,40),'Crazyflie + suspended payload | Safety OFF vs ON',font=font(70,True),fill='#172a45')
  d.text((60,135),'Actual Isaac RTX cameras | native C PID / v5 + simulation recovery | tracking close-up + overview',font=font(36),fill='#42546c')
  for j,mode in enumerate(('off','on')):
   c=cases[mode];i=max(0,bisect.bisect_right(c['times'],t)-1);row=c['rows'][i];left=35+j*1920;color='#2466a6' if mode=='off' else '#c51c39';held=t>c['times'][-1]+1e-8
   d.text((left,215),'SAFETY '+mode.upper(),font=font(54,True),fill=color)
   with Image.open(c['path']/'close_frames'/f'{i:05d}.png') as f:im.paste(f.convert('RGB').resize((1850,1040),Image.Resampling.LANCZOS),(left,295))
   with Image.open(c['path']/'overview_frames'/f'{i:05d}.png') as f:im.paste(f.convert('RGB').resize((1138,640),Image.Resampling.LANCZOS),(left,1380))
   state=(c['result']['outcome'] if held or i==len(c['rows'])-1 else row['recovery_state'])
   if (held or i==len(c['rows'])-1) and c['result'].get('collision'):state=c['result'].get('collision_component','')+' contact'
   labels=[('State: '+state.replace('_',' ').upper(),True),
    (f'Navigation time: {float(row["t"]):.2f} s',False),
    (f'After appearance: {float(row["t"])-3.02:+.2f} s',False),
    (f'Body speed: {math.hypot(float(row["vx"]),float(row["vy"])):.3f} m/s',False),
    (f'Swing angle: {float(row["swing_deg"]):.1f} deg',False),
    (f'Load / box gap: {100*float(row["load_box_gap_m"]):.2f} cm' if math.isfinite(float(row['load_box_gap_m'])) else 'Box not present',False)]
   for k,(label,bold) in enumerate(labels):d.text((left+1170,1400+k*82),label,font=font(35 if k==0 else 37,bold),fill=color if k==0 else '#273b56')
   if held:d.text((left+1170,1935),'Final actual frame held',font=font(32),fill='#59677a')
  p=cases['on']['result']['protocol'];d.text((60,2060),f'{p["speed_m_s"]:.2f} m/s | cable 0.20 m | payload 5 g | body height 0.30 m | initial body gap {100*p["gap_requested_m"]:.1f} cm',font=font(38),fill='#42546c')
  d.text((60,2120),'Two coupled PhysX bodies + distance joint. Physical contact reports and geometric envelopes are logged separately.',font=font(32),fill='#59677a')
  return im
 try:
  for i in range(n):
   im=frame(min(start+i/fps,end));proc.stdin.write(im.tobytes())
   if i==round(3.7*fps):im.save(folder/'preview_4k.png')
  proc.stdin.close()
  if proc.wait(timeout=180):raise RuntimeError('4K comparison encoding failed')
 except BaseException:proc.kill();proc.wait();raise
 subprocess.run([str(ffmpeg),'-y','-v','error','-i',str(movie),'-vf','scale=1920:1080','-c:v','libx264','-crf','19','-preset','fast','-threads','4','-pix_fmt','yuv420p','-movflags','+faststart',str(folder/'comparison_1080p.mp4')],check=True)
 subprocess.run([str(ffmpeg),'-v','error','-i',str(movie),'-f','null','-'],check=True)
 metadata=dict(actual_rtx=True,replayed_trajectory=False,resolution=[3840,2160],frames=n,fps=fps,sha256=hashlib.sha256(movie.read_bytes()).hexdigest(),timing='1x timestamps, terminal captured frame held after case end',physics_geometry_scaled=False,raw_png_retained=keep_frames)
 (folder/'video_manifest.json').write_text(json.dumps(metadata,indent=2)+'\n')
 if not keep_frames:
  for c in cases.values():
   for name in ('close_frames','overview_frames'):shutil.rmtree(c['path']/name)
 return metadata

if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('--ffmpeg',type=Path,required=True);p.add_argument('--keep-frames',action='store_true');a=p.parse_args();compose_pair(a.folder,a.ffmpeg,a.keep_frames)
