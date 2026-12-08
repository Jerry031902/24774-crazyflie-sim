"""Compile the hardware WedgeBug core AND unchanged v5 arbiter for simulation.

The firmware navStep, range conversion, yaw history and pair_app.inc are reused,
not reimplemented in Python. RTOS time is represented as integer milliseconds.
This adapter covers NAVIGATE only; it is not the hardware supervisor or takeoff.
One active navigator per process (the original app has static state).
"""
import ctypes
import hashlib
import json
from pathlib import Path
import platform
import re
import subprocess

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT/'real/jerry_native_pair/firmware/src'


def function(source, name):
    """Extract one complete C function; no edits to the function body."""
    match = re.search(r'^static [^\n]*\b'+re.escape(name)+r'\([^\n]*\)\s*\{', source, re.M)
    if not match:
        raise ValueError('Missing firmware function '+name)
    start, opening = match.start(), source.index('{', match.start())
    depth = 1
    # These selected functions have no braces in their strings/comments.
    for i in range(opening+1, len(source)):
        depth += (source[i] == '{') - (source[i] == '}')
        if depth == 0:
            return source[start:i+1]
    raise ValueError('Unterminated firmware function '+name)


def generated_source(directory=FIRMWARE):
    app = (directory/'wedgebug_app.c').read_text()
    types = app[app.index('typedef struct {\n  float ex,'):app.index('static const rangeDirection_t NAV_DIRS')]
    helpers = '\n'.join(function(app, name) for name in ('msSince', 'toMeters', 'yawPush', 'yawAt'))
    nav_step = function(app, 'navStep').replace('static void navStep(', 'static void firmwareNavStep(', 1)
    return '''#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "wedgebug.h"
#include "front_safety.h"
typedef uint32_t TickType_t;
#define T2M(x) (x)
#define M2T(x) (x)
#define DEBUG_PRINT(...) ((void)0)
#define RANGER_INVALID_MM 32767
#define YAW_HISTORY 64
''' + types + '''
static wedgebug_t nav;
static ranger_t rg;
static struct { uint32_t tick[YAW_HISTORY]; float yaw[YAW_HISTORY]; int head,count; } yawHistory;
static struct { float height; } frame;
static uint32_t navStartTick;
static uint8_t tsRanges=1,hits,reached,unreachable;
static float latency=.1f;
static uint8_t pairEnable,pairFreeze,pairActive,pairFreezeActive,pairState,pairReason;
static uint16_t pairInterventions,pairResumes;
static float pairMinGap,pairAge,pairFrontRange,pairStopDistance;
static int landingReason;
static wedgebugOutput_t nominal;
static void sendHover(float x,float y,float z,float yaw) { (void)x;(void)y;(void)z;(void)yaw; }
static void beginLand(int reason,const navEstimate_t *e,TickType_t now) { (void)e;(void)now;landingReason=reason; }
''' + helpers + '\n' + nav_step + '''
static void navStep(const navEstimate_t *e,TickType_t now,wedgebugOutput_t *out) {
  firmwareNavStep(e,now,out); nominal=*out;
}
#include "pair_app.inc"
void alignmentInit(int enabled,int freeze,float speed,float follow,float sweep,
                   float startX,float startY,float goalX,float goalY) {
  wedgebugParams_t p;wedgebugDefaultParams(&p);
  p.vCruise=speed;p.vFollow=follow;p.dSweep=sweep;
  wedgebugInit(&nav,&p,startX,startY);wedgebugAddTarget(&nav,goalX,goalY);
  memset(&rg,0,sizeof(rg));memset(&yawHistory,0,sizeof(yawHistory));
  for(int i=0;i<4;i++)rg.r[i]=NAN;
  memset(&nominal,0,sizeof(nominal));navStartTick=0;landingReason=0;
  hits=reached=unreachable=0;frame.height=.3f;
  pairEnable=enabled;pairFreeze=freeze;nativePairReset();
}
void alignmentStep(uint32_t now,const float *estimate,const float *rawMm,
                   uint32_t seq,uint32_t delivery,int direct,float *result) {
  navEstimate_t e={0};e.x=estimate[0];e.y=estimate[1];e.vx=estimate[2];e.vy=estimate[3];e.yaw=estimate[4];
  yawPush(now,e.yaw);rg.seq=seq;rg.tick=delivery;
  for(int i=0;i<4;i++)rg.r[i]=toMeters(rawMm[i]);
  wedgebugOutput_t out={0};memset(&nominal,0,sizeof(nominal));
  if(!landingReason) {
    if(direct)navStep(&e,now,&out);else nativePairNav(&e,now,&out);
  }
  result[0]=out.vxBody;result[1]=out.vyBody;result[2]=out.yawRate;
  result[3]=nominal.vxBody;result[4]=nominal.vyBody;result[5]=nominal.yawRate;
  result[6]=nav.mode;result[7]=nav.phase;result[8]=pairState;result[9]=pairReason;
  result[10]=pairInterventions;result[11]=pairResumes;result[12]=pairAge;
  result[13]=pairFrontRange;result[14]=pairStopDistance;result[15]=landingReason;
  result[16]=reached;result[17]=unreachable;result[18]=nav.sweepCount;
}
/* Read-only diagnostics. Never change the navigator, arbiter or controller. */
void alignmentDiagnostics(float *out) {
  float nearest=INFINITY,delta=NAN;
  for(int i=0;i<nav.sweepSpotCount;i++) {
    float dx=nav.lastPos[0]-nav.sweepSpots[i][0],dy=nav.lastPos[1]-nav.sweepSpots[i][1];
    float distance=sqrtf(dx*dx+dy*dy);
    if(distance<nearest){nearest=distance;delta=nav.epTravel-nav.sweepSpots[i][2];}
  }
  out[0]=nav.epTravel;out[1]=nav.sweepSpotCount;out[2]=nav.sweepStage;
  out[3]=nearest;out[4]=delta;out[5]=nav.subgoal[0];out[6]=nav.subgoal[1];
  out[7]=nav.execDir;out[8]=nav.travelDir;out[9]=nav.hand;out[10]=nav.following;
  out[11]=nav.travel;out[12]=nav.winding;out[13]=nav.lastSweep.x;out[14]=nav.lastSweep.y;
  out[15]=nav.lastSweep.center;out[16]=nav.lastSweep.side;
  out[17]=nav.lastSweep.seenLeft;out[18]=nav.lastSweep.seenRight;
  out[19]=nav.lastSweep.edgeLeftX;out[20]=nav.lastSweep.edgeLeftY;
  out[21]=nav.lastSweep.edgeRightX;out[22]=nav.lastSweep.edgeRightY;
  out[23]=nav.lastSweep.passX;out[24]=nav.lastSweep.passY;
}
void alignmentRequestScan(float x,float y,float yaw,float t) {
  wedgebugResume(&nav,x,y,yaw,t);
}
'''


def build(output=None):
    output = Path(output or ROOT/'build/hardware_alignment/native_v5')
    output.mkdir(parents=True, exist_ok=True)
    paths = [FIRMWARE/name for name in ('wedgebug.c', 'wedgebug.h', 'front_safety.c', 'front_safety.h',
                                       'pair_app.inc', 'wedgebug_app.c')]
    hashes = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    source = generated_source()
    toolchain = dict(machine=platform.machine(), libc=platform.libc_ver(),
                     compiler=subprocess.check_output(['cc','--version'],text=True).splitlines()[0])
    fingerprint = hashlib.sha256((source+json.dumps(dict(sources=hashes,toolchain=toolchain), sort_keys=True)).encode()).hexdigest()
    target = output/('native_v5_'+fingerprint[:16]+'.so')
    cfile = output/('native_v5_'+fingerprint[:16]+'.c')
    if not target.exists():
        cfile.write_text(source)
        subprocess.run(['cc', '-shared', '-fPIC', '-std=c11', '-O2', '-Wall', '-Wextra',
                        '-Wno-unused-variable', '-I', str(FIRMWARE), str(cfile),
                        str(FIRMWARE/'wedgebug.c'), str(FIRMWARE/'front_safety.c'), '-lm', '-o', str(target)], check=True)
    manifest = dict(fingerprint=fingerprint, firmware_sha256=hashes,toolchain=toolchain,
                    extracted_functions=['msSince', 'toMeters', 'yawPush', 'yawAt', 'navStep'],
                    arbiter='unchanged #include pair_app.inc', library_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),
                    scope='NAVIGATE adapter only. No RTOS, radio, hardware supervisor, takeoff or landing dynamics.')
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return target, manifest


class NativeV5:
    fields = ('vx_cmd','vy_cmd','yaw_rate_cmd','vx_nominal','vy_nominal','yaw_rate_nominal',
              'nav_mode','nav_phase','safety_state','safety_reason','interventions','resumes',
              'ranger_age_s','front_m','required_distance_m','landing_reason','targets_reached',
              'targets_unreachable','sweeps')
    diagnostic_fields=('nav_episode_travel_m','nav_sweep_spot_count','nav_sweep_stage',
        'nav_nearest_scan_distance_m','nav_travel_since_nearest_scan_m','nav_subgoal_x','nav_subgoal_y',
        'nav_exec_dir','nav_travel_dir','nav_hand','nav_following','nav_follow_travel_m','nav_winding_rad',
        'nav_last_scan_x','nav_last_scan_y','nav_last_scan_center_rad','nav_last_scan_side',
        'nav_last_scan_seen_left','nav_last_scan_seen_right','nav_last_scan_edge_left_x','nav_last_scan_edge_left_y',
        'nav_last_scan_edge_right_x','nav_last_scan_edge_right_y','nav_last_scan_pass_x','nav_last_scan_pass_y')

    def __init__(self, enabled, speed=.1, follow=.1, sweep=.3, start=(0.,0.), goal=(3.,0.), freeze=False):
        path, self.manifest = build()
        self.lib = ctypes.CDLL(str(path))
        self.lib.alignmentInit.argtypes = [ctypes.c_int]*2+[ctypes.c_float]*7
        self.lib.alignmentInit.restype = None
        pointer = ctypes.POINTER(ctypes.c_float)
        self.lib.alignmentStep.argtypes = [ctypes.c_uint32,pointer,pointer,ctypes.c_uint32,ctypes.c_uint32,
                                          ctypes.c_int,pointer]
        self.lib.alignmentStep.restype = None
        self.lib.alignmentDiagnostics.argtypes = [pointer]
        self.lib.alignmentDiagnostics.restype = None
        self.lib.alignmentRequestScan.argtypes = [ctypes.c_float]*4
        self.lib.alignmentRequestScan.restype = None
        self.lib.alignmentInit(int(enabled),int(freeze),speed,follow,sweep,*start,*goal)

    def step(self, time_s, estimate, raw_mm, sequence, delivery_time_s, direct=False):
        if len(estimate) != 5 or len(raw_mm) != 4:
            raise ValueError('Expected [x,y,vx,vy,yaw_rad] and [front,left,back,right] raw mm')
        est = (ctypes.c_float*5)(*estimate)
        raw = (ctypes.c_float*4)(*raw_mm)
        out = (ctypes.c_float*len(self.fields))()
        self.lib.alignmentStep(round(time_s*1000),est,raw,int(sequence),round(delivery_time_s*1000),int(direct),out)
        return dict(zip(self.fields, map(float,out)))

    def diagnostics(self):
        output=(ctypes.c_float*len(self.diagnostic_fields))()
        self.lib.alignmentDiagnostics(output)
        return dict(zip(self.diagnostic_fields,map(float,output)))

    def request_scan(self,x,y,yaw,t):
        self.lib.alignmentRequestScan(float(x),float(y),float(yaw),float(t))


if __name__ == '__main__':
    target, manifest = build()
    print(json.dumps(dict(library=str(target), **manifest), indent=2))
