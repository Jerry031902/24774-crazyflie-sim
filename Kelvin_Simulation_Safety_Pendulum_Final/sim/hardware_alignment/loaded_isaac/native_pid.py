"""Portable numeric adapter to the exact MATLAB-tested C PID bridge.

Only an initial equilibrium integral state is set. Gains/mixer/actuator limits
and all original firmware sources are unchanged. One active PID per process.
"""
import ctypes,hashlib,json,subprocess,platform
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
SOURCES=['src/modules/src/controller/controller_pid.c','src/modules/src/controller/attitude_pid_controller.c','src/modules/src/power_distribution_quadrotor.c','src/utils/src/pid.c','src/utils/src/filter.c','src/utils/src/num.c']
INCLUDES=['src/modules/interface','src/modules/interface/controller','src/hal/interface','src/utils/interface','src/utils/interface/lighthouse','src/config','src/drivers/interface','src/platform/interface','vendor/CMSIS/CMSIS/DSP/Include','vendor/CMSIS/CMSIS/Core/Include','src/modules/src/controller']
def build():
 shim=Path(__file__).with_name('pid_shim');original=ROOT/'matlab-trajectory-sim/src/pendulum/native/pendulum_pid_mex.c';config=ROOT/'build/include/generated/autoconf.h'
 text=config.read_text()
 for flag in ('CONFIG_CRAZYFLIE_21_PLUS','CONFIG_ENABLE_THRUST_BAT_COMPENSATED'):
  if f'#define {flag} 1' not in text:raise RuntimeError('47-17 configuration required: '+flag)
 files=[Path(__file__),shim/'api.c',shim/'mex.h',original,config,ROOT/'src/modules/src/controller/position_controller_pid.c']+[ROOT/p for p in SOURCES]+[ROOT/'src/platform/interface/platform_defaults_cf2.h',ROOT/'src/platform/interface/platform_defaults.h']
 hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
 toolchain=dict(machine=platform.machine(),libc=platform.libc_ver(),compiler=subprocess.check_output(['cc','--version'],text=True).splitlines()[0])
 fingerprint=hashlib.sha256(json.dumps(dict(sources=hashes,toolchain=toolchain),sort_keys=True).encode()).hexdigest()
 folder=ROOT/'build/loaded_isaac_pid'/fingerprint[:16];folder.mkdir(parents=True,exist_ok=True);(folder/'autoconf.h').write_text(text);target=folder/'pid.so'
 if not target.exists():
  cmd=['cc','-shared','-fPIC','-std=gnu11','-O3','-fno-strict-aliasing','-Wno-address-of-packed-member','-DUNIT_TEST_MODE','-I'+str(shim),'-I'+str(original.parent),'-I'+str(folder)]
  cmd+=['-I'+str(ROOT/p) for p in INCLUDES];cmd+=[str(shim/'api.c')]+[str(ROOT/p) for p in SOURCES]+['-lm','-o',str(target)]
  subprocess.run(cmd,check=True)
 manifest=dict(fingerprint=fingerprint,sources=hashes,toolchain=toolchain,library_sha256=hashlib.sha256(target.read_bytes()).hexdigest(),profile='original C PID/mixer, MATLAB-tested bridge, 47-17, initial hover-integral trim only')
 (folder/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');return target,manifest
class LoadedPID:
 def __init__(self):
  p,self.manifest=build();self.lib=ctypes.CDLL(str(p));P=ctypes.POINTER(ctypes.c_double)
  self.lib.lp_reset.argtypes=[];self.lib.lp_trim.argtypes=[P,P,ctypes.c_double];self.lib.lp_step.argtypes=[P,P,P];self.lib.lp_error.restype=ctypes.c_char_p;self.reset()
 def check(self,code):
  if code:raise RuntimeError(self.lib.lp_error().decode())
 def reset(self):self.check(self.lib.lp_reset())
 def trim(self,state,target,force):
  s=np.ascontiguousarray(state,dtype=np.float64);t=np.ascontiguousarray(target,dtype=np.float64);assert s.shape==(13,) and t.shape==(5,)
  self.check(self.lib.lp_trim(s.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),t.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),force))
 def step(self,state,target):
  s=np.ascontiguousarray(state,dtype=np.float64);t=np.ascontiguousarray(target,dtype=np.float64);out=np.empty(10);assert s.shape==(13,) and t.shape==(5,)
  P=ctypes.POINTER(ctypes.c_double);self.check(self.lib.lp_step(s.ctypes.data_as(P),t.ctypes.data_as(P),out.ctypes.data_as(P)))
  if not np.isfinite(out).all():raise RuntimeError('Nonfinite original PID output')
  return out
if __name__=='__main__':
 p,m=build();print('LOADED_C_PID_READY='+str(p),flush=True)
