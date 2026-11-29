"""Read-only native-firmware identity check; no arming or parameter writes."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import cflib.crtp
from cflib.crazyflie import Crazyflie
from log_flight import connect,parameter_snapshot,DEFAULT_URI,REAL_DIR

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--uri',default=DEFAULT_URI)
    a=p.parse_args(argv);cf=None
    try:
        cflib.crtp.init_drivers();cf=Crazyflie(rw_cache=str(REAL_DIR/'cache'))
        connect(cf,a.uri);params=parameter_snapshot(cf)
        if params.get('wbsafety',{}).get('version')!='5':
            raise RuntimeError('Native Safety v5 required; flash build/jerry_native_pair/cf2.bin')
        print('NATIVE_PAIR_FIRMWARE_OK',json.dumps(params['wbsafety']))
        print('wedgebug.start:',params.get('wedgebug',{}).get('start'))
        print('Read only: no arming, reset, setpoints or parameter writes.')
        return 0
    except Exception as e:print(str(e),file=sys.stderr);return 1
    finally:
        if cf is not None:cf.close_link()

if __name__=='__main__':raise SystemExit(main())
