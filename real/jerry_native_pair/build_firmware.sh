#!/usr/bin/env bash
# Build only. Does not flash, connect, or arm the aircraft.
set -euo pipefail
entry=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
root=$(cd -- "$entry/../.." && pwd)
# A normal clone uses itself; an identical local firmware tree can reuse submodules.
base=${CF_FIRMWARE_BASE:-$root}
base=$(cd -- "$base" && pwd)
[[ -f "$base/tools/make/oot.mk" ]] || { echo 'Firmware base missing' >&2; exit 1; }
cmp "$entry/firmware/src/wedgebug.c" "$base/apps/wedgebug/src/wedgebug.c"
cmp "$entry/firmware/src/wedgebug.h" "$base/apps/wedgebug/src/wedgebug.h"
python3 - "$root" <<'PY'
import hashlib,shutil,sys
from pathlib import Path
root=Path(sys.argv[1]);binary=root/'build/jerry_native_pair/cf2.bin'
if binary.is_file():
    sha=hashlib.sha256(binary.read_bytes()).hexdigest()
    archive=binary.parent/'archive'/sha
    if not archive.exists():
        archive.mkdir(parents=True)
        shutil.copyfile(binary,archive/'cf2.bin')
        if (binary.parent/'manifest.json').exists():
            shutil.copyfile(binary.parent/'manifest.json',archive/'manifest.json')
        if (binary.parent/'source_snapshot').is_dir():
            shutil.copytree(binary.parent/'source_snapshot',archive/'source_snapshot')
PY
(cd "$entry/firmware" && make CRAZYFLIE_BASE="$base" -j"$(nproc)")
mkdir -p "$root/build/jerry_native_pair"
cp "$entry/firmware/build/cf2.bin" "$root/build/jerry_native_pair/cf2.bin"
python3 - "$root" "$base" <<'PY'
import hashlib,json,re,shutil,subprocess,sys
from pathlib import Path
root=Path(sys.argv[1]);base=Path(sys.argv[2]);binary=root/'build/jerry_native_pair/cf2.bin'
source=root/'real/jerry_native_pair/firmware'
files=[p for p in source.rglob('*') if p.is_file() and 'build' not in p.relative_to(source).parts]
snapshot=binary.parent/'source_snapshot'
if snapshot.exists():shutil.rmtree(snapshot)
snapshot.mkdir()
for p in files:
    target=snapshot/p.relative_to(source);target.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(p,target)
result=dict(baseline='0d2f13821e44772fd0aaf60954062a17d19f2cae',
    native_safety_version=int(re.search(r'pairVersion=(\d+)',(source/'src/wedgebug_app.c').read_text())[1]),
    binary=str(binary),binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
    firmware_base=str(base),firmware_base_commit=subprocess.check_output(
        ['git','-C',str(base),'rev-parse','HEAD'],text=True).strip(),
    compiled=True,hardware_flight_validated=False,
    original_navigator_byte_identical=True,off_dSweep_m=.3,height_m=.3,speed_m_s=.1,
    source_sha256={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
(binary.parent/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
PY
sha256sum "$root/build/jerry_native_pair/cf2.bin"
echo "Firmware: $root/build/jerry_native_pair/cf2.bin"
