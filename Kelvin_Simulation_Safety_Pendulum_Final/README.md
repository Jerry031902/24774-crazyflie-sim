# Kelvin final simulation code -- MATLAB + Isaac Sim

This is the trimmed local submission package. **Both MATLAB and Isaac Sim
source code are included.** No GitHub upload is required or performed.
Current experiment entry points and required shared code are retained; older
standalone simulations/campaigns are removed. Stock C controller/navigation
source is included only as a simulation dependency, not a new flight version.

## Retained experiments

| Experiment | MATLAB | Isaac Sim / Python |
| --- | --- | --- |
| Base navigation / popup | `main`, `demo_popup` | `sim/hardware_alignment/run_isaac.sh`, `run_popup_isaac.sh` |
| Braking response / native-v5 alignment | `demo_native_pendulum_alignment` | `run_isaac.sh braking-ekf-noiseoff` |
| Rule vs scalar/vector CBF | `final_project_campaign` | retained CPU/Isaac CBF comparison entry points |
| Coupled payload and popup boundary | `demo_native_pendulum_boundary` | `sim/hardware_alignment/loaded_isaac/`, `run_loaded_overnight.sh` |
| Speed/cable-length Safety | `demo_payload_length_safety` | `sim/hardware_alignment/run_payload_length_isaac.sh` |

Names without a path in the Python column are under
`sim/hardware_alignment/`. The optional popup recovery variant remains at
`run_popup_recovery_isaac.sh`. Recordings use actual captured Isaac frames.

Version scope: frozen v5, simulation retreat/rescan recovery and the new
cable-length guard are separate features. The original successful payload
popup movie uses v5 + simulation recovery. Completed new length-guard PhysX
testing is the fixed-box suite, not new-guard popup hardware validation.
Payload simulation uses truth state feedback and does not model Flow deck
occlusion. No active swing-angle feedback or hardware payload validation is
claimed. CBF is a comparison, not the final aircraft controller.

## Setup and checks

From this folder on Linux:

```bash
bash prepare_submission.sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-submission.txt
.venv/bin/python verify_submission.py
PYTHONPATH="$PWD:$PWD/sim:$PWD/sim/tests" .venv/bin/python -m unittest \
 sim.hardware_alignment.loaded_isaac.test_offline \
 sim.hardware_alignment.test_payload_length_safety \
 sim.hardware_alignment.test_recovery \
 sim.hardware_alignment.test_popup_pair -q
```

For stock-EKF/cffirmware simulations, build the Python binding for the Python
ABI that will run it. A C compiler, SWIG and setuptools are required:

```bash
bash build_sim_bindings.sh
# For the external Isaac runtime instead:
SIM_PYTHON=/isaac-sim/python.sh bash build_sim_bindings.sh
```

The loaded native PID tests compile independently of cffirmware. Shared files
such as `pendulum_params.m`, `build_pendulum_pid.m`, constant-thrust/altitude
controller classes and sensor helpers remain because the retained native
model/Isaac runtime imports them. They are not extra standalone experiments.

In MATLAB, enter `matlab-trajectory-sim/`, run `setup_paths`, configure a C
compiler with `mex -setup C`, then select an entry point from the table.
`final_project_campaign(new_output_folder, 'B')` is the retained comparison
campaign; it uses isolated output folders and does not launch the aircraft.

Isaac Sim 5.1, NVIDIA GPU/assets, MATLAB and ffmpeg are external runtimes.
The source ZIP does not bundle these installations. Original container scripts
expect this folder mounted as `/workspace` and Isaac at `/isaac-sim`.
Use new output folders; do not overwrite the supplied calibration inputs.

## Removed material and provenance

Removed: legacy standalone pendulum model/runner; old active-braking, drift,
healthy-sensing and arena demos; early CBF research campaign; unused Python
smoke tests/diagnostics; aircraft operation utilities; old result reports and
full-aircraft development tools. Exact paths are in `PRUNING_MANIFEST.json`.
Common model/controller routines and current comparison tests remain.

The author's original source and earlier full archive are unchanged. The
simulation source is Kelvin's contribution; team WedgeBug, stock Crazyflie
EKF/PID and CMSIS code retain upstream authorship and licenses.
The actual tested hardware revision is submitted separately.
