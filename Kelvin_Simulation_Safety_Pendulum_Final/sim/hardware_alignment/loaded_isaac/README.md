# Coupled payload: overnight Isaac transfer and large camera recordings

This is simulation-only code. The first December 7 run stopped at renderer
teardown after successful coupled hover; those images were recovered. The
resumed `build/loaded_isaac_overnight/run-20261207T131347Z` completed braking,
five OFF/ON pairs and two actual RTX recordings: 51/52 cm gaps had OFF payload
contact and ON arrival; 49/50 cm defeated both; 53 cm let both arrive. These
movies use original v5 + simulation recovery, not the new length-aware guard.
The unattended job performs
its own physics/render checks and retains failures instead of claiming success.
No drone, radio, firmware flashing, PID gain change or hardware-v5 edit occurs.

## Start from the host

```bash
cd /home/kelvin/Projects/24774-crazyflie-sim
bash sim/hardware_alignment/start_loaded_overnight.sh
```

The launcher starts `cf_sim_dev`, creates a unique directory under
`build/loaded_isaac_overnight`, and starts a detached container job. Closing the
terminal does not stop it; suspending/powering off the computer or stopping
Docker does. The job records its output directory in `LATEST`.
When available, the host launcher also requests a desktop sleep/idle inhibitor
until completion (at most eight hours). Check `awake.log` if the desktop refuses
that request; keep the machine powered and awake in either case.

Next morning:

```bash
bash sim/hardware_alignment/start_loaded_overnight.sh status
```

`REPORT_EN.md`, `summary.json`, `overnight.log` and `COMPLETE` describe the actual
outcome. If the launcher fails before Python, `LAUNCH_FAILED` and the log remain.
`COMPLETE` means the workflow ended; check the report for success or failure.

Resume a saved run only while its physics/control sources are unchanged:

```bash
bash sim/hardware_alignment/start_loaded_overnight.sh resume RUN_NAME
```

This creates a new run directory, checks the saved hover physics/control source
hashes and movie hashes, and copies that validated hover into the new run. It
continues with both braking checks, screening and final recordings. Original
failed run summaries/logs and the pre-repair result are preserved. No control or
physics settings are changed. Camera encoding now precedes resource cleanup;
teardown warnings cannot discard an already verified recording. The new
optional length parameter changed source hashes, so the earlier completed
hover cannot be reused with current source code. Missing frames
or encoding/decoding failures still fail the render gate.

## Fixed order and reasons

1. Verify the original native C PID against 256 MATLAB-produced reference calls,
   compile native v5, and check fonts/encoder. The same audited MATLAB C bridge
   is called through a small numeric compatibility adapter, not rewritten PID.
   Compiled libraries are isolated by source/toolchain fingerprint.
2. Two-second loaded hover with real RTX camera capture. Require stable height,
   quiet motion, no collision and a maximum rope error below 2 mm; this rejects
   unsupported/broken joint setups before expensive recordings.
3. Empty loaded braking at 0.5 and 1.0 m/s. Keep original PID/motor limits and
   require a completed observation with final horizontal speed below 0.05 m/s,
   positive floor clearance and valid constraint/height. These are declared
   numerical usability checks, not hardware operating limits.
4. Screen the same world event at initial gaps **51, 50, 52, 49, 53 cm**, OFF/ON
   for each. Start already cruising at 1 m/s, 0.30 m height, 20 cm cable, 5 g
   load. Box appears at navigation time 3.02 s. Geometry is fixed before either
   mode; no per-mode appearance trigger. Truth feedback matches the MATLAB
   comparison; stock EKF/noise/wind are not added in this first transfer.
5. Record up to two valid collision/arrival contrasts, ranked by ON minimum
   component clearance. If none exists, record 51 cm as an explicitly labeled
   diagnostic. A failed recording or permanent HOLD never counts as success.
6. Compose actual captured frames into 3840x2160 and 1920x1080 videos. Save
   original tracking-camera movies, overview movies, raw telemetry, contact
   reports, source fingerprints and individual case results.

The whole job is capped at 7.5 hours. A hung child process group is terminated
without affecting unrelated processes. Each case has its own bounded log and
output folder. `RUN.lock` prevents duplicate launches of this job.

## Physical/control implementation

- 30 g rigid Crazyflie body with the same diagonal inertia and 47-17 point-force
  actuators. 5 g dynamic spherical payload, radius 1 cm, independent inertia.
- Massless **unilateral maximum-distance D6 constraint**, high limit 0.20 m,
  attached 1.5 cm below body COM. All rotations/translations are free apart
  from the spherical distance upper bound. The constraint can pull but does
  not force a compressed cable to push. No kinematic payload/trajectory replay.
- CPU PhysX, 1 ms stepping, position solver 32 / velocity solver 8. Damping is
  explicitly zero to match the nominal MATLAB model. Initial hover integral
  state is trimmed for 35 g total weight; controller gains are unchanged.
- Native C WedgeBug/v5, existing retreat recovery, 50 Hz navigation and original
  1 kHz/100 Hz/500 Hz PID scheduling. Ranger cones/floor returns, 10 Hz sampling
  and 100 ms delivery remain active. Payload is excluded from its own Ranger
  queries as in the MATLAB model; it still has physical contacts.
- Start with the common translating-equilibrium initial condition used by the
  selected MATLAB case. This is not a takeoff or acceleration-from-hover test.
  End at first goal-region arrival; terminal position-hold transition excluded.
- Physical contact reports with nonzero impulse and signed geometric scoring
  are separate fields. The cable is rendered at its actual endpoint positions;
  a conservative capsule scores cable intersection, but the massless constraint
  itself has no rope-surface collider. Slack/constraint error is recorded.
- Prefix state/target/wrench arrays are compared at 1 kHz before appearance,
  with a declared 1e-5 SI numerical tolerance, plus zero early interventions.
  Render capture checks that it does not advance the physics step counter.

## Video clarity and files

Each mode has an actual **1920x1080 tracking close-up** and **1280x720 overview**.
The close camera frames about a meter around the aircraft/load, rather than
shrinking the entire 6 m mission into a small panel. Payload size/colliders are
not enlarged. The 4K comparison has two large close-up panels, overview panels
and English time/speed/swing/clearance labels. After OFF ends, its final actual
frame is visibly labeled as held; motion is not fabricated.

For each recorded pair:

- `recordings/gap_XXXXmm/comparison_4k.mp4`
- `recordings/gap_XXXXmm/comparison_1080p.mp4`
- `recordings/gap_XXXXmm/preview_4k.png`
- `off/close_1920x1080.mp4`, `on/close_1920x1080.mp4`
- `off/overview.mp4`, `on/overview.mp4`
- `trace.csv`, `frames.csv`, `result.json`, `comparison.json`

Raw PNGs are removed only after successful composition/encoding to bound disk
usage; individual high-quality raw camera movies and telemetry remain. To retain
all PNGs, set `KEEP_LOADED_PNG=1` inside the container launcher environment, with
sufficient disk space. A failed composition retains its PNGs for inspection.

## References and remaining scope

The D6 distance-high constraint is described in NVIDIA's [Omni Physics 107.3
joint guide](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/dev_guide/rigid_bodies_articulations/joints.html#distance-limit).
Contact callbacks follow NVIDIA's [contact report documentation](https://docs.omniverse.nvidia.com/dev-guide/latest/programmer_ref/physics/rb_physics.html).

The MATLAB-selected 51 cm / 1 m/s case is a transfer candidate. PhysX constraint
and contact details may move the boundary. The five fixed gaps are all reported;
recording a movie does not establish the desired contrast. The completed old-v5
results are recorded above, including failed neighboring gaps.

## New length-aware guard (fixed-box PhysX transfer completed)

`payload_length_safety.py` matches the final MATLAB rule to 1e-12, using
`output/payload_length_final_20261207/CALIBRATION.json`. It encloses the whole
payload reach, allocates the existing reserve once, and keeps the old v5 rule
as a lower bound. At 10/20 cm it equals v5; at 25 cm it adds 2 cm of range and
scan clearance. Original C/PID and 0.30 m nav sweep stay unchanged.

```bash
sudo docker start cf_sim_dev
sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_payload_length_isaac.sh
```

The actual run `build/payload_length_isaac/run-V8QBjf` passed all three
hover/render and braking checks, and all nine fixed-box missions arrived without
collision. At 10/20 cm the entire new-guard histories match v5; at 25 cm an
additional length-rule stop occurs at 12.80 s, 0.10 s before the later native
stop. Same-state range 0.515 m is above v5 demand 0.50331 m but below the new
0.52331 m demand. New time 43.32 s vs v5 42.66 s; minimum load/box clearance
24.55 vs 24.30 cm. This verifies the implementation's response, not superiority:
OFF also completes all fixed-box cases. New length-aware pop-up tests remain
unexecuted. Full review: `output/payload_length_isaac_review_20261207/REPORT_EN.md`.

The suite checks actual hover/render and braking per length, then compares
OFF/v5/new-guard on the same fixed box. Results go to `build/payload_length_isaac`.
Final MATLAB report, nominal
identification limits and unsuccessful development stages are documented in
`output/payload_length_final_20261207/REPORT_EN.md`.
