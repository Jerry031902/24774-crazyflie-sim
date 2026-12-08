# Hardware alignment before popup, wind and suspended-load comparisons

Development date: 6 December 2026 (America/New_York).
All tools in this directory are offline analysis or simulation. No radio,
flashing, arming or aircraft commands are present.

## Purpose and current status

1. Recompute the nine real unloaded stops, retaining failed settling trials.
2. Identify an empirical **EKF-estimated closed-loop reference**, keeping three
   flights separate from the six used for fitting.
3. Use the actual hardware WedgeBug/v5 NAVIGATE code in simulation.
4. Measure the unchanged Isaac baseline before deciding which physical or
   estimator parameters need adjustment.

The real-data reference and native adapter have been exercised offline.
The first three Isaac truth-feedback cases completed in
`build/hardware_alignment_isaac/braking-truth-eXSdmx`. The reviewed comparison
is in `output/hardware_alignment_20261206/braking_truth_review/REVIEW.md`.
All three recordings completed; their discrepancy does not establish plant
calibration. The stock-EKF/noise batch also completed in
`build/hardware_alignment_isaac/braking-ekf-bQUtr9`; the combined review is in
`output/hardware_alignment_20261206/feedback_review/REVIEW.md`. The single
0.3 m/s EKF/noise-off diagnostic completed in
`build/hardware_alignment_isaac/braking-ekf-noiseoff-yIoRoo`; its review is in
`output/hardware_alignment_20261206/noiseoff_review/REVIEW.md`.
The four nominal empty/box OFF/ON cases completed in
`build/hardware_alignment_isaac/navigation-ekf-noiseoff-MhE7EA`; see
`output/hardware_alignment_20261206/navigation_review/REVIEW.md`.
Empty OFF/ON are identical; box ON intervenes once and completes 2.64 s sooner,
with a slightly smaller minimum geometric gap. This is an integration baseline,
not a calibrated real-noise validation.
Neither the PhysX plant nor the aircraft Safety parameters have been retuned.
The early-response fit is not a fitted motor time constant.

## Evidence and preservation

Input: `output/team_share_20261203/01_braking/` (`RUN_INDEX.json`,
`measurements.json`, and its nine `raw/` directories). Raw files are read only;
their hashes are checked against the existing data package. The six original
calibration labels and three held-out labels are retained.

The previous analysis predicate `usable_for_model` included final settling.
This excluded both 0.5 m/s calibration flights despite complete recordings.
The new analysis separates:

- **recording eligibility:** complete four-second observation, verified zero
  reference, native reason 18, and no log gap as long as the stopping dwell;
- **performance:** whether speed stays below 0.03 m/s for the final 0.3 s.

The gap check is an offline evidence-quality check, not a new flight guard.
All nine eligible recordings are retained, including the two failures.
No old reports, shared ZIPs or original flight programs are rewritten.

## Definitions and mathematics

Let the native zero-reference event be time zero, with initial estimated yaw
`psi0`. For recorded world-frame EKF position `p_hat` and velocity `v_hat`,

```math
n = [cos(psi0), sin(psi0)]^T
v_f(t) = n^T v_hat_xy(t)
s_p(t) = n^T (p_hat_xy(t) - p_hat_xy(0))
s_v(t) = integral_0^t v_f(xi) dxi
e_kin(t) = s_p(t) - s_v(t)
```

Interpolate the event origin between nominal 20 ms log samples. Account for
the 24-bit CRTP log timestamp wrap separately from native boot-ms events.
Integrate velocity with the trapezoidal rule on the actual timestamps.
`e_kin` is a diagnostic of estimation corrections, sampling and logging
consistency; it is not proof of an independently measured position error.
Do not fit physical drag or motor lag to this residual.

Confirmed stop is the first recorded interval with horizontal velocity norm
strictly below 0.03 m/s for at least 0.3 s. Keep three distinct quantities:

```math
t_confirm = first end of such an interval
D_confirm = max(0, max_{0 <= t <= t_confirm} s_p(t))
D_4s      = max(0, max_{0 <= t <= 4s} s_p(t))
```

No confirmed interval means `t_confirm` and `D_confirm` are null, not a pass.
Final settling is a separate terminal dwell check. A temporary stop does not
establish sustained hold.

For a compact descriptive distance reference, fit separately to the six
calibration flights:

```math
D_hat(v0) = k v0 + b,  k >= 0, b >= 0
min_{k,b} sum_i (k v0_i + b - D_i)^2
```

Both `D_confirm` and `D_4s` are reported, never mixed. A least-squares mean
model is not an upper envelope; its nonzero intercept must not be extended
to zero speed as a physical law. The three held-out flights report signed
distance error. Actual initial speed outside the training range is flagged,
even when the commanded speed label matches.

The early velocity reference is

```math
v_hat_f(t) = v0 exp(-max(t-L,0)/tau).
```

Fit normalized early transients (up to min(0.8 s, first low-speed crossing))
with equal weight per training flight. Search `L=0..0.2 s`,
`tau=0.05..1.5 s`, both in 0.005 s increments. Report held-out early and
full-window velocity RMSE separately. This simple model cannot explain later
rebounds or all position corrections. `L` includes controller, estimator and
logging effects: it is not an additional Ranger delay and must not be blindly
added to the existing sensor latency.

Tape measurements were takeoff-to-stop totals, without a synchronized endpoint.
They are not used as brake-only truth or as a unique EKF error measurement.

## Reusing the hardware v5 implementation

Canonical sources: `real/jerry_native_pair/firmware/src/`.

`native_v5.py` compiles the existing `wedgebug.c`, `front_safety.c` and
unchanged `pair_app.inc`. It extracts the original application's `navStep`,
range conversion, yaw history and millisecond arithmetic functions unchanged.
Only platform callbacks are adapted. Source and library hashes are recorded.
The navigation, header, front Safety and arbiter sources match the copies in
the real braking worktree; the app differs there because it adds experiments.

v5 remains front-only. It passes Jerry's lateral/yaw output through, replaces
positive forward velocity with zero on a front stopping-risk check, and asks
the existing navigator to scan. No old host Safety supervisor, retreat,
unobserved-direction gate, position-HOLD controller, or new flight abort is
inserted. Its distance rule remains:

```math
v = max(v_forward_estimated, 0)
D_old(v) = 0.3368956679 v + 0.01 min(v/0.03,1)
d_required = 0.335 + 0.35 v + D_old(v)
```

The original `max(D_old,v^2)` extension above 1.006252289 m/s is retained.
This is the existing simulation-derived rule, not the newly identified
hardware regression. Replacing it is a later, explicitly versioned decision.

Fresh 32767 mm goes through the original `toMeters` function to +infinity;
unchanged values alone are not stale data. Data age uses the last **delivery /
driver update** tick. The original 100 ms acquisition-to-delivery correction
is used separately for timestamped scan geometry. Missing sequence or age
greater than 0.35 s triggers the original v5 zero-command / reason-17 landing
request. The adapter reports the request; it does not simulate the landing
state machine. The optional built-in 10..10.8 s freeze window is reused in
offline integration tests, not automatically enabled in navigation runs.

OFF is tested against direct original `navStep` through an obstacle encounter.
One C navigator per process is supported because the original app is static.

## Isaac baseline protocol

`isaac_case.py` starts Kit only inside `run()`. Each case runs in a fresh
process. Physics/PID 1 kHz; outer commands/native navigation and recorded
state 50 Hz. Stock EKF modes reuse the repository's existing Flow/ToF/IMU
pipeline; there is no new synthetic position-noise injection.

The plant is the unchanged current baseline: 30 g body, existing inertia,
ideal 47-17 force conversion, no motor lag/drag model. Both current host
bindings configuration and the braking firmware configuration select
`CONFIG_CRAZYFLIE_21_PLUS`. The MATLAB pendulum build's legacy propeller
configuration remains a separate mismatch to resolve before its transfer.

Braking protocol: position-controlled takeoff/settle at 0.3 m, exactly three
seconds of forward reference, then exactly four seconds of zero XY reference.
Do not silently extend cruise until the actual speed matches; record actual
speed instead. No XY position-hold is inserted into the braking window.
The existing Isaac startup fixture is **not yet** an exact replay of the
hardware takeoff/mode transition, including the observed altitude dip.

Save true state, the estimate actually supplied to the PID, commands, motors,
source/configuration hashes and separate truth/estimate stopping metrics.
Results and traces are persisted before Kit shutdown, including failures.
Numerical exceptions must not appear as completed cases.

Normal navigation fixtures use a 3 m goal, 0.1 m/s cruise and follow speed,
0.3 m height, 0.3 m scan threshold, and a 0.6 m box whose near face is 1.5 m
from the start. On reaching DONE, mirror the original zero-speed ARRIVE and
position-HOLD transition for observation. Reaching DONE through an
unreachable classification is not an arrival. Collision scoring is a 7 cm
horizontal geometric envelope, explicitly separate from PhysX contact events.
The hardware supervisor, battery, radio, preflight and landing are outside
this NAVIGATE integration fixture.

## Commands and deliberate stage boundaries

From the repository root, offline preparation (choose a new output directory):

```bash
MPLCONFIGDIR=/tmp/crazyflie-matplotlib .venv/bin/python sim/hardware_alignment/reference.py --output output/hardware_alignment_20261206/reference
.venv/bin/python -m unittest sim.hardware_alignment.test_alignment -v
```

Inside the existing Isaac container, first run **only three truth-feedback
braking cases**, with the unchanged plant:

```bash
bash /workspace/sim/hardware_alignment/run_isaac.sh braking-truth
```

This outputs `HARDWARE_ALIGNMENT_OUTPUT=...`, individual traces and results,
`comparison.json`, and `hardware_vs_isaac.png`. Runtime completion is not an
automatic claim of calibration. Inspect the overlay before changing plant
parameters. The response fits from real EKF data are comparison targets;
they do not identify mass, inertia, drag and motor lag uniquely.

After reviewing that baseline, run the stock-EKF/noise baseline separately:

```bash
bash /workspace/sim/hardware_alignment/run_isaac.sh braking-ekf
```

The completed noisy-EKF run changed both actual motion and estimated motion.
To distinguish random noise from the remaining estimator/filter/sampling
pipeline, run **one** 0.3 m/s case with random sensor noise disabled:

```bash
bash /workspace/sim/hardware_alignment/run_isaac.sh braking-ekf-noiseoff
```

This retains stock EKF uncertainty/process noise and sensor filters. It does
not disable the EKF. Only the requested speed is required by the comparison
report; other speeds are not implicitly treated as missing or passed.

Then the normal WedgeBug/v5 integration fixtures:

```bash
bash /workspace/sim/hardware_alignment/run_isaac.sh navigation-ekf-noiseoff
```

This is four cases: empty OFF/ON and fixed box OFF/ON. Keep the original v5
thresholds and PID; no sensor-noise constant or plant parameter is changed.
All outcomes, including missed goals and geometric collisions, are retained.
Assess command changes, arrival and recovery together. After this nominal
integration check, `navigation-ekf` remains the existing noisy sensitivity
stage and `navigation-truth` is available for targeted diagnosis; neither
is automatically launched by the nominal command.

Do not launch all stages at once. An EKF discrepancy calls for estimator
diagnostics, not a compensating change to physical drag. Normal baseline
failure calls for integration diagnosis before popup/wind parameter searches.

## Next experiments, after alignment

The first native-v5 popup transfer is prepared:

```bash
bash /workspace/sim/hardware_alignment/run_popup_isaac.sh
```

It tests one exploratory 0.8 m/s / 0.29 m body-envelope-gap pair. OFF writes
the world schedule and ON reuses it, with 1 kHz pre-popup state/motor hash
checks. The first Isaac transfer completed in `build/hardware_alignment_popup/run-OY5ZfP`:
OFF overlaps the envelope; ON avoids overlap but reports unreachable and does
not arrive. Review: `output/hardware_alignment_20261206/popup_review/REVIEW.md`.
Its ON minimum gap is only 7.68 mm; this is not a robust or hardware-calibrated
safety claim. An ON-only read-only diagnostic replay is prepared:

```bash
bash /workspace/sim/hardware_alignment/run_popup_diagnostic_isaac.sh
```

It retains the original schedule and policy, logging scan subgoals/history,
yaw, all raw ranges and diagnostic hit identities. Offline tests verify that
the getters leave original OFF/ON commands unchanged. Full reasoning,
preserved unsuccessful CPU cases and collision definitions are documented in
`POPUP_PROTOCOL.md`. No old hardware or baseline navigation source is changed.

The diagnostic completed in `diagnostic-VPSKDP`, confirming the repeat-scan
condition and the earlier PASS interruption by the 0.25 m side rule. Review:
`output/hardware_alignment_20261206/popup_diagnostic_review/REVIEW.md`.
An explicitly enabled simulation-only recovery candidate is prepared:

```bash
bash /workspace/sim/hardware_alignment/run_popup_recovery_isaac.sh
```

This is a new matched OFF/ON pair, not a relabelled v5 result. Only ON adds
stop confirmation, rear-checked bounded retreat, rescan and a 0.2 m/s recovery
velocity cap. The original v5 default, original Jerry source/thresholds and
PID are retained. Mathematics, reasons and limits: `RECOVERY_CANDIDATE.md`.
Offline unit/wiring checks passed. The matched Isaac pair `run-adKC9G` then
completed: OFF envelope overlap, ON arrival at 53.82 navigation seconds with
no overlap. ON retreats about 0.389 m; its initial minimum gap remains only
7.682 mm. This supports recovery in one exploratory case, not a larger initial
braking margin or hardware validation. Review:
`output/hardware_alignment_20261206/popup_recovery_review/REVIEW.md`.

1. Fixed popup world schedules/gaps, identical OFF/ON sources and limits.
   Report both collision avoidance and mission completion; permanent HOLD is
   not recovery. Keep unsuccessful and too-close cases.
2. Matched clean and sustained diagonal external-force cases. Force in newtons
   is not measured fan wind speed. No clean-OFF collision may be described as
   a wind-specific contrast.
3. Validate loaded hover, straight braking and turning in MATLAB; align motor
   configuration and use the same v5 before moving pendulum dynamics to Isaac.
4. Compare body, load and cable clearance, tension and sustained swing settling
   in a loaded/unloaded x OFF/ON design. Current v5 does not monitor payload
   state, so payload safety and improved completion are hypotheses, not facts.
