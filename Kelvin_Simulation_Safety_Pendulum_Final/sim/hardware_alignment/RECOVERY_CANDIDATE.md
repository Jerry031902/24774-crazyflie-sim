# Experimental recovery after emergency braking

## Diagnostic evidence (Isaac, original v5)

`diagnostic-VPSKDP` reproduces `run-OY5ZfP` exactly in the reported outcome and
pre-popup prefix. The original C states confirm the repeated-scan predicate:
nearest previous scan 0.2972047 m (<0.30 m), travel since that scan 1.711833 m
(>1 m), scan count 1, winding only 0.001207 rad.

The earliest route failure is now observable:

1. At 14.40 s the scan selects subgoal (7.220,3.354), from estimated position
   (7.966,3.990). A temporary move away from the final goal is not inherently
   wrong; this point is intended to pass the nearby corner.
2. At 15.50 s, facing that subgoal, left range is about 0.170 m. The original
   0.25 m side rule interrupts PASS and enters ALIGN. No fault/timeout occurs.
3. `startFollow` rounds the current -141-degree heading to the nearest room
   axis (-180 degrees). Front/left/right see approximately 1.3 m floor returns;
   the actual box is mainly behind, and the alignment search excludes back.
   FOLLOW moves west with `following=false`, rather than reaching the subgoal.
4. After roughly 0.9 m it declares the approach a false alarm and returns to
   GO_TO_GOAL. The next acceleration's 0.648 m front return at 29.00 s is
   diagnosed as ground; v5 intervenes again. A later box encounter triggers
   the repeat-scan give-up condition.

Thus this is not an unexplained EKF random-noise failure. A side-rule / local
plan handoff, then a floor-sensitive reacceleration, prevent task completion.
No ground/object identity is used by the control policy.

## Decision: restore scanning clearance, then resume slowly

Preserve the original navigator, original 0.25 m side threshold, PID gains and
native v5 brake rule. Add a **separate, explicitly enabled simulation-only**
recovery policy. The original v5 remains the default (`--recovery none`).
The new option is not claimed to be deployed Crazyflie firmware.

States: RUN -> BRAKE -> BACKOFF -> BACKOFF_STOP -> RECOVER.

```math
stopped(t) := ||v_hat_xy|| < 0.03 m/s continuously for 0.3 s
age_range <= 0.35 s, sequence > 0
```

After v5's first stop, pause navigator progression and hold zero XY velocity
reference / zero yaw-rate reference until the stop is confirmed. This prevents
the near-contact scan from starting before clearance has been restored. PID
continues running at its original rate; no physical state is clamped.

If front range is below 0.45 m, require fresh back range at least 0.60 m and
command a low-speed straight retreat:

```math
u_body = [-0.10, 0] m/s, yaw_rate_ref = 0
```

Stop retreat when front range reaches 0.45 m. Confirm stop again, request the
original `wedgebugResume` scan, and return command ownership to the navigator.
While paused there is no completed scan history to erase; existing history
and give-up thresholds are not weakened. Explicit bounds are retreat <=0.50 m,
recovery phase <=8 s and <=2 recovery cycles. Unknown/stale data or insufficient
rear space records a failure and zero reference; the simulation stops rather
than treating indefinite HOLD as success. A landing is not simulated here.

For the rest of the emergency-recovery mission, cap the navigation velocity
reference after the native v5 filter:

```math
u_selected = min(1, 0.20 / ||u_v5||) u_v5
```

The cap is inactive before the first emergency and absent from OFF. It is an
explicit additional Safety behavior, not a hidden change to WedgeBug cruise
parameters or PID gains. Reduced recovery speed addresses renewed high-tilt
floor encounters and makes the restored scan geometry useful. It is not an
anti-swing controller or a CBF guarantee.

## Parameter reasons and limits

- 0.45 m front range corresponds to about 0.396 m horizontal body gap for a
  level normal-incidence face (subtract 0.07-0.01625 m). This restores more than
  the desired 0.25 m operating reserve before scanning; it is an engineering
  recovery target, not a calibrated geometric bound at all attitudes.
- 0.10 m/s retreat uses the lowest real braking campaign speed and limits the
  unmodeled consequences of reversing direction. Forward and backward response
  are not assumed experimentally identical.
- The native nominal rule at 0.10 m/s requests about 0.414 m of range. Using
  the larger observed real EKF peak (~0.116 m) instead of the simulated brake
  component gives roughly 0.335+0.035+0.116=0.486 m. The rear guard is set to
  0.60 m as an engineering allowance, not a verified hardware stopping bound.
- 0.20 m/s recovery is below the initial 0.8 m/s encounter. It preserves the
  original 0.1 m/s wall-follow speed and reduces acceleration/deceleration demand.
- Range cones, 32767 invalid/no-return ambiguity, unknown surfaces and estimator
  error remain limitations. Rear-axis clearance alone does not certify all
  corners of an arbitrary retreat corridor. This candidate is evaluated only
  in the declared straight, single-box scene before any hardware consideration.

The initial 7.68 mm emergency margin is not improved merely by adding this
recovery. Distinguish initial collision avoidance from subsequent clearance
restoration and mission completion. The original failed pair remains intact.

## Validation and transfer

Offline tests cover untouched pre-emergency commands, stop dwell, rear obstacle
rejection, stale data, retreat distance/time bounds, and bounded speed after
rescan. Original native-v5 integration tests remain. A CPU software wiring
fixture exercises the real C PID/EKF/nav with an approximate plant; it is not
Isaac evidence. Transfer the explicit candidate with a new matched pair:

```bash
sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_popup_recovery_isaac.sh
```

Both cases reuse the same source files and protocol; only ON enables the new
policy. OFF writes the world schedule and ON consumes it. Keep original v5,
failed and successful attempts, source hashes and 1 kHz pre-popup matching
checks. Do not claim success until the Isaac result confirms both protection
and completion. Normal-navigation effects of this new recovery option must
also be evaluated before claiming the earlier v5 baseline applies to it.
