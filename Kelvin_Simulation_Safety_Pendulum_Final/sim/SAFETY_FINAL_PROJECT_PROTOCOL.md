# Safety final-project development protocol — 2026-11-25

Scope: offline simulation and recorded-data replay only. No radio, arming,
firmware flashing, deployment or change to real-flight thresholds. Historical
results and default legacy algorithms are preserved. Freeze this file before
running the new campaign; archive source and parameters with each run.

## Evidence and hypotheses

1. Nov 24 host tests stopped at startup because one instantaneous voltage sample
   fell below 3.3 V. A previously completed hover also dipped to 3.21 V for about
   50 ms. Hypothesis H1: a time-qualified low-voltage event can distinguish that
   recorded transient from a synthetic sustained failure. Test critical (<3 V)
   immediate intervention and low (<3.3 V) persistence of 0.2 s. These are
   simulation candidates, NOT calibrated battery protections. Log timestamps
   and repeated packets cannot reset the timer. Do not infer battery capacity,
   maximum thrust or a voltage-dependent plant from voltage alone.
2. Flow 0x30 and 0xB0 with nonzero quality occurred in a usable bench run;
   0x2A with quality zero occurred in failed runs. Accept motion/no-motion as
   distinct healthy states; reject persistent unusable quality/status. Locked
   inhibits motion immediately. Health decisions use elapsed time, freshness,
   finite values, and an explicit source. Same-process timers cannot recover
   a blocked process. No-return and invalid Ranger states remain distinct.
3. Existing drift failures occurred during motion toward a cone gap even with
   a zero command. H2: check measured motion coverage in both Primary and raw
   Backup, independently of command coverage. This can create extra stops; it
   cannot observe hidden obstacles or guarantee avoidance after entering an
   unrecoverable state. Keep brake law, reserves, PID assumptions and input
   bounds fixed to isolate this change.
4. H3: continuous CBF command modification may reduce switching, but added
   constraints may reduce feasibility and task progress. Do not assume CBF wins.

## Ordered experiments and comparison groups

E0: replay original successful hover and aborted forward voltage logs; synthetic
50 ms/300 ms dips, severe voltage, stationary Flow, bad Flow, stale telemetry,
locked and recovery sequences. No replay trace represents a new flight.

E1: meaningful unit/regression tests for health persistence, time rollback,
coverage under zero command, unchanged legacy behavior and raw Backup authority.

E2: fixed-intent wall braking, starts already moving at [0.1,0.3,0.5,0.8] m/s,
initial body clearance [0.2,0.4,0.8] m, 5 s horizon. Same initial state and sensor
queue for each group. This diagnoses braking, NOT WedgeBug performance.

E3: same WedgeBug missions for OFF, legacy supervisor, motion-coverage supervisor,
motion-coverage scalar CBF and motion-coverage guarded vector CBF. Preserve the
same Backup, recovery, reserves, plant and sensor timing for CBF and improved
supervisor. Scenarios: clear route, single box, original multi-waypoint mission,
straight narrow corridor, fixed-world scheduled popup, and the previously failed
late +Y velocity-drift case. Development seed 101; untouched evaluation seeds
401 and 402. Both the schedule and seed are fixed before results. Popup world
encounters may differ: report encounter gap/speed and do NOT call them matched
braking states. The drift is a kinematic velocity disturbance, not air flow.

Use finite horizons, retain all timeouts/unreachable/collisions. Never average
completion time over successful trials only. Physical feasibility of a corridor
does not imply the navigator can traverse it under chosen clearance rules.

## Decision rule, fixed before new runs

First report collisions, completion, matched-case added failures and minimum
clearance. Only then evaluate mission time, total HOLD, brake count, command
total variation (NOT actual jerk), infeasible QP steps and solver time. Select a
CBF candidate for further validation only if it adds no collisions or incomplete
missions relative to the improved supervisor on evaluation missions, and improves
paired completed-mission time or HOLD by >=10% in at least one scenario without
>5% completion-time regression in another paired completed scenario. Do not
select using shorter duration caused by collision/timeout. With only two seeds,
these are engineering checks, not statistical proof or a success probability.

If neither passes, retain supervisor as baseline and report CBF negative results.
Any selection is for the NEXT simulator stage, not hardware approval.

## Transfer boundary

MATLAB plant is a first-order horizontal model, not stock PID/PhysX. Existing
Isaac active-braking data shows reverse overshoot absent from that model. New
CBF results cannot certify Isaac or real flight. Before hardware: PID/PhysX
paired braking, delay/estimator tests, force/authority variation, actual raw
Ranger status/age interface, whole-process watchdog/fallback, startup/landing
ownership, and real stopping calibration. Height ceiling remains 0.5 m; no
real flight is executed by this campaign.
