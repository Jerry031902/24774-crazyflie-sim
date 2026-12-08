# Loaded pop-up boundary search — 6 December 2026

## Goal

Find an unchanged-rules case in which OFF geometrically hits the box while
ON avoids body/load/cable collision and reaches the goal. Identify separately
whether OFF hits with the body or only with the load/cable. A no-collision HOLD
or unreachable outcome is not successful completion. Keep every attempted case.

## Search order and reason

1. Begin at 0.50 m/s. Retain 0.20 m cable, 5 g payload and 0.30 m body height.
   Measure an empty-area 3.02 s forward / 4 s zero-reference response first.
   The 3.02 s brake transition also provides the exact pre-command state at
   the planned event time; no future obstacle information is used by control.
2. Estimate a nominal occupied-forward stopping scale: maximum of body forward
   travel and payload-front excursion relative to the initial body front,
   plus event speed times 0.18 s reaction travel. The scale is engineering
   guidance for selecting experiments, not a validated upper safety bound.
3. Preselect three gaps: scale minus 2 cm, plus 4 cm, plus 10 cm, rounded to
   1 cm and at least 10 cm. This spans insufficient, marginal and larger space.
   Write all gap/world plans before running their pairs.
4. If 0.50 m/s provides no valid collision/completion contrast, inspect the
   outcomes before proceeding to 0.75 m/s with its own empty braking check.
   Record that as an exploratory extension; do not pool as independent validation.
5. If a valid collision transition is bracketed, a small explicitly recorded
   refinement may locate the boundary. Check a nearby gap before claiming
   repeatable usefulness. A narrow isolated point is not robust protection.

Both modes use the same cube pose/time in every pair: appearance at 3.02 s,
first next Ranger acquisition at 3.10 s, delivery at 3.20 s. Cube near face
is the calibration event-body x + 7 cm radius + requested gap; never recompute
separately from each mode. Start (3,4), goal (9,4), 60 cm cube. The farther goal
keeps it outside the cube at all selected speeds. Follow 0.10 m/s, dSweep 0.30 m,
original side rule and PID, Ranger geometry/timing and recovery unchanged.

## Validity and outcome checks

Compare all 3,020 pre-event 1 kHz state/target/wrench records. Require exact
prefix equality and zero pre-event interventions for the intended late-obstacle
comparison. Floor echoes remain enabled; early Safety interventions are retained
and invalidate the intended contrast rather than being silently removed.

Use truth only for scoring and setting the offline fixed-world test plan.
Navigation/Safety receive the existing state/range interface, never obstacle IDs,
future appearance or collision truth. Track body, load, cable and floor gaps.
Tension/domain failures are failures, not contacts or successful protection.

This is MATLAB coupled dynamics, not Isaac/PhysX or stock EKF. Stop at first
native goal-region arrival; retain all in-mission braking/retreat/rescan. Arrival
does not mean stationary hover. Frozen real hardware v5 is not changed.

## Recorded extension after the initial two stages

The 0.50 m/s hover-start stage found both modes colliding at 0.20 m and both
completing at 0.26/0.32 m. The 0.75 m/s hover-start stage showed an apparent
load-only OFF collision at 0.33 m, but ON had already stopped at 0.32 s because
of a floor-cone return. Its pre-event state differs, so none of those three
0.75 m/s pairs qualify as the intended late-obstacle contrast. Keep them all.

To isolate the pop-up encounter, the next stage specifies a common already
cruising equilibrium initial condition: body vx=0.75 m/s, vertical taut cable,
zero relative swing rate and level attitude. Warmup holds the same velocity;
initial position is offset by speed*warmup duration so navigation begins at
(3,4). This is a valid translating equilibrium of the assumed no-drag plant,
not an in-flight state reset and not a demonstration of safe acceleration from
hover. Both OFF and ON start from it. Safety remains active throughout the
navigation encounter, with unchanged floor returns, rules, PID and recovery.
Default initialization remains zero-speed, preserving earlier experiments.

The steady 0.75 m/s stage has valid matched prefixes: both modes hit the payload
at 0.32 m, both complete at 0.38/0.44 m. The OFF body remains uncollided when its
load hits at 0.32 m. Refine the bracket at its midpoint 0.350 m and check nearby
gaps 0.345/0.355 m, declared together before running. Reuse the exact saved
steady calibration after verifying model/config/source identity; do not count
it as another independent measurement. Retain failed or narrow-margin outcomes.

The 0.345 m refinement gives a valid OFF load-only collision / ON arrival
contrast, but ON load clearance is only 0.00345 m. At 0.350/0.355 m both
complete. This is a narrow boundary result, not robust protection. To seek a
less fragile transfer case, extend once to 1.00 m/s with the same steady-cruise
initialization, its own empty stopping measurement and the same three-gap rule.
This extension is motivated by the observed narrow margin and is exploratory,
not part of the original speed-stage declaration or evidence for hardware use.

The 1.00 m/s steady stage is valid: both loads hit at 0.47 m, both runs
complete at 0.53/0.59 m. ON payload clearance is about 4 cm at 0.53 m, suggesting
a wider usable interval than the 0.75 m/s result. Refine the 0.47--0.53 m bracket
at 0.50, 0.51 and 0.52 m, declared before running, reusing the saved steady
1.00 m/s calibration. Keep the original 0.75 m/s contrast and all failed cases.
