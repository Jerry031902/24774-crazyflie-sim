# Cable-length-aware Safety: final v3 design, 7 December 2026

## Objective and frozen baseline

A simulation-only forward guard whose geometry depends on cable length.
Hardware v5, original C WedgeBug, PID gains, actuator limits and existing movies
are preserved. New optional mode: `payload_recovery`. No aircraft flight.

Final MATLAB results and figures: `../output/payload_length_final_20261207/`.
The full development history and all failures are retained below.

## Mathematical allocation

For body COM p, orientation R, attachment r_A, cable length L and unit cable
vector q, p_load = p + R*r_A + L*q. Use the orientation-independent full-reach
radius R_L = max(hypot(body_radius, body_half_height), norm(r_A)+L+
max(load_radius,cable_radius)). For this setup R_L=L+0.025 m. This bounds geometry
without supplying simulated payload angle, angular rate or map truth to Safety.

Original v5: d_v5 = .03 + (.25+.055) + .35*v + d_nom(v).
Final: d_req = .03 + max(.25+.055, R_L+.05) + .35*v +
max(d_nom(v), d_loaded(v,L)), for nonnegative measured forward speed v.

The original 25 cm reserve was an engineering allowance, not a demonstrated
uncertainty bound. The new design explicitly allocates at least 5 cm desired
physical clearance to the full-reach geometry and never lowers v5's threshold.
This is a declared separation objective, not a measured confidence interval or
universal safety guarantee. Keep the old 3 cm range allowance and 0.35 s delay
term separately visible. Do not add the whole cable reach on top of the old
reserve: that rejected design caused repeated recovery and task failure.

Identify d_loaded(v,L)=k_L*v+.01*min(v/.03,1), with
k_L=1.20*max(body_peak_after_zero / speed_at_zero) over fit speeds .30/.75/1.00
m/s. Validate separate .50/.90 m/s trials; never fit those checks. The factor
and blended 1 cm allowance are declared engineering choices. Start from steady
vertical-load cruise; hold reference for 3.02 s, then zero for 4 s. Check floor,
tension, final speed and held-out enclosure. No uncalibrated length/mass or
speed above 1 m/s is silently accepted. The fits are nominal, not certified for
arbitrary initial swing, wind or estimator bias.

For the identified models, d_nom already encloses the loaded fits. Therefore
L_star = .25+.055-.015-.01-.05 = .23 m. At 10/20 cm no increase is needed;
at 25 cm add 2 cm to the old required range. This crossover belongs to these
geometry/clearance assumptions, not a universal pendulum constant.

## Recovery and shared navigation

At the existing .20 m/s recovery cap, compute delta=d_req-d_v5 (nonnegative).
Set scan clearance=.45+delta; increase the old retreat distance allowance by
delta and phase timeout by delta/.10. Rear clearance is at least both .60 m and
the new .10 m/s demand. Keep the old .03 m/s / .30 s stop confirmation,
.10 m/s retreat, cycle limit, rescan behavior and .20 m/s recovery cap.

All final OFF/v5/new-guard cases retain the same native nav dSweep=.30 m,
side threshold=.25 m, speed, PID and world geometry. Extra payload stops are
logged separately; native v5 diagnostics are never falsified. A body stop is
not proof of a settled payload. The full-reach geometry accounts for continued
swing, while this layer does not actively damp that swing.

## Final experiment order

1. Identification and separate velocity checks for L=.10/.20/.25 m, 30 g body,
5 g load, .30 m body height. The .10/.20 m raw trials are reused from the first
stage; unchanged plant/PID hashes are audited. New .25 m trials are recorded.
A .15 m identification from the first stage is retained but is not a final
navigation condition. Static floor gap at .25 m is only 2.5 cm; report dynamic
floor clearance every 1 ms rather than assuming it remains constant.
2. One-second clear-path .30 m/s probes in all modes: identical commands and
states required. The runner's timeout label is the configured probe end, not
a claimed full mission result.
3. Fixed 60 cm box near face x=6.6; start (3,4), goal (9,4), 1 m/s steady cruise.
Three modes at each length. End at first goal arrival before terminal hold.
4. Late pop-up at t=3.02 s and a common .50 m body gap; identical three modes
at each length. Check all 3,020 pre-event 1 kHz records match. A longer threshold
cannot provide information before the first new packet. Collisions remain
failures even if another case or earlier movie succeeded.
5. Transfer this new rule/table to Isaac: hover/render + braking checks per
length, then matched fixed-box OFF/v5/new-guard runs. New PhysX results remain
pending; earlier v5 movies cannot be relabeled as length-aware results.

## Recorded development history

- `output/payload_length_safety_20261207`: first full-reach addition double
counted the old reserve. No collision in new-guard obstacle runs, but all six
failed to complete after repeated recovery. Rejected for liveness.
- `output/payload_length_contract_20261207_v2`: a larger shared nav sweep helped
some late-pop-up cases but did not solve all fixed-box failures. It also changed
navigation parameters. Rejected as the final comparison.
- `output/payload_length_final_20261207`: final budget allocation restores the
original .30 m sweep. Three fixed-box new-guard missions complete. At 10/20 cm
its requirement and trajectories equal v5. At 25 cm, fixed-box time is 43.18 s
versus v5 42.92 s; this does not demonstrate superior mission effectiveness.
The late .50 m pop-up with 25 cm cable defeats both v5 and the new guard.
Startup/export errors are retained in build logs and the startup_failed folder.

## Interpretation and limits

Deliverable: an explicit length-dependent geometric/stopping design and tested
nominal operating cases, with costs/failures retained. The full-reach radius is
a geometric bound; the stopping model and range coverage are not robust safety
certificates. A horizontal Ranger cone does not observe all of a swept 3-D
volume. This remains forward-approach protection with continued-swing geometry,
not full 3-D avoidance, active anti-swing control or loaded hardware validation.
