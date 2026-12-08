# Unloaded CBF revision and readiness audit — 2026-11-25

No payload, no radio/arming by these experiments. The intended real test on
2026-11-26 starts with motors-off interface/shadow and low-speed empty-area
calibration; simulation is not permission to intentionally collide in OFF mode.

H5 (one preregistered change): low-speed coverage-only overrides pause the
checkpointed route instead of unconditionally starting a new avoidance episode.
Eligibility: reason unobserved_motion/unobserved_direction, speed <=2*stop_speed,
no existing replan request. Pause expires after recover_time/2 or displacement
>margin/2; any other fault invalidates it and requests replanning. Stop speed,
three distinct healthy packets, raw Backup and all distance/coverage/input
constraints remain unchanged. This changes route ownership, not certification.
All new coverage supervisor/CBF groups receive the same handoff. Historical
legacy remains available. Do not tune thresholds after seeing this round.

D: original six missions, methods off/legacy/motion_guard/cbf_scalar/cbf_vector,
development seed 101, new evaluation seeds 811/812/813. v_turn=0.02 m/s for all;
150 s horizon. 120 rollouts. Record all failures and continuation counts.
Compare to frozen round C without replacing those files. Mathematical unit
tests must show a geometric/freshness fault or excessive pause invalidates the
plan; never continue merely because a timeout expires.

Python port: optional scalar/vector CBF before the existing Primary/RAW Backup,
with explicit horizon based on the configurable PID stopping envelope. Exact
first-order prediction is a shaping assumption; no claim of matching the real
PID plant. Numerical solve failure must brake, not bypass. No new solver slack.

Model transfer: compile unchanged firmware PID on host Python 3.12 in an
isolated build folder, then use a CPU rigid-body plant with ideal 47-17 forces.
Validate hover, coordinate/sign conventions and braking before closed-loop
comparisons. This is NOT PhysX/Isaac validation and lacks contacts/voltage/RPM
dynamics. Use separate fresh processes per case (PID globals). Paired tests:
rule/CBF at .1/.2/.5 m/s toward a virtual wall; repeat reduced actuator authority
and delayed telemetry cases. Preserve raw data and every failed gate. No
hardware promotion based solely on this model or reconstructed state truth.

Readiness: real interface must distinguish Ranger invalid/no-return, know age
and range orientation, preserve one command owner, and have independent
command-loss behavior. Existing raw range logs do not provide those semantics.
Until solved, real CBF is shadow-only, not an obstacle flight demonstration.
Do not reinterpret 32766/32767 as clear. Any new battery debounce is replay-only
until separately validated. Keep the user's 0.5 m ceiling and nominal 0.3 m.
