# Follow-up H4 — 2026-11-25, after frozen campaign B

Campaign B is retained as a negative result. Motion coverage rejects residual
motion at 15.78 s, speed 0.03489 m/s, while legacy navigation permits turns below
0.05 m/s and Safety declares stopped only below 0.03 m/s. Repeated overrides
restart the avoidance plan. This supports a handoff-compatibility hypothesis;
it does not establish that this is the only cause of every failure.

Single follow-up change: set navigation v_turn=Safety approach_speed=0.02 m/s
for EVERY method (including OFF and legacy) in campaign C. This tightens the
condition for starting turns; it does not relax motion coverage, range margins,
barriers, raw Backup or actuator bounds. All safety methods in C use identical
navigation. Comparing B to C is a navigation/Safety-interface ablation, not a
pure controller comparison. No additional tuning after C.

Run the six existing missions, five methods, development seed 101 and new
evaluation seeds 403/404: 90 new rollouts. Do not repeat wall benches because
they contain no navigation turns. All other settings, schedules, 150 s horizon,
metrics and CBF decision thresholds remain those of the original protocol.
Retain failed missions and call them incomplete. Same-world popup/drift events
do not imply matched encounters after this navigation change.

Candidate selection is relative to the C motion-coverage supervisor, but also
report added failures relative to C legacy, and the B legacy reference. No
candidate is hardware-approved: first-order dynamics does not validate PID.
