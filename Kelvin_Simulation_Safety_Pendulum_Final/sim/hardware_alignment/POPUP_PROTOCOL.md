# Native v5 popup transfer: exploratory simulation protocol

## First Isaac transfer outcome

`build/hardware_alignment_popup/run-OY5ZfP` completed with all paired control
checks passed. OFF overlaps the 7 cm scoring envelope; ON avoids overlap with
a 7.68 mm minimum gap but later reports unreachable. Thus collision contrast
is observed but `protection_with_completion=false`. This differs from the CPU
candidate and must not be presented as a complete mission success.

Source/trace reconstruction matches the original repeated-scan heuristic:
final estimated position is 0.2972 m from the first completed scan, after
about 1.712 m of estimated travel; thresholds are 0.30 m and 1 m. An ON-only
replay adds read-only original C history/subgoal/edge fields, yaw, all raw
ranges and diagnostic hit identities. No navigator, PID or Safety rule is
changed; hit identity is not a controller input. Review:
`output/hardware_alignment_20261206/popup_review/REVIEW.md`.

```bash
sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_popup_diagnostic_isaac.sh
```

The nominal Isaac baseline completed first: empty OFF/ON both 29.08 s;
box OFF 52.22 s and ON 49.58 s. No geometric collision; box ON requested one
original Jerry scan and completed the mission. Review:
`output/hardware_alignment_20261206/navigation_review/REVIEW.md`.

## Question and reason for the initial condition

Does the unchanged front-only v5 avoid a sudden obstacle that the same
WedgeBug/PID without v5 fails to stop before, and can it then finish navigation?
These are separate outcomes. No collision without completion is not full
mission success.

If the first newly delivered range is already inside WedgeBug's stop/sweep
region, both modes may immediately request the same zero forward velocity.
Arbitrarily reducing popup distance may make both fail rather than create a
useful contrast. Test a speed/appearance gap where the nominal navigator still
requests positive forward motion while v5 requests zero.

The candidate is **0.8 m/s, 0.29 m body-envelope gap**, no random sensor noise,
stock EKF, native WedgeBug/v5, unchanged PID and PhysX model. This speed is
above the 0.1/0.3/0.5 m/s real braking campaign. It is simulation exploration,
not a proposed hardware operating point or calibrated hardware model.

Both modes use dSweep=0.3 m and follow speed=0.1 m/s. The original Jerry 1 m
threshold is not the OFF baseline here. A larger fixed threshold may also
avoid the event; this experiment alone does not demonstrate unique benefits
over every possible navigator tuning.

## Geometry and approximate control reasoning

The body collision scoring radius is 0.07 m. The front sensor origin is
0.01625 m ahead of the body COM. For a flat face perpendicular to the heading:

```math
r_front ≈ gap_body + 0.07 - 0.01625
```

With the box enabled about 2 ms before the next normal sample, the vehicle
travels about 1.6 mm before that sample at 0.8 m/s. A 0.29 m appearance gap
therefore gives a first sampled range of about 0.342 m. The simple nominal
forward rule then allows approximately

```math
min(0.8, 2 max(0.342 - 0.3, 0)) ≈ 0.084 m/s.
```

The actual C navigator is executed, including its other rules/hysteresis; this
equation is an explanatory approximation, not a replacement navigator.
At estimated speed 0.8 m/s, the unchanged v5 distance rule gives approximately
0.895 m. Thus v5 can replace that positive forward request with zero and ask
Jerry to scan. It does not increase braking authority or zero actual velocity.

The 100 ms ranging delivery latency means the aircraft has already advanced
roughly another 8 cm by delivery. This is a deliberately close stopping
boundary. CPU exploration predicted only about **8 mm** of minimum ON body
gap. A successful transfer would still be a fragile boundary example, not
robust clearance or a hardware safety guarantee.

## Shared precondition and matching controls

1. Position-controlled takeoff/settle at 0.3 m.
2. Identical command ramp at 0.2 (m/s)/s, then two seconds at requested cruise.
   The ramp is a reference profile, not a certified physical acceleration cap.
3. Start the tested WedgeBug/v5 navigation window, targeting world (15,4).
4. Request popup activation roughly two seconds later, 2 ms before a normal
   100 ms ranger sample, allowing USD-to-PhysX synchronization. Keep the normal
   sensor period/latency and full 27-degree cone, including floor returns.
5. OFF writes one `popup_plan.json`: world time and 0.6 m box position.
   ON reuses this file, rather than moving the obstacle to maintain an ON-only
   encounter gap. The box stays present after insertion.

The common ramp and steady-flight fixture establishes a reproducible initial
condition **before the tested navigator/Safety is active**. This does not test
the complete hardware mission from takeoff or protection during acceleration.
Neither PID gains nor navigation/Safety source is changed. After the tested
navigation starts there is no additional ramp limiter or new Safety controller.

Prefix checks hash every 1 kHz pre-popup true state and motor command. Compare
protocol, model, sources, firmware binding, box position, world time and
navigation start. An early ON floor intervention or differing exposure makes
the pair invalid for collision attribution; it must not be called a success.

## Metrics and explicit limits

- Requested appearance and first delivered box-front packet sample/delivery.
- First Safety intervention, original scan requests and navigation states.
- Geometric collision, minimum true geometric body gap and final goal error.
- Arrival, timeout/unreachable and post-arrival hold/completion separately.
- State/motor prefix hashes and source/binding hashes.

Collision is **overlap of a 7 cm horizontal body envelope with box/walls**.
It is not a measured PhysX contact-force event. No current output may be
captioned as a verified rotor/body physical impact without contact evidence.
Instantaneous insertion is a surrogate for obstacle appearance, not measured
human panel motion. A later video must state these definitions and the
ideal-measurement, uncalibrated-plant assumptions.

Only the ON case that arrives, avoids overlap, finishes its post-arrival hold,
has final true goal distance below 0.15 m and horizontal speed below 0.05 m/s
passes `on_safe_completion`. These are simulation evaluation criteria, not new
hardware guards. All measured outcomes are saved whether or not the contrast
is observed. Source or numerical failures are not passes.

## CPU exploration already retained

Approximate CPU rigid body, stock C PID/EKF/v5 and analytic box/floor rays were
used to select a candidate. These are **not Isaac results**. All eight runs
remain in `build/hardware_alignment/popup_cpu_probe/`:

| Speed / body gap | OFF | ON | Note |
|---|---|---|---|
| 0.75 / 0.30 m | no overlap; unreachable | no overlap; arrived | no collision contrast |
| 1.00 / 0.40 m | no overlap; unreachable | no overlap; timeout | pre-popup ON differed; invalid exposure |
| 0.85 / 0.32 m | no overlap; unreachable | no overlap; unreachable | no completed protection |
| 0.80 / 0.29 m | geometric overlap | no overlap; arrived | narrow candidate, needs Isaac transfer |

The 1 m/s case also generated different box positions in the rough exploratory
probe, illustrating why the actual transfer now enforces a shared world plan.
Do not cherry-pick these as confirmatory evidence. Preserving earlier failures
and checking neighboring gaps is necessary before making a robustness claim.

## One pair to transfer, not a large sweep

```bash
sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_popup_isaac.sh
```

Defaults are 0.8 m/s and 0.29 m. It runs OFF and then ON with OFF's schedule.
Prints `NATIVE_POPUP_OUTPUT=...`; stores both cases and `comparison.json`.
No radio/aircraft code is used. A contrast is tested, not promised. If the
candidate fails in Isaac, retain the failed pair and inspect the recorded
timing/state rather than reporting the CPU outcome as Isaac evidence.
