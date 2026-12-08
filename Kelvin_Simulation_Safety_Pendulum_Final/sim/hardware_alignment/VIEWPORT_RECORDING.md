# Actual Isaac viewport recording of the unloaded popup pair

Completed: `run-J5kKBm`, with passed headless camera preflight, valid matched
OFF/ON controls and reproduced original outcomes. OFF/ON saved 50 Hz state and
selected-command traces match `run-adKC9G` exactly. Actual camera media and
English presentation edit are in `output/unloaded_isaac_actual_video_20261206`.
The comparison duration is 57.25 s. Earlier GUI failure `run-J46ORM` is retained.

The previously delivered MP4s reconstruct saved state traces. This entry point
instead reruns the real closed-loop Isaac experiment and captures its RTX camera.
It is not a visual-only trajectory replay. No aircraft access is involved.

```bash
sudo docker exec cf_sim_dev bash /workspace/sim/hardware_alignment/run_popup_video_isaac.sh
```

The container must be running and have its usual working GPU connection. Desktop display access is not required.
The failed GUI attempt `run-J46ORM` is retained: X authorization/GLFW errors
preceded the renderer-capture crash. The replacement uses headless Replicator
RGB and does not call desktop capture_viewport_to_file.
A regular/bold DejaVu font pair and redistribution license are bundled in
`assets/fonts/`. The compositor prefers those project files and does not require
system fonts or additional container package installation. Both weights are
checked before launching Isaac; font objects are cached during composition.
A three-frame rendering/PNG/MP4 preflight runs without physics stepping; it
checks unchanged position, orientation and velocities and rejects black/uniform
images. Only a passed render_check.json permits the full pair. No desktop
window opens. Physics remains at 1 kHz, capture at 20 fps. Capture uses
Replicator step(rt_subframes=4, delta_time=0.0, pause_timeline=False), with
capture-on-play disabled and a physics step-counter check. Wall-clock capture
can take considerably longer than simulated
time. This desktop session cannot access the Docker socket or elevate sudo;
the user must launch this command from the working host Terminal.

Output is printed as `ISAAC_POPUP_VIDEO_OUTPUT=/workspace/build/hardware_alignment_popup_video/run-XXXXXX`.
Host path is the same suffix under the repository's `build/` directory.

- `off/viewport.mp4`, `on/viewport.mp4`: raw actual RTX camera video (legacy filenames retained).
- `off/viewport_frames/`, `on/viewport_frames/`: original PNGs.
- `off/viewport_frames.csv`, `on/viewport_frames.csv`: actual simulation times,
  projected body position, true speed, range gap and phases for each frame.
- `comparison_viewport.mp4`: annotated side-by-side actual RTX camera captures.
  The main panels show complete frames; close-ups enlarge pixels from those
  same frames. No drone/obstacle geometry is resized.
- `comparison_viewport_preview.png`: composited preview.
- `result.json`, `trace.csv`, `popup_plan.json`: fresh outcomes and raw data.
- `comparison.json`: source/protocol/1 kHz pre-popup prefix checks for this pair.
- `reference_reproduction.json`: checks against archived `run-adKC9G` when present.
  A changed outcome or prefix needs review; old evidence is never overwritten.
- `viewport_capture.json`, `video_manifest.json`: capture/encoding status and hashes.

OFF uses original Jerry; ON uses native v5 plus the explicitly enabled bounded
retreat/rescan/0.2 m/s recovery cap. Both use the prior 0.8 m/s / 0.29 m appearance
profile, no random noise, unchanged PID and native C rules. OFF writes the world
schedule; ON uses it. No desired collision/completion is hardcoded into outcomes.

A visual goal ring and red 7 cm horizontal scoring-envelope ring have no
colliders. Labels retain the distinction between envelope overlap and measured
PhysX physical contact. OFF stops at overlap; the compositor visibly holds its
last captured frame after that time and never extrapolates a collision motion.
The terminal image is captured even if the event lies between 20 fps samples;
actual timestamps are retained, so the final encoded frame may add at most one
frame of display time. No recording success is claimed until the output exists.

Offline checks passed: original 18 alignment/recovery tests, five recording /
PNG-write checks, shell syntax, and a synthetic-image compositor encode/decode
smoke check (marked test-only, never delivered as Isaac evidence). The headless API follows NVIDIA's Isaac 5.1 event-driven SDG example. This
integration still requires the user's GPU/container preflight; offline tests
cannot validate RTX execution.

References:
- https://docs.isaacsim.omniverse.nvidia.com/5.1.0/replicator_tutorials/tutorial_replicator_isaac_snippets.html
- https://docs.isaacsim.omniverse.nvidia.com/5.1.0/replicator_tutorials/tutorial_replicator_getting_started.html

## Real-to-sim validation and additional hardware measurements

The present nine real braking logs suffice for fitting and comparing estimated
responses. New flying is not required merely to analyze or present them.
Physical stopping-distance validation requires external, time-aligned position
measurements: a fixed camera with calibrated scale and brake cue, or external
tracking such as Lighthouse. Earlier unsynchronized takeoff-to-stop tape totals
cannot validate brake-only travel. Use a small unloaded, empty-area campaign;
wind and popup repeats are not prerequisites. At 0.1/0.3/0.5 m/s, retain the same
3 s forward / 4 s zero sequence, actual initial speed, time origin and stop dwell.
Reserve new trials before tuning if an independent prospective claim is needed.
The original three held-out labels have already been inspected. No high-speed,
wind, payload flight or complete rerun of prior missions is required by this plan.
