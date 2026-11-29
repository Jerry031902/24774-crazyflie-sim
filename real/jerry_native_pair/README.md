# Native Safety v5

Start with [the project and LLM handoff](../../docs/SAFETY_PROJECT_HANDOFF.md).

This branch preserves Jerry's onboard navigator at revision
`0d2f13821e44772fd0aaf60954062a17d19f2cae`. OFF/ON use the same task and
PID command interface, dSweep=0.3 m, cruise/follow=0.1 m/s, height=0.3 m.
ON adds forward-distance braking and consumer-frame age protection. It is a
rule filter, not CBF. Python configures and logs; it is not the flight control loop.

The recorded 2026-11-29 v5 ON single-box mission completed in about 63.9 s,
with one Safety intervention and one Jerry scan request. The earlier OFF
mission completed in about 67.6 s. This is preliminary evidence from different
firmware builds, not a repeated same-build equivalence experiment or a wind result.

## Offline validation

```bash
real/.venv/bin/python -m pip install -r real/jerry_native_pair/requirements-analysis.txt
real/.venv/bin/python -m unittest discover -s real/jerry_native_pair/tests -p 'test_front_only.py' -v
real/.venv/bin/python real/jerry_native_pair/analyze_recorded_pair.py
```

## Build and manual flight entry

Initialize submodules and install the ARM GCC toolchain as described in
`apps/wedgebug/README.md`. Build does not connect or flash:

```bash
git submodule update --init --recursive
bash real/jerry_native_pair.sh build
```

For manual flashing, remove propellers and close other radio clients first.
These are separate operator actions; no test or analysis script flies:

```bash
bash real/jerry_native_pair.sh flash
bash real/jerry_native_pair.sh connect
bash real/jerry_native_pair.sh dry
bash real/jerry_native_pair.sh clear
bash real/jerry_native_pair.sh off 1
bash real/jerry_native_pair.sh on 1
```

Set `CF_URI` to choose another aircraft. Jerry's start prompt and Ctrl+C landing
remain. See the handoff for fan/freeze commands, geometry, limitations, and the
distinction between completed and contact-free.

Only curated historical raw logs belong in `evidence/`. New local flight logs
go to ignored `real/data/`; build products go to ignored `build/`.
