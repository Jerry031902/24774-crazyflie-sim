# Native Safety v5

> **Provenance, 2026-12-07.** The navigator copy was refreshed to Jerry revision
> `dd855ee74ca6e093b54c3986e2536fa7b4466f95`. This combination with native Safety v5
> has not flown. The November 29 hardware evidence was recorded with navigator
> `0d2f13821e44772fd0aaf60954062a17d19f2cae`.

Start with [the project and LLM handoff](../../docs/SAFETY_PROJECT_HANDOFF.md).

OFF/ON use the same task and
PID command interface, dSweep=0.3 m, cruise/follow=0.1 m/s, height=0.3 m.
ON adds forward-distance braking and consumer-frame age protection. It is a
rule filter, not CBF. Python configures and logs; it is not the flight control loop.

The latest evidence includes three completed clean flights per mode (plus one ON
startup-ack error), three expected stale-input landings, and two completed fan
flights per mode (plus one ON boundary landing before navigation).
Completed clean-flight means are OFF 64.055s / ON 65.126s. Fan trials have not
shown an OFF-collision / ON-success contrast. See the handoff and complete
attempt ledger; incomplete attempts are retained.

## Offline validation

```bash
real/.venv/bin/python -m pip install -r real/jerry_native_pair/requirements-analysis.txt
real/.venv/bin/python -m unittest discover -s real/jerry_native_pair/tests -p 'test_*.py' -v
real/.venv/bin/python real/jerry_native_pair/analyze_recorded_pair.py
real/.venv/bin/python real/jerry_native_pair/analyze_campaign.py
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
