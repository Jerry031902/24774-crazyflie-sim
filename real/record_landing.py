#!/usr/bin/env python3
"""Record where a WedgeBug drone run really landed: a tape measurement from the goal mark.

The drone's own positions are its Flow-deck estimate, which drifts and under-counts
distance (about 5% at 0.5 m/s), so a tape measurement is the only true landing
position of a real run. Measure from the goal mark on the floor to the centre of
the drone (the Flow deck), along the mission axes:

    past   along the takeoff heading (mission +x in real/missions/*.json):
           + = beyond the goal, - = short of it
    right  across it, seen from the start looking at the goal:
           + = right of the goal, - = left (as compare_runs.py's landing close-up)

meta.json keeps the mission frame: dx_m = past, dy_m = mission +y = LEFT = -right.

wedgebug_mission.py asks for it after each flight. Use this script to add one to
an earlier run or to correct one; it is saved in the run's meta.json as
"landing_measured" and compare_runs.py reports it as the drone's landing error.

    python real/record_landing.py real/data/<run>               # asks
    python real/record_landing.py real/data/<run> 12 -3         # 12 cm past, 3 cm left
    python real/record_landing.py real/data/<run> 6in -1.5in    # inches: 6 in past, 1.5 in left
    python real/record_landing.py real/data/<run> --distance 13 # straight-line distance only
    python real/record_landing.py real/data/<run> --clear       # remove it

Lengths are cm unless they carry a unit: 6in, 6.5", 150mm. Saved in metres.

No cflib needed.
"""

import argparse
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import sys

STATE_NAVIGATE = 4  # wedgebug.state: NAVIGATE, ARRIVE, HOLD, LAND are 4..7
CM_PER = {"cm": 1.0, "mm": 0.1, "in": 2.54}
UNIT_NAMES = {"cm": "cm", "mm": "mm", "in": "in", "inch": "in", "inches": "in", '"': "in"}
LENGTH = re.compile(r'\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+))\s*(cm|mm|inches|inch|in|")?\s*', re.IGNORECASE)


def estimated_landing(directory):
    """(x, y) of the drone's estimate when it last logged a flying state, or None."""
    path = Path(directory) / "wb_state.csv"
    if not path.is_file():
        return None
    last = None
    with path.open(newline="") as file:
        for row in csv.DictReader(file):
            try:
                if float(row["wedgebug.state"]) >= STATE_NAVIGATE:
                    last = (float(row["wedgebug.x"]), float(row["wedgebug.y"]))
            except (KeyError, ValueError):
                continue
    return last


def measurement(goal, past_cm=None, right_cm=None, distance_cm=None):
    """meta.json entry, in metres: offsets from the goal (or only the distance) and the absolute position."""
    entry = {"method": "tape", "reference": "goal mark to the drone's centre", "goal": list(goal),
             "recorded_utc": datetime.now(timezone.utc).isoformat()}
    if distance_cm is not None:
        entry.update(dx_m=None, dy_m=None, x_m=None, y_m=None, distance_m=round(distance_cm / 100, 4))
    else:
        dx, dy = past_cm / 100, -right_cm / 100          # mission +y is left
        entry.update(dx_m=round(dx, 4), dy_m=round(dy, 4), x_m=round(goal[0] + dx, 4), y_m=round(goal[1] + dy, 4),
                     distance_m=round(math.hypot(dx, dy), 4))
    return entry


def parse_answer(text):
    """In cm: '12 -3' -> (12, -3, None); '6in 6.5in' or '6 6.5 in' -> (15.24, 16.51, None);
    '13' -> (None, None, 13); '' -> None. Raises ValueError otherwise."""
    text = text.replace(",", " ").strip()
    if not text:
        return None
    values, units, pos = [], set(), 0
    while pos < len(text):
        match = LENGTH.match(text, pos)
        if not match or match.end() == pos:
            raise ValueError(f"not a length: {text[pos:].split()[0]!r} (cm, or with a unit: 6in, 150mm)")
        values.append(float(match.group(1)))
        if match.group(2):
            units.add(UNIT_NAMES[match.group(2).lower()])
        pos = match.end()
    if len(units) > 1:
        raise ValueError("mixed units; give both in the same unit")
    unit = units.pop() if units else "cm"
    values = [v * CM_PER[unit] for v in values]
    if len(values) == 2:
        return values[0], values[1], None
    if len(values) == 1 and values[0] >= 0:
        return None, None, values[0]
    raise ValueError("give two numbers (past, right) or one distance >= 0")


def both(metres, sign=""):
    """'15.2 cm (6.0 in)'"""
    return f"{metres * 100:{sign}.1f} cm ({metres * 100 / CM_PER['in']:{sign}.1f} in)"


def side(left_m, text=None):
    """'34.3 cm (13.5 in) LEFT' from the mission +y offset; words, not a sign, so it cannot be misread."""
    text = text or both
    return "on the line" if abs(left_m) < 0.0005 else f"{text(abs(left_m))} {'LEFT' if left_m > 0 else 'RIGHT'}"


def describe(entry, estimate=None):
    if entry["dx_m"] is None:
        text = f"landed {both(entry['distance_m'])} from the goal (distance only)"
    else:
        text = (f"landed {both(entry['distance_m'])} from the goal: {both(entry['dx_m'], '+')} past, "
                f"{side(entry['dy_m'])}")
    if estimate is not None:
        gx, gy = entry["goal"]
        ex, ey = estimate[0] - gx, estimate[1] - gy
        text += (f"; its estimate said {math.hypot(ex, ey) * 100:.1f} cm ({ex * 100:+.1f} past, "
                 f"{side(ey, lambda m: f'{m * 100:.1f}')})")
    return text


def save(directory, entry):
    path = Path(directory) / "meta.json"
    meta = json.loads(path.read_text())
    if entry is None:
        meta.pop("landing_measured", None)
    else:
        meta["landing_measured"] = entry
    path.write_text(json.dumps(meta, indent=2, default=str) + "\n")


def goal_of(directory):
    meta = json.loads((Path(directory) / "meta.json").read_text())
    return tuple(meta["mission"]["targets"][-1])


def ask(directory):
    """Prompt for the measurement and save it; Enter (or Ctrl+C) skips. Returns the entry or None."""
    goal = goal_of(directory)
    print(f"\nTape-measure where it landed: from the goal mark ({goal[0]:g}, {goal[1]:g}) to the drone's centre.")
    while True:
        try:
            text = input("  PAST the goal (+) / short (-), then RIGHT (+) / LEFT (-) seen from the start;\n"
                         "  cm or inches: '12 -3' = 12 cm past, 3 cm left; '6in -1.5in';\n"
                         "  one number = straight-line distance only; Enter = skip: ")
        except (EOFError, KeyboardInterrupt):
            print("\n  not recorded (add it later: python real/record_landing.py " f"{directory})")
            return None
        try:
            answer = parse_answer(text)
        except ValueError as error:
            print(f"  {error}; try again")
            continue
        if answer is None:
            print(f"  not recorded (add it later: python real/record_landing.py {directory})")
            return None
        entry = measurement(goal, *answer)
        save(directory, entry)
        print("  " + describe(entry, estimated_landing(directory)))
        return entry


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run", type=Path, help="Run folder, e.g. real/data/20261204T211347Z_wedgebug_straight")
    p.add_argument("past", nargs="?", help="Past the goal (+) or short of it (-): cm, or e.g. 6in")
    p.add_argument("right", nargs="?", help="Right (+) or left (-) of the goal, seen from the start: cm, or -1.5in")
    p.add_argument("--distance", metavar="LENGTH", help="Straight-line distance only, when no direction")
    p.add_argument("--clear", action="store_true", help="Remove the recorded measurement")
    argv = sys.argv[1:] if argv is None else argv
    # '-1.5in' would read as an option: a leading space keeps a negative length positional
    args = p.parse_args([f" {a}" if re.match(r"-[\d.]", a) else a for a in argv])
    if not (args.run / "meta.json").is_file():
        p.error(f"{args.run} has no meta.json")
    if args.clear:
        save(args.run, None)
        print("removed")
        return 0
    given = [v is not None for v in (args.past, args.right)]
    try:
        if args.distance is not None:
            answer = parse_answer(args.distance)
            if any(given) or answer is None or answer[2] is None:
                p.error("--distance takes one length >= 0 and no PAST RIGHT")
            entry = measurement(goal_of(args.run), distance_cm=answer[2])
        elif all(given):
            answer = parse_answer(f"{args.past} {args.right}")
            if answer is None or answer[0] is None:
                p.error("give PAST and RIGHT as two lengths")
            entry = measurement(goal_of(args.run), answer[0], answer[1])
        elif any(given):
            p.error("give both PAST and RIGHT (or --distance)")
        else:
            return 0 if ask(args.run) is not None else 1
    except ValueError as error:
        p.error(str(error))
    save(args.run, entry)
    print(describe(entry, estimated_landing(args.run)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
