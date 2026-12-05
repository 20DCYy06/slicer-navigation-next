#!/usr/bin/env python3
"""Summarize empirical stopping bounds for explicitly marked, matched real trials."""
import argparse
from collections import defaultdict
import csv
import math
from pathlib import Path
import sys


TRIAL = ("recording", "event")
CONDITIONS = ("profile", "ground", "load", "method")
MEASUREMENTS = (
    ("least_initial_v_mps", "initial_v", min),
    ("greatest_initial_v_mps", "initial_v", max),
    ("least_initial_w_rps", "initial_w", min),
    ("greatest_initial_w_rps", "initial_w", max),
    ("max_reference_to_mux_zero_s", "reference_to_mux_zero_s", max),
    ("max_mux_zero_to_mcu_echo_s", "mcu_zero_delay_s", max),
    ("max_confirmed_after_reference_s", "confirmed_after_reference_s", max),
    ("max_brake_arc_m", "brake_arc_m", max),
    ("max_mux_zero_arc_m", "coast_arc_m", max),
    ("max_lateral_excursion_m", "brake_lateral_excursion_m", max),
    ("max_yaw_excursion_deg", "brake_yaw_excursion_deg", max),
)
OPTIONAL = (
    ("min_linear_80_to_20_decel_mps2", "v_effective_decel", min),
    ("min_angular_80_to_20_decel_rps2", "w_effective_decel", min),
    ("max_reference_to_v_80_s", "v_to_80_delay_s", max),
    ("max_reference_to_w_80_s", "w_to_80_delay_s", max),
)


def table(path, required):
    with path.open(newline="") as file:
        reader = csv.DictReader(file)
        if not set(required).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path}: expected columns {', '.join(required)}")
        return list(reader)


def trial_key(row):
    return tuple(row[key].strip() for key in TRIAL)


def finite(value):
    try:
        return math.isfinite(float(value))
    except (ValueError, TypeError):
        return False


def labeled_groups(rows, labels):
    events = {}
    for row in rows:
        key = trial_key(row)
        if key in events:
            raise ValueError(f"duplicate measured event: {key}")
        events[key] = row
    groups = defaultdict(list)
    rejected = {}
    labeled = set()
    for label in labels:
        key = trial_key(label)
        if key in labeled:
            raise ValueError(f"duplicate trial annotation: {key}")
        labeled.add(key)
        row = events.get(key)
        if row is None:
            raise ValueError(f"trial annotation has no measured event: {key}")
        conditions = tuple(label[field].strip() for field in CONDITIONS)
        if not all(conditions) or label["method"] not in ("hold", "natural"):
            raise ValueError(f"trial {key} needs profile, ground, load and hold/natural method")
        if row.get("drive_profile") and row["drive_profile"] != label["profile"]:
            raise ValueError(f"trial {key} profile differs from recorded drive_profile")
        if not all(row.get(key) for key in ("source_revision", "motion_sha256")):
            rejected[key] = "missing release or effective motion identity"
        elif row.get("kind") != "pulse" or row.get("brake_method") != label["method"]:
            rejected[key] = "recorded stop method differs from trial annotation"
        elif row.get("complete") != "True" or row.get("guard_limited_during_brake") != "False":
            rejected[key] = "incomplete trace or Guard intervened"
        elif row.get("initial_steady") != "True":
            rejected[key] = "no steady pre-stop estimate"
        elif not all(finite(row.get(field)) for _, field, _ in MEASUREMENTS):
            rejected[key] = "missing or nonfinite measurement"
        else:
            # Match recorded software and effective configuration as well as the
            # operator's annotated field conditions and signed pulse.
            group = (*conditions, *(row[key] for key in ("source_revision", "motion_sha256", "pulse_v", "pulse_w")))
            groups[group].append(row)
    return groups, rejected


def bounds(groups, repetitions):
    for key, rows in sorted(groups.items()):
        names = (*CONDITIONS, "source_revision", "motion_sha256", "pulse_v", "pulse_w")
        row = dict(zip(names, key))
        row["samples"] = len(rows)
        row["state"] = "matched_real_repeats" if len(rows) >= repetitions else "insufficient_repeats"
        if len(rows) >= repetitions:
            for name, source, reducer in (*MEASUREMENTS, *OPTIONAL):
                values = [sample.get(source) for sample in rows]
                if all(map(finite, values)):
                    row[name] = round(reducer(map(float, values)), 6)
        yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path, help="CSV produced by analyze.py --mode pulse")
    parser.add_argument("trials", type=Path, help="CSV with operator-confirmed real trials")
    parser.add_argument("--repetitions", type=int, default=3)
    args = parser.parse_args()
    if args.repetitions < 2:
        parser.error("at least two repeated real trials are needed")
    try:
        rows = table(args.measurements, TRIAL)
        labels = table(args.trials, (*TRIAL, *CONDITIONS))
        groups, rejected = labeled_groups(rows, labels)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    for key, reason in rejected.items():
        print(f"excluded {key[0]}/{key[1]}: {reason}", file=sys.stderr)
    if not groups:
        print("No annotated real trials have complete, steady braking evidence.", file=sys.stderr)
    fields = (*CONDITIONS, "source_revision", "motion_sha256", "pulse_v", "pulse_w", "samples", "state",
              *(name for name, _, _ in (*MEASUREMENTS, *OPTIONAL)))
    writer = csv.DictWriter(sys.stdout, fieldnames=fields)
    writer.writeheader()
    writer.writerows(bounds(groups, args.repetitions))


if __name__ == "__main__":
    main()
