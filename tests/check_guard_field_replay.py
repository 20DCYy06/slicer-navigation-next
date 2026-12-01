#!/usr/bin/env python3
"""Replay both Guards against the recorded inputs to each field Mux tick."""

import argparse
from collections import Counter, OrderedDict, defaultdict, deque
import csv
import math
from pathlib import Path
import sys
from time import perf_counter

import rosbag
from tf.transformations import euler_from_quaternion
import yaml

from check_guard_ablation import load_guard


DEBUG = "/ugv/internal/guard_debug"
BODY = "/ugv/internal/body_velocity"
GRID = "/ugv/internal/move_base/local_costmap/costmap"
STATUS = "/ugv/internal/base_status"
ZERO = (0., 0.)
CHECKS = ("observed", "requested", "in_flight", "output", "transition")
DECISIONS = ("clear", "cap", "hard", "stale")
RESULT_KEYS = ("v_mps", "w_radps", "decision", "reason", "trigger", "elapsed_ms",
               *(f"{name}_{field}" for name in CHECKS for field in ("cause", "distance_m", "braking_m")))


def yaw(rotation):
    return euler_from_quaternion((rotation.x, rotation.y, rotation.z, rotation.w))[2]


def window_arg(text):
    try:
        name, start, end = text.split(":")
        start, end = float(start), float(end)
        if name and 0 <= start < end < math.inf:
            return name, start, end
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("expected NAME:START:END in seconds from the bag start")


def decision(reason):
    if reason.startswith("HARD_STOP SENSOR_STALE"):
        return "stale"
    if reason.startswith("HARD_STOP"):
        return "hard"
    if reason.startswith("SOFT_CAP"):
        return "cap"
    return "clear"


class Replay:
    def __init__(self, root, index, settings):
        self.code, _ = load_guard(root, index)
        self.guard = self.code.MotionGuard(self.code.MotionLimits(settings))

    def reset_sample(self):
        reset = getattr(self.guard, "reset", None)
        if reset is not None:
            reset()

    def check(self, request, previous, dt, pose, observed, grid, grid_stamp, stale_reason):
        trace = self.code.GuardTrace()
        started = perf_counter()
        if stale_reason:
            output, reason = self.guard.sensor_stale(stale_reason)
        else:
            output, reason = self.guard.command(request, previous, dt, pose, observed, grid, grid_stamp, trace)
        result = dict(v_mps=output[0], w_radps=output[1], reason=reason, decision=decision(reason),
                      trigger=trace.trigger, elapsed_ms=(perf_counter() - started) * 1000.)
        for name, sweep in trace.checks.items():
            result.update({f"{name}_cause": sweep.cause or "none", f"{name}_distance_m": sweep.distance_m,
                           f"{name}_braking_m": sweep.braking_distance_m})
        return result


def recorded_ticks(bag, period, windows):
    grids = OrderedDict()
    transforms = deque(maxlen=64)
    body = deque(maxlen=32)
    status = None
    start = bag.get_start_time()
    for topic, msg, _ in bag.read_messages(topics=(DEBUG, BODY, GRID, STATUS, "/tf")):
        if topic == GRID:
            info = msg.info
            grids[msg.header.stamp.to_sec()] = msg.header.frame_id, dict(
                origin=(info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation)),
                resolution=info.resolution, width=info.width, height=info.height, data=msg.data)
            if len(grids) > 16:
                grids.popitem(last=False)
        elif topic == "/tf":
            for transform in msg.transforms:
                if transform.child_frame_id == "base_link":
                    translation = transform.transform.translation
                    transforms.append((transform.header.stamp.to_sec(), transform.header.frame_id,
                                       (translation.x, translation.y, yaw(transform.transform.rotation))))
        elif topic == BODY:
            body.append((msg.header.stamp.to_sec(), (msg.twist.linear.x, msg.twist.angular.z)))
        elif topic == STATUS:
            status = msg
        elif msg.status:
            yield extract_tick(msg, grids, transforms, body, status, period, windows, start)


def extract_tick(msg, grids, transforms, body, status, period, windows, start):
    diagnostic = msg.status[0]
    values = {pair.key: pair.value for pair in diagnostic.values}
    stamp = msg.header.stamp.to_sec()
    offset = stamp - start
    scene = next((name for name, low, high in windows if low <= offset < high), "other")
    request = tuple(float(values[f"requested_{key}"]) for key in ("v_mps", "w_radps"))
    actual = tuple(float(values[f"output_{key}"]) for key in ("v_mps", "w_radps"))
    held = bool(status and status.hold)
    row = dict(t_s=offset, scene=scene, source=values["source"], phase=values["phase"], hold=held,
               request_v_mps=request[0], request_w_radps=request[1], recorded_v_mps=actual[0],
               recorded_w_radps=actual[1], recorded_reason=diagnostic.message,
               recorded_decision=decision(diagnostic.message), recorded_trigger=values.get("trigger", ""),
               recorded_ms=float(values["elapsed_ms"]))
    if row["phase"] != "evaluated":
        return row, None

    # Mux timestamps the sent result after the check. Use the logged Guard
    # runtime to approximate the time of its latest-TF lookup and limiter tick.
    started = stamp - row["recorded_ms"] / 1000.
    previous_stamp, previous = max((item for item in body if item[0] < stamp),
                                   default=(math.nan, ZERO))
    dt = min(period, max(0., started - previous_stamp))
    row.update(dt_s=dt, previous_v_mps=previous[0], previous_w_radps=previous[1])

    if row["recorded_decision"] == "stale":
        stale_reason = diagnostic.message.partition("(")[2][:-1]
        return row, (request, previous, dt, None, None, None, None, stale_reason)
    grid_stamp = float(values["costmap_stamp_s"])
    frame, local_grid = grids.get(grid_stamp, (None, None))
    candidates = (item for item in transforms if item[0] <= started and item[1] == frame)
    tf_stamp, _, pose = max(candidates, default=(math.nan, "", None))
    row.update(costmap_age_s=started - grid_stamp, tf_age_s=started - tf_stamp)
    if local_grid is None or pose is None or not math.isfinite(previous_stamp):
        row["missing"] = "costmap" if local_grid is None else "base_tf" if pose is None else "previous_output"
        return row, None
    observed = tuple(float(values[f"observed_check_{key}"]) for key in ("v_mps", "vy_mps", "w_radps"))
    row.update(pose_x_m=pose[0], pose_y_m=pose[1], pose_yaw_rad=pose[2], observed_v_mps=observed[0],
               observed_vy_mps=observed[1], observed_w_radps=observed[2])
    return row, (request, previous, dt, pose, observed, local_grid, grid_stamp, "")


def compare(bag, replays, writer, args):
    totals = defaultdict(Counter)
    last_owner = None
    for row, inputs in recorded_ticks(bag, args.period, args.window):
        counts = totals[row["scene"]]
        counts[row["phase"]] += 1
        counts["hold"] += row["hold"]
        owner = row["source"] if row["phase"] == "evaluated" else None
        if last_owner != owner:
            for replay in replays:
                replay.reset_sample()
        last_owner = owner
        if inputs is not None:
            baseline, candidate = (replay.check(*inputs) for replay in replays)
            counts["compared"] += 1
            recorded_distance = max(abs(baseline[key] - row[f"recorded_{key}"]) for key in ("v_mps", "w_radps"))
            counts["baseline_match"] += baseline["decision"] == row["recorded_decision"] and recorded_distance <= .002
            counts["candidate_moves_baseline_hard"] += (baseline["decision"] == "hard"
                                                         and (candidate["v_mps"], candidate["w_radps"]) != ZERO)
            for name, result in (("baseline", baseline), ("candidate", candidate)):
                row.update((f"{name}_{key}", value) for key, value in result.items())
                counts[f"{name}_{result['decision']}"] += 1
        elif row["phase"] == "evaluated":
            counts["missing"] += 1
            for replay in replays:
                replay.reset_sample()
        if row["phase"] != "skipped" or row["hold"]:
            writer.writerow(row)
    for scene, counts in totals.items():
        baseline = "/".join(str(counts[f"baseline_{key}"]) for key in DECISIONS)
        candidate = "/".join(str(counts[f"candidate_{key}"]) for key in DECISIONS)
        print(f"{scene} ticks={sum(counts[key] for key in ('evaluated', 'skipped', 'discarded'))} "
              f"hold={counts['hold']} compared={counts['compared']} missing={counts['missing']} "
              f"baseline_match={counts['baseline_match']} baseline={baseline} candidate={candidate} "
              f"candidate_moves_baseline_hard={counts['candidate_moves_baseline_hard']}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--motion", type=Path, help="recorded baseline motion YAML (default beside bag)")
    parser.add_argument("--candidate-motion", type=Path, help="candidate motion YAML (default recorded settings)")
    parser.add_argument("--window", type=window_arg, action="append", default=[])
    parser.add_argument("--period", type=float, default=.05, help="Mux period, seconds (default .05)")
    args = parser.parse_args()
    if not 0 < args.period < math.inf:
        parser.error("period must be finite and positive")
    motion = args.motion or args.bag.with_name("motion.yaml")
    candidate_motion = args.candidate_motion or motion
    replays = [Replay(root.resolve(), i, yaml.safe_load(settings.read_text()))
               for i, (root, settings) in enumerate(((args.baseline, motion), (args.candidate, candidate_motion)))]
    columns = ("t_s", "scene", "source", "phase", "hold", "missing", "dt_s", "costmap_age_s", "tf_age_s",
               "pose_x_m", "pose_y_m", "pose_yaw_rad", "observed_v_mps", "observed_vy_mps", "observed_w_radps",
               "request_v_mps", "request_w_radps", "previous_v_mps", "previous_w_radps", "recorded_v_mps",
               "recorded_w_radps", "recorded_decision", "recorded_reason", "recorded_trigger", "recorded_ms",
               *(f"{name}_{key}" for name in ("baseline", "candidate") for key in RESULT_KEYS))
    writer = csv.DictWriter(sys.stdout, fieldnames=columns, lineterminator="\n")
    writer.writeheader()
    print("baseline/candidate counts: clear/cap/hard/stale; baseline match uses decision and 0.002 output tolerance",
          file=sys.stderr)
    with rosbag.Bag(str(args.bag)) as bag:
        compare(bag, replays, writer, args)


if __name__ == "__main__":
    main()
