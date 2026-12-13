#!/usr/bin/env python3
"""Read navigation or Guard pulse bags and measure the zero-command stopping envelope."""
import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from statistics import median
import sys

import rosbag
from yaml import safe_load


MOVE_BASE = "/ugv/internal/move_base"
TEB = f"{MOVE_BASE}/TebLocalPlannerROS"
DWA = f"{MOVE_BASE}/DWAPlannerROS"  # Historical field recordings
NAV = "/ugv/navigate"
TOPICS = {
    f"{NAV}/goal": "goal", f"{NAV}/feedback": "feedback", f"{NAV}/result": "result",
    f"{MOVE_BASE}/GlobalPlanner/plan": "global",
    f"{TEB}/local_plan": "local", f"{TEB}/command": "teb",
    f"{DWA}/local_plan": "local", f"{DWA}/command": "dwa",
    f"{MOVE_BASE}/unrouted_cmd_vel": "raw",
    "/ugv/cmd_vel/mission": "mission", "/ugv/internal/nav_velocity": "nav",
    "/ugv/internal/body_velocity": "mux", "/ugv/internal/mcu_feedback": "mcu",
    "/ugv/internal/driver_status": "driver", "/ugv/internal/base_status": "base",
    "/ugv/status": "public", "/lio/odom": "lio", "/odom": "odom",
    "/ugv/internal/wheel_odom": "wheel",
}


class Stream:
    def __init__(self, samples=()):
        self.samples = sorted(samples, key=lambda sample: sample[0])
        self.times = [t for t, _ in self.samples]

    def at(self, time):
        index = bisect_right(self.times, time)
        return self.samples[index - 1] if index else (None, None)

    def between(self, start, end):
        return self.samples[bisect_left(self.times, start):bisect_right(self.times, end)]


@dataclass
class Event:
    label: str
    start: float
    end: float
    near: float
    stopping: float
    reference: str
    goal_xy: tuple = ()
    result: object = None


def header_time(message, received):
    header = getattr(message, "header", None)
    return header.stamp.to_sec() if header and not header.stamp.is_zero() else received


def read_bag(path):
    data = defaultdict(list)
    with rosbag.Bag(str(path)) as bag:
        start = bag.get_start_time()
        end = bag.get_end_time() - start
        for topic, message, receipt in bag.read_messages(topics=list(TOPICS)):
            data[TOPICS[topic]].append((header_time(message, receipt.to_sec()) - start, message))
    return {name: Stream(data[name]) for name in dict.fromkeys(TOPICS.values())}, end


def twist(message):
    if message is None:
        return None, None
    velocity = getattr(message, "twist", message)
    velocity = getattr(velocity, "twist", velocity)
    return velocity.linear.x, velocity.angular.z


def moving(message):
    return twist(message) != (0., 0.)


def navigation_events(data, end):
    goals = data["goal"].samples
    terminal = {record.status.goal_id.id: (time, record.result) for time, record in data["result"].samples}
    by_goal = defaultdict(list)
    for time, record in data["feedback"].samples:
        by_goal[record.status.goal_id.id].append((time, record.feedback))
    for index, (began, record) in enumerate(goals):
        goal = record.goal
        goal_id = record.goal_id.id
        next_goal = goals[index + 1][0] if index + 1 < len(goals) else end
        finished, result = terminal.get(goal_id, (next_goal, None))
        samples = by_goal[goal_id]
        near = next((t for t, f in samples if f.remaining_distance_valid and f.remaining_distance_m <= 1.), None)
        stopping = next((t for t, f in samples if f.phase == f.STOPPING), None)
        point = goal.local_target.pose.position
        goal_xy = (point.x, point.y) if goal.mode == goal.LOCAL_POSE else ()
        yield Event(f"goal-{index + 1}", began, finished, near, stopping, "navigation", goal_xy, result)


def pulse_events(data, end):
    requests = data["mission"].samples
    starts = []
    was_moving = False
    for time, request in requests:
        is_moving = moving(request)
        if is_moving and not was_moving:
            starts.append(time)
        was_moving = is_moving
    for index, began in enumerate(starts):
        finished = starts[index + 1] if index + 1 < len(starts) else end
        yield Event(f"pulse-{index + 1}", began, finished, None, None, "pulse")


def zero_edge(data, event):
    commands = data["mux"].between(event.start, event.end)
    if not commands or moving(commands[-1][1]):
        return None, (None, None)
    for index in range(len(commands) - 2, -1, -1):
        if moving(commands[index][1]):
            return commands[index + 1][0], commands[index]
    return None, (None, None)


def xy(pose):
    return pose.position.x, pose.position.y


def xyz_yaw(pose):
    orientation = pose.orientation
    yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                     1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
    return *xy(pose), yaw


def pose_at(stream, time):
    before, left = stream.at(time)
    if left is None:
        return None
    start = xyz_yaw(left.pose.pose)
    if before == time:
        return start
    index = bisect_right(stream.times, time)
    if index >= len(stream.times):
        return None
    after, right = stream.samples[index]
    if after - before > .25:
        return None
    a, b, heading = xyz_yaw(right.pose.pose)
    weight = (time - before) / (after - before)
    return (start[0] + weight * (a - start[0]), start[1] + weight * (b - start[1]),
            start[2] + weight * math.remainder(heading - start[2], math.tau))


def travel(stream, start, end):
    origin = pose_at(stream, start)
    target = pose_at(stream, end)
    if origin is None or target is None:
        return {}
    middle = [(t, xyz_yaw(message.pose.pose)) for t, message in stream.between(start, end) if start < t < end]
    points = [(start, origin), *middle, (end, target)]
    if any(tb - ta > .25 for (ta, _), (tb, _) in zip(points, points[1:])):
        return {}
    steps = [(math.dist(a[:2], b[:2]), math.remainder(b[2] - a[2], math.tau))
             for (_, a), (_, b) in zip(points, points[1:])]
    dx, dy = target[0] - origin[0], target[1] - origin[1]
    cos_yaw, sin_yaw = math.cos(origin[2]), math.sin(origin[2])
    yaw_offset = yaw_excursion = lateral_excursion = 0.
    for (_, point), (_, yaw_step) in zip(points[1:], steps):
        yaw_offset += yaw_step
        yaw_excursion = max(yaw_excursion, abs(yaw_offset))
        x, y = point[0] - origin[0], point[1] - origin[1]
        lateral_excursion = max(lateral_excursion, abs(-x*sin_yaw + y*cos_yaw))
    return {
        "net_m": math.dist(origin[:2], target[:2]),
        "arc_m": sum(step[0] for step in steps),
        "forward_m": dx*cos_yaw + dy*sin_yaw,
        "lateral_m": -dx*sin_yaw + dy*cos_yaw,
        "lateral_excursion_m": lateral_excursion,
        "yaw_net_deg": math.degrees(sum(step[1] for step in steps)),
        "yaw_travel_deg": math.degrees(sum(abs(step[1]) for step in steps)),
        "yaw_excursion_deg": math.degrees(yaw_excursion),
    }


def path_points(message):
    return [xy(stamped.pose) for stamped in message.poses] if message is not None else []


def path_metrics(data, time, goal):
    plan_stamp, plan = data["global"].at(time)
    _, preceding = data["public"].at(time)
    points = path_points(plan)
    if not goal or len(points) < 2 or math.dist(points[-1], goal) > .05:
        return {}
    if (preceding is None or not preceding.pose_valid or
            plan.header.frame_id != preceding.pose.header.frame_id):
        return {}
    x, y = xy(preceding.pose.pose)
    path_tail = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    nearest = (float("inf"), path_tail)
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        segment = math.hypot(dx, dy)
        if not segment:
            continue
        along = min(1., max(0., ((x-ax)*dx + (y-ay)*dy) / segment**2))
        nearest = min(nearest, (math.hypot(x-ax-along*dx, y-ay-along*dy), path_tail-along*segment))
        path_tail -= segment
    return {"global_arc_m": nearest[1], "global_cross_track_m": nearest[0],
            "global_age_s": time - plan_stamp, "goal_distance_m": math.dist((x, y), goal)}


def phase_measurement(data, time, goal):
    fields = path_metrics(data, time, goal)
    _, local = data["local"].at(time)
    points = path_points(local)
    if points:
        fields["local_rollout_arc_m"] = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    for name in ("teb", "dwa", "raw", "mux", "odom", "wheel"):
        stamp, message = data[name].at(time)
        if message is not None:
            fields[f"{name}_v"], fields[f"{name}_w"] = twist(message)
            fields[f"{name}_age_s"] = time - stamp
    status_name = "driver" if data["driver"].samples else "base"
    _, status = data[status_name].at(time)
    if status is not None and status.velocity_valid:
        fields["driver_v"], fields["driver_w"] = twist(status.velocity)
    measured = list(mcu_samples(data, time-.25, time))
    if measured:
        _, values = measured[-1]
        (fields["mcu_v"], fields["mcu_w"],
         fields["mcu_target_v"], fields["mcu_target_w"], _) = values
    return fields


def mcu_samples(data, start, end):
    previous_tick = None
    for time, array in data["mcu"].between(start, end):
        telemetry = next((status for status in array.status if status.name == "C30D telemetry"), None)
        if telemetry is None:
            continue
        values = {pair.key: pair.value for pair in telemetry.values}
        tick = values.get("body_mcu_tick_us")
        if values.get("body_fresh") != "True" or not tick or previous_tick == tick:
            continue
        previous_tick = tick
        fields = ("body_vx_mps", "body_wz_rps", "body_target_vx_mps",
                  "body_target_wz_rps", "wheel_command_ack_seq")
        try:
            yield time, tuple(float(values[key]) for key in fields)
        except (ValueError, KeyError):
            continue


def falling_crossing(samples, limit, earliest):
    for (ta, va), (tb, vb) in zip(samples, samples[1:]):
        if tb >= earliest and 0. < tb-ta <= .15 and va > limit >= vb:
            crossing = ta + (tb-ta) * (va-limit) / (va-vb)
            if crossing >= earliest:
                return crossing
    return None


def stop_response(telemetry, anchor, profile, requested):
    """Separate the measured speed fall from the Driver's stillness dwell."""
    before = [(t, values) for t, values in telemetry if anchor-.5 <= t < anchor]
    if len(before) < 2:
        return {}
    coverage = before[-1][0]-before[0][0]
    result = {"initial_speed_samples": len(before), "initial_speed_window_s": coverage}
    steady = len(before) >= 5 and coverage >= .35 and anchor-before[-1][0] <= .12
    for index, (axis, limit_name) in enumerate((("v", "stop_linear_mps"), ("w", "stop_angular_rps"))):
        values = [sample[index] for _, sample in before]
        speed = median(values)
        span = max(values)-min(values)
        result.update({f"initial_{axis}": speed, f"initial_{axis}_span": span})
        noise = profile.get(limit_name)
        if noise is None:
            steady = False
            continue
        steady &= span <= max(noise, .10*abs(speed))
        if requested is not None:
            commanded = requested[index]
            steady &= (abs(speed) <= noise if commanded == 0. else speed * commanded > 0. and abs(speed) > 2*noise)
        if abs(speed) <= 2*noise:
            continue
        samples = [(t, math.copysign(1., speed)*sample[index]) for t, sample in telemetry if t >= anchor-.12]
        fast = falling_crossing(samples, .80*abs(speed), anchor)
        slow = None if fast is None else falling_crossing(samples, .20*abs(speed), fast)
        if fast is not None and slow is not None and slow > fast:
            result.update({f"{axis}_to_80_delay_s": fast-anchor, f"{axis}_to_20_delay_s": slow-anchor,
                           f"{axis}_effective_decel": .60*abs(speed)/(slow-fast)})
    result["initial_steady"] = bool(steady)
    return result


def braking_reference(data, event, zero, stop_source):
    if event.reference != "pulse":
        return zero, "navigation"
    if stop_source == "Hold":
        return zero, "hold"
    if stop_source != "pulse":
        return zero, "guard"
    # A natural stop starts when the operator's pulse first asks for zero, before
    # the Mux finishes its normal ramp down.
    for time, command in data["mission"].between(event.start, zero):
        if not moving(command):
            return time, "natural"
    return zero, "unknown"


def analyze(path, data, event, profile):
    row = {"recording": path.parent.name, "event": event.label, "kind": event.reference}
    if event.reference == "pulse":
        _, requested = data["mission"].at(event.start)
        row["pulse_v"], row["pulse_w"] = twist(requested)
    for name, value in (("last_1m", event.near), ("stopping", event.stopping)):
        if value is not None:
            row[f"{name}_t_s"] = value - event.start
            row.update({f"{name}_{key}": v for key, v in phase_measurement(data, value, event.goal_xy).items()})
    if event.result is not None:
        row.update(result_code=event.result.code, result_stopped=event.result.stopped,
                   result_stop_valid=event.result.stop_valid,
                   result_reason=event.result.reason,
                   result_position_error_m=event.result.position_error_m
                   if event.result.position_error_valid else None)
    zero, (command_time, command) = zero_edge(data, event)
    if zero is None:
        row.update(complete=False, stop_source="no final zero edge recorded")
        return row

    row.update(mux_zero_t_s=zero-event.start, last_mux_age_s=zero-command_time)
    row["last_mux_v"], row["last_mux_w"] = twist(command)
    row.update({f"zero_{key}": v for key, v in phase_measurement(data, zero, event.goal_xy).items()})
    nearby_base = [status for _, status in data["base"].between(zero-.075, zero+.10)]
    hard_stop = next((status.reason for status in nearby_base if status.reason.startswith("HARD_STOP")), "")
    if hard_stop:
        row["stop_source"] = hard_stop
    elif any(status.hold for status in nearby_base):
        row["stop_source"] = "Hold"
    else:
        row["stop_source"] = event.reference

    anchor, method = braking_reference(data, event, zero, row["stop_source"])
    row.update(brake_method=method, brake_reference_t_s=anchor-event.start,
               reference_to_mux_zero_s=zero-anchor)
    telemetry = list(mcu_samples(data, anchor-.65, min(event.end, zero+3.)))
    pre = next(((t, values) for t, values in reversed(telemetry) if t <= zero), None)
    echo = next(((t, values) for t, values in telemetry if t >= zero and values[2:4] == (0., 0.)), None)
    if pre is not None:
        row.update(pre_mcu_v=pre[1][0], pre_mcu_w=pre[1][1],
                   pre_mcu_target_v=pre[1][2], pre_mcu_target_w=pre[1][3],
                   pre_mcu_ack=int(pre[1][4]))
    if pre is not None and echo is not None and pre[1][2:4] != (0., 0.):
        row.update(mcu_zero_delay_s=echo[0]-zero, mcu_echo_v=echo[1][0], mcu_echo_w=echo[1][1],
                   mcu_echo_ack=int(echo[1][4]))
    stop_stream = "driver" if data["driver"].samples else "base"
    row["driver_observation"] = stop_stream
    stopped = next((t for t, status in data[stop_stream].between(zero, event.end)
                    if status.stop_valid and status.stopped), None)
    if stopped is not None:
        row["confirmed_after_mux_s"] = stopped-zero
        row["confirmed_after_reference_s"] = stopped-anchor
        coast = travel(data["lio"], zero, stopped)
        row.update({f"coast_{key}": value for key, value in coast.items()})
        response = travel(data["lio"], anchor, stopped) if anchor != zero else coast
        row.update({f"brake_{key}": value for key, value in response.items()})
        if "mcu_zero_delay_s" in row and echo[0] <= stopped:
            row.update({f"mcu_coast_{key}": value for key, value in travel(data["lio"], echo[0], stopped).items()})
        if event.near is not None and event.near <= zero:
            row.update({f"approach_{key}": value for key, value in travel(data["lio"], event.near, zero).items()})

    if event.reference == "pulse":
        window = [values[0:2] for t, values in telemetry if zero-.5 <= t < zero]
        if window:
            row["prezero_speed_span_v"] = max(p[0] for p in window) - min(p[0] for p in window)
            row["prezero_speed_span_w"] = max(p[1] for p in window) - min(p[1] for p in window)
            row["prezero_speed_samples"] = len(window)
    requested = (row["pulse_v"], row["pulse_w"]) if event.reference == "pulse" else None
    row.update(stop_response(telemetry, anchor, profile, requested))
    row["guard_limited_during_brake"] = any(
        status.reason.startswith(("HARD_STOP", "SOFT_CAP"))
        for _, status in data["base"].between(max(event.start, anchor-.5), stopped or zero)
    )
    row["complete"] = "coast_net_m" in row and "mcu_zero_delay_s" in row
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", type=Path, nargs="+")
    parser.add_argument("--mode", choices=("navigation", "pulse"), default="navigation")
    args = parser.parse_args()
    rows = []
    for path in args.bags:
        data, end = read_bag(path)
        events = navigation_events(data, end) if args.mode == "navigation" else pulse_events(data, end)
        profile_path = path.with_name("motion.yaml")
        profile_raw = profile_path.read_bytes() if profile_path.exists() else b""
        profile = safe_load(profile_raw) or {}
        identity_path = path.with_name("run.json")
        identity = json.loads(identity_path.read_text()) if identity_path.exists() else {}
        for event in events:
            row = analyze(path, data, event, profile)
            row["source_revision"] = identity.get("source_revision", "")
            row["drive_profile"] = identity.get("drive_profile", "")
            row["motion_sha256"] = hashlib.sha256(profile_raw).hexdigest() if profile_raw else ""
            for key in ("max_linear_mps", "max_angular_rps", "linear_acceleration_mps2",
                        "angular_acceleration_rps2", "normal_decel_mps2", "stop_window_s"):
                if key in profile:
                    row[key] = profile[key]
            row["calibration"] = "uncalibrated"
            rows.append(row)
    if not rows:
        parser.error(f"no {args.mode} events found in the provided bags")
    keys = list(dict.fromkeys(key for row in rows for key in row))
    writer = csv.DictWriter(sys.stdout, fieldnames=keys)
    writer.writeheader()
    writer.writerows({key: round(value, 6) if isinstance(value, float) else value
                      for key, value in row.items()} for row in rows)


if __name__ == "__main__":
    main()
