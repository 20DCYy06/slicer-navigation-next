"""Closed-loop benchmark from retained scan observations, using real planner plugins."""
import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np

from mission import FrontierTargets
from worlds import Simulator, WORLDS, WORLDS_HOLDOUT


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def observed_goal(sim, goal):
    x = math.floor((goal[0]-sim.x0)/sim.resolution)
    y = math.floor((goal[1]-sim.y0)/sim.resolution)
    return (0 <= x < sim.observed.shape[1] and 0 <= y < sim.observed.shape[0]
            and sim.observed[y,x] == 0)


def evaluate(world, kind, folder, horizon):
    if kind in ('teb', 'dwa'):
        from ros1_runner import Session
    else:
        from nav2_runner import Session
    sim = Simulator(world)
    frontier = FrontierTargets()
    target = None
    events = []
    samples = []
    control_ms, plan_ms, cycle_ms = [], [], []
    goal = world.goal
    stall_since = 0.
    closest = math.inf
    no_direct_until = 0.
    rss_kib, cpu_s = 0, 0.
    status = 'time_limit'
    reverse_used = forward_since_reverse = 0.
    reverse_limit_count = 0
    last_path = []
    started = time.monotonic()
    folder.mkdir(parents=True, exist_ok=True)
    with Session(folder, kind=kind, xy_tol=world.xy_tol, yaw_tol=world.yaw_tol) as worker:
        for tick in range(int(horizon * 10)):
            t = tick / 10
            cycle_start = time.monotonic()
            refresh = tick % 4 == 0 or target is None
            if refresh:
                sim.observe()
            grid = sim.costmap() if refresh else None
            planning = tick % 15 == 0
            def request(p, force):
                nonlocal grid, rss_kib, cpu_s, last_path
                output = worker.step(grid, sim.resolution, sim.x0, sim.y0, sim.pose, sim.velocity, p, replan=force)
                grid = None
                if output['plan_ms'] > 0:
                    plan_ms.append(output['plan_ms'])
                    last_path = output['global_plan']
                if output['control_ms'] > 0:
                    control_ms.append(output['control_ms'])
                rss_kib = max(rss_kib, output.get('rss_kib', 0))
                cpu_s = max(cpu_s, output.get('cpu_s', 0.))
                return output

            remaining = distance(sim.pose, goal)
            yaw_ok = world.yaw_tol < 0 or abs(math.remainder(sim.pose[2]-goal[2], 2*math.pi)) <= world.yaw_tol
            if remaining <= world.xy_tol and yaw_ok and abs(sim.velocity[0]) <= .035 and abs(sim.velocity[1]) <= .08:
                status = 'reached_stopped'
                break
            answer = None
            if (target is not None and target != goal and distance(sim.pose, target) <= .30):
                frontier.exclude(target, t+35)
                target = None
            if target is not None and t-stall_since > 9:
                frontier.exclude(target, t+50)
                events.append([t,'stalled',*target[:2]])
                if target == goal:
                    no_direct_until = t+10
                target = None
            if (target != goal and t >= no_direct_until and observed_goal(sim, goal)
                    and (planning or target is None)):
                direct = request(goal, True)
                if direct['global_valid']:
                    target, answer = goal, direct
                    stall_since, closest = t, remaining
                    events.append([t,'direct',*goal[:2]])
                else:
                    no_direct_until = t+3
            if target is not None and answer is None:
                answer = request(target, planning)
                if not answer['global_valid']:
                    frontier.exclude(target, t+20)
                    if target == goal:
                        no_direct_until = t+3
                    target = None
            if target is None:
                for candidate in frontier.candidates(sim.observed, sim.resolution, sim.x0, sim.y0,
                                                     sim.pose, goal, t):
                    probe = request(candidate, True)
                    if probe['global_valid']:
                        target, answer = candidate, probe
                        stall_since, closest = t, distance(sim.pose, candidate)
                        events.append([t,'frontier',*candidate[:2]])
                        break
                    frontier.exclude(candidate, t+12)
                if target is None:
                    status = 'no_reachable_observed_goal_or_frontier'
                    break
            gap = distance(sim.pose,target)
            if gap < closest - .06:
                closest, stall_since = gap, t
            v, w = (answer['vx'], answer['wz']) if answer['valid'] else (0.,0.)
            # Stop on confirmed arrival even if the local plugin still rotates.
            if remaining <= world.xy_tol and yaw_ok:
                v, w = 0., 0.
            # Retain the rear budget across stops. A meaningful forward advance
            # begins a new maneuver. Include the measured reverse braking distance.
            prev_v = sim.velocity[0]
            if v < 0 and reverse_used + max(0., -prev_v)*.1 + min(prev_v,0.)**2/(2*.45) >= .45:
                v, w = 0., 0.
                reverse_limit_count += 1
            safe = sim.step(v, w)
            travel = .05 * (prev_v + sim.velocity[0]) if safe else 0.
            if travel < 0:
                reverse_used -= travel
                forward_since_reverse = 0.
            elif travel > 0:
                forward_since_reverse += travel
                if forward_since_reverse >= .25:
                    reverse_used = 0.
            cycle_ms.append((time.monotonic()-cycle_start)*1e3)
            samples.append([t,*sim.pose,*sim.velocity,v,w,target[0],target[1],int(safe),
                            int(answer['valid']), len(last_path)])
            if not safe and sim.stop_reason.startswith('truth'):
                status = sim.stop_reason
                break
            if len(events) > 130:
                status = 'repeated_subgoal_failures'
                break
    elapsed = time.monotonic()-started
    summary = dict(sim.summary(), status=status, native=kind, scene=world.name,
                   wall_seconds=elapsed, reverse_limit_ticks=reverse_limit_count, frontier_dispatches=sum(e[1]=='frontier' for e in events),
                   stall_events=sum(e[1]=='stalled' for e in events), native_peak_rss_kib=rss_kib,
                   native_process_cpu_s=cpu_s)
    for name, vals in [('control',control_ms),('plan',plan_ms),('sim_cycle',cycle_ms)]:
        summary[name+'_calls'] = len(vals)
        summary[name+'_p95_ms'] = float(np.percentile(vals,95)) if vals else None
        summary[name+'_max_ms'] = max(vals) if vals else None
    (folder/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    (folder/'dispatch.json').write_text(json.dumps(events)+'\n')
    np.savez_compressed(folder/'observed.npz', observed=sim.observed, origin=[sim.x0,sim.y0], resolution=sim.resolution)
    with (folder/'track.csv').open('w') as out:
        writer = csv.writer(out)
        writer.writerow('t x y yaw v w command_v command_w target_x target_y guard_accepted local_valid path_points'.split())
        writer.writerows(samples)
    print(world.name, kind, status, round(summary['goal_gap_m'],2), len(events), flush=True)


if __name__ == '__main__':
    cli = argparse.ArgumentParser()
    cli.add_argument('--kind', required=True)
    cli.add_argument('--out', required=True, type=Path)
    cli.add_argument('--horizon', type=int, default=180)
    cli.add_argument('worlds', nargs='*')
    args = cli.parse_args()
    for key in args.worlds or WORLDS:
        world = WORLDS[key] if key in WORLDS else WORLDS_HOLDOUT[key]
        evaluate(world, args.kind, args.out/args.kind/key, args.horizon)
