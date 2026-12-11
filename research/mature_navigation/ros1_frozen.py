"""Evaluate native ROS1 plugins on static recorded grids, with ideal plant feedback."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess

import numpy as np
from scipy.ndimage import distance_transform_edt
from ros1_runner import Session, HERE
from baseline import read_scene

CASES = ("aisle85-frozen", "metal-gate-frozen", "metal-gate-scan", "white-wall-frozen", "white-wall-scan")


def costmap(cells, res):
    occupied, unknown = cells == b"#", cells == b"?"
    clearance = distance_transform_edt(~occupied) * res
    grid = np.zeros(cells.shape, dtype=np.uint8)
    grid[unknown] = 255
    soft = (clearance <= .40) & ~occupied & ~unknown
    grid[soft] = np.clip(252 * np.exp(-7 * (clearance[soft] - .105)), 0, 252).astype(np.uint8)
    grid[(clearance <= .105) & ~unknown] = 253
    grid[occupied] = 254
    return grid


def run(scene, folder, kind, auditor, session_factory=Session):
    geom, raw, _, start, target, xy, yaw = read_scene(scene)
    grid = costmap(raw, geom["resolution"])
    x,y,heading = start
    control, plans, trace = [], [], []
    v = w = travelled = reversed_m = rotations = 0.
    last_progress = 0
    progress_pose = (x,y)
    status = "simulation_limit"
    goal_latched = False
    dt = .1
    with session_factory(folder,kind,xy,yaw) as node:
        for i in range(1100):
            replan = i % 10 == 0
            result = node.step(grid if i == 0 else None, geom["resolution"],geom["origin_x"],geom["origin_y"],
                               (x,y,heading),(v,w),target,replan)
            if replan:
                plans.append(result["plan_ms"])
                if i == 0:
                    (folder/"initial_global.json").write_text(json.dumps(result["global_plan"]))
            if result["global_valid"]:
                control.append(result["control_ms"])
            valid = result["valid"]
            goal_latched |= bool(result["goal_reached"])
            cmd_v,cmd_w = (0.,0.) if goal_latched else (result["vx"],result["wz"])
            trace.append((x,y,heading,i*dt,v,w,cmd_v,cmd_w,int(valid)))
            if goal_latched and abs(v)<.01 and abs(w)<.01:
                status = "plugin_goal_stopped"
                break
            if not result["global_valid"]:
                status = "no_known_global_route"
                break
            if math.dist((x,y),progress_pose)>.045:
                progress_pose,last_progress=(x,y),i
            if i-last_progress >= 150:
                status = "no_translation_15s"
                break
            nv = v + np.clip(cmd_v-v,-.70*dt,.45*dt)
            nw = w + np.clip(cmd_w-w,-1.*dt,1.*dt)
            travel,turn=.5*(v+nv)*dt,.5*(w+nw)*dt
            chord=travel*np.sinc(turn/(2*math.pi))
            x+=chord*math.cos(heading+.5*turn)
            y+=chord*math.sin(heading+.5*turn)
            heading=math.remainder(heading+turn,2*math.pi)
            travelled+=abs(travel)
            reversed_m+=max(0.,-travel)
            rotations+=abs(turn)
            v,w=nv,nw
        if status=="simulation_limit":
            trace.append((x,y,heading,(i+1)*dt,v,w,0.,0.,0))
    trajectory=folder/"track.csv"
    with trajectory.open("w",newline="") as output:
        writer=csv.writer(output,lineterminator="\n")
        writer.writerow("x,y,yaw,t,v,w,cmd_v,cmd_w,valid".split(","))
        writer.writerows(trace)
    subprocess.run([auditor,scene/"scene.txt",folder,"--only","A","--audit-dwa",trajectory],check=True)
    audit=json.loads((folder/"A_dwa_audit.json").read_text())
    gap=math.dist((x,y),target[:2])
    yaw_ok=yaw<0 or abs(math.remainder(heading-target[2],2*math.pi))<=yaw
    confirmed=(status=="plugin_goal_stopped" and gap<=xy and yaw_ok and
               audit["start_footprint_confirmed_clear"] and not audit["path_occupied_sweeps"] and not audit["path_unknown_sweeps"])
    def p95(samples):
        return float(np.percentile(samples,95)) if samples else None
    facts=dict(scene=scene.name,controller=kind,mode="static_grid_ideal_feedback",status=status,
               confirmed_route=bool(confirmed),goal_gap_m=gap,goal_yaw_ok=yaw_ok,
               known_start=bool(audit["start_footprint_confirmed_clear"]),distance_m=travelled,reverse_m=reversed_m,
               aggregate_turn_rad=rotations,sim_s=trace[-1][3],controls=len(control),planner_p95_ms=p95(plans),
               controller_p95_ms=p95(control),native_peak_rss_kib=result["rss_kib"],native_cpu_s=result["cpu_s"],
               occupied_segments=audit["path_occupied_sweeps"],unknown_segments=audit["path_unknown_sweeps"],
               observed_clearance_lower_bound_m=audit["observed_clearance_lower_bound_m"])
    (folder/"result.json").write_text(json.dumps(facts,indent=2)+"\n")
    print(kind,scene.name,status,"gap",round(gap,3),"occupied",facts["occupied_segments"],
          "unknown",facts["unknown_segments"],flush=True)
    return facts


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--scenes",type=Path,required=True)
    cli.add_argument("--output",type=Path,required=True)
    cli.add_argument("--auditor",type=Path,required=True)
    args=cli.parse_args()
    rows=[]
    for case in CASES:
        for kind in ("teb","dwa"):
            rows.append(run(args.scenes/case,args.output/case/kind,kind,args.auditor))
    with (args.output/"summary.csv").open("w",newline="") as file:
        writer=csv.DictWriter(file,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
