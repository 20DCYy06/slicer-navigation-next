"""Measure the outgoing tangent and the measured-stop transition of real starts."""
import argparse
import math
from pathlib import Path
import genpy
import rosbag
from slicer_navigation.relative_motion import initial_path_yaw
from audit import save
import csv

P='/ugv/internal/move_base/'
FEEDBACK='/ugv/navigate/feedback'
PLAN=P+'GlobalPlanner/plan'
MB=P+'goal'
ODOM='/odometry/global'


def rows(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def angle(a):
    return math.degrees(math.atan2(math.sin(a),math.cos(a)))


def inspect(root,segments,item):
    start=float(item['send_s'])
    stop=min(start+20,float(item['result_s']))
    plan=pose=None
    feedback=[]
    for e in segments:
        if float(e['start'])>stop or float(e['end'])<start-.5:
            continue
        with rosbag.Bag(str(root/e['file'])) as b:
            for k,m,t in b.read_messages([PLAN,ODOM,MB,FEEDBACK],start_time=genpy.Time.from_sec(start-.5),
                                          end_time=genpy.Time.from_sec(stop)):
                stamp=t.to_sec()
                if k==ODOM and not plan:
                    pose=(stamp,m.pose.pose)
                if stamp<start:
                    continue
                if k==MB:
                    return assess(item,plan,pose,feedback,stamp)
                if k==PLAN and len(m.poses)>1 and not plan:
                    plan=(stamp,[(p.pose.position.x,p.pose.position.y) for p in m.poses])
                if k==FEEDBACK:
                    feedback.append((stamp,m.feedback.reason))
    return assess(item,plan,pose,feedback,None)


def assess(item,plan,pose,feedback,leg):
    turn=next((t for t,s in feedback if s.startswith('Turning to the first')),None)
    check=next((t for t,s in feedback if s.startswith('Confirming measured stop after initial turn')),None)
    row=dict(key=item.get('task') or item['client'].split('-')[0],pre_turn=int(turn is not None),
             feedback_n=len(feedback),leg_s=round(leg-float(item['send_s']),3) if leg else '',
             check_to_leg_s=round(leg-check,3) if leg and check else '')
    if not plan or not pose:
        return row
    t,pts=plan
    dt=t-pose[0]
    if dt>.3:
        return row
    yaw=2*math.atan2(pose[1].orientation.z,pose[1].orientation.w)
    pos=pose[1].position
    offset=math.hypot(pts[0][0]-pos.x,pts[0][1]-pos.y)
    delta=initial_path_yaw(pts)
    if delta is None:
        return row
    direct=math.atan2(float(item['goal_y'])-pos.y,float(item['goal_x'])-pos.x)
    row.update(plan_n=len(pts),first_offset_m=round(offset,4),pose_age_s=round(dt,3),
               tangent_deg=round(angle(delta-yaw),2),goal_bearing_deg=round(angle(direct-yaw),2))
    return row


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('root',type=Path)
    a.add_argument('dest',type=Path)
    args=a.parse_args()
    root=args.root
    lab=(root/'offline/tasks.csv').is_file()
    if lab:
        tasks=rows(root/'offline/tasks.csv')
        parts=rows(root/'offline/segments.csv')
    else:
        tasks=rows(root/'records/client-actions.csv')
        parts=sum((rows(root/f'battery2/segments-{tag}.csv') for tag in ('first','second')),[])
    results=[]
    for task in tasks:
        folder=root if lab else root/'runs'/task['session']
        subset=[p for p in parts if p.get('session',folder.name)==folder.name]
        results.append(inspect(folder,subset,task))
    cols=dict.fromkeys(k for r in results for k in r)
    save(args.dest,[dict(cols,**r) for r in results])
    print('starts',len(results),'turn',sum(r['pre_turn'] for r in results))
