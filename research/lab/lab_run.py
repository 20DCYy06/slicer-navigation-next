"""Compare sealed, non-overlapping public position actions using existing field metrics."""
import argparse
from collections import defaultdict
import csv
from pathlib import Path
import numpy as np
import rosbag
import json
import sys
import hashlib


def analyze(root, helpers):
    for line in Path(__file__).with_name('field-tools.sha256').read_text().splitlines():
        digest, name = line.split()
        if hashlib.sha256((helpers/name).read_bytes()).hexdigest() != digest:
            raise ValueError('Field metric source changed: '+name)
    sys.path.insert(0, str(helpers))
    from events import TOPICS, entry
    from runs import windows, stats, export
    if list(root.glob('field*.bag.active')):
        raise ValueError('Recording not sealed')
    with (root/'supplied.csv').open() as fp:
        supplied = list(csv.DictReader(fp))
    params = json.loads((root/'params.json').read_text())
    footprint = np.array(params['/ugv/motion']['footprint'])
    keys = {k:v for k,v in TOPICS.items() if v not in
            ('global_grid','local_grid','raw','quality','dual','reference','tilt','antenna')}
    data = defaultdict(list)
    ids = {}
    counts = defaultdict(int)
    segments = []
    for path in sorted(root.glob('field_*.bag'),key=lambda f:int(f.stem.split('_')[-1])):
        with rosbag.Bag(str(path)) as b:
            segments.append(dict(file=path.name,start=b.get_start_time(),end=b.get_end_time()))
            for k,v in b.get_type_and_topic_info().topics.items():
                counts[k]+=v.message_count
            for topic,m,t in b.read_messages(topics=list(keys)):
                kind=keys[topic]
                val=entry(kind,m,footprint)
                if val is None:
                    continue
                stamp=m.header.stamp.to_nsec() if hasattr(m,'header') else 0
                data[kind].append((t.to_nsec(),stamp,*val))
                if kind=='result':
                    ids[m.status.goal_id.id]=m.status.goal_id.stamp.to_nsec()
    for rows in data.values():
        rows.sort()
    if len(ids)!=len(supplied) or len(data['result'])!=len(supplied):
        raise ValueError('Unexpected action count, inspect incomplete or replaced requests')
    original={g[2]:g for g in data['goal']}
    if not set(original).issubset(ids):
        raise ValueError('Goal without result')
    # A short-lived client can disappear before rosbag has negotiated a connection.
    # Never infer the requested goal from a waypoint, endpoint, or eventual result.
    data['goal']=[]
    for (uid,t),r in zip(sorted(ids.items(),key=lambda x:x[1]),supplied):
        if r['frame']!='map' or r['semantics']!='position' or t<=0:
            raise ValueError('Only stamped map position requests supported')
        x,y=float(r['x_m']),float(r['y_m'])
        if uid in original and not np.allclose(original[uid][6:8],[x,y],atol=1e-6):
            raise ValueError('Conflicting position for '+uid)
        data['goal'].append((t,t,uid,1,0,0,x,y,0,False,float(r['timeout_s']),False))
    tasks=[]
    for i,g,result,trace,end in windows(data):
        if result[0]!=end:
            raise ValueError('Overlapping requests')
        k=supplied[i-1]['label']
        metrics,breaks,delay=stats(k,g,result,trace,end)
        metrics.update(send_s=g[0]*1e-9,result_s=result[0]*1e-9,public_goal_captured=g[2] in original,
                       direct_goal_seen=any(np.allclose(r[3:5],g[6:8],atol=1e-5) for r in trace['leg']))
        tasks.append(metrics)
        print(k,*(key+'='+str(round(metrics[key],3)) for key in
                 ['seconds','code','map_error_m','absolute_m','yaw_deg','breaks','teb_late','local_max','hard_state_samples']))
    out=root/'offline'
    out.mkdir(exist_ok=True)
    export(out/'tasks.csv',tasks)
    export(out/'segments.csv',segments)
    (out/'counts.json').write_text(json.dumps(counts,sort_keys=True,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('session',type=Path)
    p.add_argument('field_helpers',type=Path)
    a=p.parse_args()
    analyze(a.session, a.field_helpers)
