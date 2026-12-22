"""Pair each replay frame with its last already received 16 m costmap.

For native TEB footprint tests only. Preserve lethal, inscribed, unknown,
and all other cells as four distinct classes, not the soft inflation curve.
Exactly match the earlier obstacle list and both clocks before accepting it.
"""
import argparse
import csv
import gzip
import json
from pathlib import Path
import struct
import genpy
import numpy as np
import rosbag
from nav_msgs.msg import OccupancyGrid
from series import GRID, sessions, row_for_grid


def pair(q, d, segs, task):
    key=task['client'].split('-')[0]
    root=q/'runs'/task['session']
    cfg=json.loads((root/'params.json').read_text())['/ugv/internal/move_base']['local_costmap']
    padding=cfg['footprint_padding']
    local=cfg['footprint']
    fp=json.loads(local) if isinstance(local,str) else local
    if fp!=json.loads((d/(key+'.json')).read_text())['footprint_model']['vertices']:
        raise ValueError('local map differs from optimizer footprint, supply separately')
    with (d/(key+'.csv')).open() as f:
        rows=[r for r in csv.DictReader(f) if r.get('obstacles')]
    start=int(rows[0]['stamp'])/1e9-.6
    end=int(rows[-1]['stamp'])/1e9+.2

    def grids():
        for s in segs:
            if s['session']!=root.name or float(s['end'])<start or float(s['start'])>end:
                continue
            with rosbag.Bag(str(root/s['file'])) as bag:
                for _,raw,ts in bag.read_messages(topics=[GRID],raw=True,
                        start_time=genpy.Time.from_sec(start),end_time=genpy.Time.from_sec(end)):
                    yield ts.to_nsec(),raw[1]

    data=grids()
    prev,nxt=None,next(data,None)
    dest=d/(key+'.grids.gz')
    tmp=dest.with_suffix('.partial')
    with (d/(key+'.bin')).open('rb') as inp,gzip.open(tmp,'wb',compresslevel=1) as out:
        for row in rows:
            t,_,_,_,_,_,ng,nl,no=struct.unpack('<6d3I',inp.read(60))
            if abs(t-float(row['elapsed']))>6e-6:
                raise ValueError('wrong replay frame')
            inp.seek((ng+nl)*24,1)
            points=np.frombuffer(inp.read(no*16),dtype='<f8').reshape(no,2)
            stamp=int(row['stamp'])
            while nxt is not None and nxt[0]<=stamp:
                if prev and nxt[0]<prev[0]:
                    raise ValueError('map order')
                prev,nxt=nxt,next(data,None)
            ts,raw=prev
            age=(stamp-ts)*1e-6
            if abs(float(row['map_age_ms'])-age)>.006 or not np.array_equal(points,row_for_grid(raw)):
                raise ValueError('map mismatch '+key+' '+str(t))
            m=OccupancyGrid().deserialize_numpy(raw,np)
            p=m.info.origin.position
            if not (cfg['always_send_full_costmap'] and m.info.width==m.info.height==640 and
                    abs(m.info.resolution-cfg['resolution'])<1e-7 and cfg['resolution']==.025):
                raise ValueError('check planner window')
            # costmap_2d carries a double resolution, its publisher uses float32.
            out.write(struct.pack('<7d2I',t,age,(stamp-m.header.stamp.to_nsec())*1e-6,
                                  p.x,p.y,cfg['resolution'],padding,m.info.width,m.info.height))
            costs=m.data.view(np.uint8).copy()
            costs[costs<99]=0
            costs[costs==99]=253
            costs[costs==100]=254
            out.write(costs.tobytes())
        if inp.read(1):
            raise ValueError('unmatched replay frames')
    tmp.replace(dest)
    print(key,'verified pairs',len(rows),'compressed bytes',dest.stat().st_size,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('site',type=Path)
    p.add_argument('data',type=Path)
    p.add_argument('keys',nargs='+')
    p.add_argument('--lab',action='store_true')
    p.add_argument('--resume',action='store_true')
    a=p.parse_args()
    segs,tasks=sessions(a.site,a.lab)
    for key in a.keys:
        if not (a.resume and (a.data/(key+'.grids.gz')).is_file()):
            pair(a.site,a.data,segs,tasks[key])
