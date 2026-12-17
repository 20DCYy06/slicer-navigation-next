"""A's actual preflight on frozen *prior* data. Does not issue goals."""
import json
from pathlib import Path
import sys
import time

from inputs import G,L,MAP,ODOM,REF,pose,read
from runs import export
from navigate_server import FIT_TRAVEL_M,FIT_SPEED_MPS,fit_corridor_clear
from slicer_base.motion_guard import MotionLimits,swept_collision_time
from slicer_navigation.observed_space import grid_occupancy


def audit(starts, params, dest):
    limits=MotionLimits(json.loads(params.read_text())['/ugv/motion'])
    reserve=limits.braking_distance(FIT_SPEED_MPS)
    travel=reserve+FIT_TRAVEL_M
    def hit(location,grid,unknown):
        return swept_collision_time(pose(location),1.,0.,limits.footprint,grid_occupancy(grid),travel,
                                    unknown=unknown)
    rows=[]
    for number in range(1,9):
        t,g,data=read(starts/f'start-{number}.bag')
        p,route,o,local,ref=[data[k][-1][1] for k in (MAP,G,ODOM,L,REF)]
        assert route.header.frame_id=='map' and local.header.frame_id=='odom'
        started=time.monotonic()
        allowed=fit_corridor_clear(p,route,pose(o),local,limits)
        elapsed=time.monotonic()-started
        route_gap=hit(p,route,True)
        fine=hit(o,local,True)
        fine_hit=hit(o,local,False)
        row=dict(task=number,t=t.to_nsec(),mode=g.mode,already_aligned=ref.ready,
                 global_m=route.info.resolution,local_m=local.info.resolution,travel_m=travel,
                 reserve_m=reserve,global_first_block_m=route_gap,
                 global_first_hit_m=hit(p,route,False),fine_first_block_m=fine,
                 fine_first_hit_m=fine_hit,departure=allowed,compute_ms=elapsed*1000)
        rows.append(row)
        print(number, 'map' if g.mode==1 else 'WGS',ref.ready, allowed,
              *(None if v is None else round(v,3) for v in (route_gap,fine,fine_hit)),
              flush=True)
        time.sleep(.3)
    export(dest,rows)


if __name__=='__main__':
    audit(*(Path(f) for f in sys.argv[1:]))
