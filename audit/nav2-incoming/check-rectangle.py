"""Independent signed separating projections in millimetres, using metric lattice samples."""
import math, json, sys
from pathlib import Path
def path(model, pid):
    a=model['primitives'][pid]
    pts=a['poses']
    start=model['lattice_metadata']['heading_angles'][a['start_angle_index']]
    return [(24.5*.05+x-pts[-1][0],24.5*.05+y-pts[-1][1],h) for x,y,h in [[0,0,start]]+pts]
def separation(pt,ix,iy,mid):
    x,y,h=pt
    c,s=math.cos(h),math.sin(h)
    x,y=x+mid*c-.05*(ix+.5),y+mid*s-.05*(iy+.5)
    dx,dy=.14,.18
    half=.025
    return 1000*max(abs(x)-dx*abs(c)-dy*abs(s)-half,abs(y)-dy*abs(c)-dx*abs(s)-half,
                    abs(c*x+s*y)-dx-half*(abs(c)+abs(s)),abs(c*y-s*x)-dy-half*(abs(c)+abs(s)))
if __name__=='__main__':
    p = Path(sys.argv[1]) / 'lattice_primitives/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json'
    model = json.loads(p.read_text())
    print('primitive,rear,front,cell_x,cell_y,smallest_free_projection_mm,deepest_overlap_mm')
    for index,y in ((13,26),(97,22)):
        straight,curve=path(model, 3),path(model, index)
        # The straight is monotone at yaw 0. Its left-most edge at its start
        # already clears the obstacle along x. Include both curve endpoints.
        for mid in (-.025,-.035):
            free=[separation(q,16,y,mid) for q in straight+[curve[0],curve[-1]]]
            overlap=[separation(q,16,y,mid) for q in curve[1:-1]]
            assert min(free)>0 and min(overlap)<0
            print(f'{index},{mid-.14:.3f},{mid+.14:.3f},16,{y},{min(free):.3f},{-min(overlap):.3f}')
