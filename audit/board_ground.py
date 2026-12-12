"""Ground-plane support vs 3-D return counts on the original, statically labelled bags."""
import csv,json,sys,struct
from pathlib import Path
import ctypes as c
from collections import defaultdict
import numpy as np
import rosbag
from paired_cloud import pack

def decode(buf,raw):
    _,sec,ns,n=struct.unpack_from('<4I',buf)
    m=16+n
    if raw:
        assert buf[16:m]==b'laser_link'
        count=struct.unpack_from('<I',buf,m+16)[0]
        cloud=np.ndarray((count,3),dtype='<f4',buffer=buf,offset=m+24,strides=(19,4))
    else:
        assert buf[16:m]==b'body'
        h,count,n=struct.unpack_from('<III',buf,m);m+=12
        for i in range(n):
            l=struct.unpack_from('<I',buf,m)[0];m+=4
            if i<3:assert buf[m:m+l]==b'xyz'[i:i+1] and struct.unpack_from('<I',buf,m+l)[0]==4*i
            m+=l+9
        big,step=struct.unpack_from('<BI',buf,m)
        assert h==1 and not big
        cloud=np.ndarray((count,3),dtype='<f4',buffer=buf,offset=m+13,strides=(step,4))
        cloud=cloud+np.array([.011,.02329,-.04412])
    return sec*10**9+ns,cloud

def cells(xy,step=.05):
    return set(map(tuple,np.floor(xy/step).astype(int)))

def count(scene,cloud,coef,tip):
    p=cloud[cloud[:,3]==0,:3]
    r2=np.sum(p*p,axis=1)
    x,y,z=(p+[.06,0,.115]).T
    if scene=='white-wall':
        a,b=coef
        surface=(abs(y-a*x-b)<=.020)&(x>=-.55)&(x<=1.5)&(z>=.06)&(z<=.45)
        edge=np.zeros(len(p),bool)
    else:
        a,b,d=coef
        plane=(abs(y-a*(x+.108)-b*(z-.201)-d)<.012)&(z>=.12)&(z<=.25)
        surface=plane&(x>=-.14)&(x<tip)
        edge=surface&(x>=tip-.020)
    event=((x+.108)**2+(y+.243)**2<.035**2)&(abs(z-.201)<=.05)
    d=np.hypot(np.maximum(0,np.maximum(-.175-x,x-.105)),np.maximum(0,abs(y)-.18))
    outside=(d>0)&(z>=.05)&(z<=.50)&(r2<=.50**2)
    # Grid anchored in base coordinates. Compare surface geometry, not individual heights.
    xy=np.column_stack((x,y))
    support=cells(xy[surface]);prefix=cells(xy[surface&(r2>.30**2)])
    return dict(points=int(surface.sum()),footprint_cells=len(support),edge=int(edge.sum()),
                edge_near=int(np.count_nonzero(edge&(r2<=.30**2))),event=int(event.sum()),
                event_over30=int(np.count_nonzero(event&(r2>.30**2))),
                clearance=float(d[surface].min()) if surface.any() else None,
                nearest_outside=float(d[outside].min()) if outside.any() else None,
                within7cm=int(np.count_nonzero(outside&(d<.07)))),(support,prefix,xy[surface],
                  xy[edge&(r2<=.30**2)],xy[surface&(r2>.30**2)])

def phase_test(edge,far,registered):
    # Use fixed translations and yaw so a single grid alignment cannot settle the decision.
    shifts=np.array([(x,y) for x in np.arange(5)*.01 for y in np.arange(5)*.01])
    add=absent=0
    for angle in (0.,np.pi/8,np.pi/4):
        c,s=np.cos(angle),np.sin(angle)
        def index(points):
            p=points@np.array([[c,s],[-s,c]])
            bins=np.floor((shifts[:,None,:]+p[None,:,:])/.05).astype(int)
            return bins[:,:,0]+bins[:,:,1]*100+np.arange(len(shifts))[:,None]*10000
        diff=np.setdiff1d(index(edge),index(far))
        add+=len(np.unique(np.rint(diff/10000.)))
        absent+=len(np.unique(np.rint(np.setdiff1d(diff,index(registered))/10000.)))
    return add,absent

def analyse(root,data):
    dest=root/'paired/ground'
    dest.mkdir(parents=True,exist_ok=True)
    study=data/'slicer-indoor-first-20261211/nearfield-ror-study'
    source=study/'candidate-deployment/controls/paired-sources/paired-frames.csv'
    links=defaultdict(dict)
    for r in csv.DictReader(source.open()):
        if r['range_m']=='all':
            links[r['scene']][int(r['raw_header_ns'])]=int(r['registered_stamp_ns'])
    lib=c.CDLL(str(root/'bin/edge/cloud_probe.so'))
    lib.near_mask.argtypes=[c.c_void_p,c.c_uint,c.c_void_p]
    board=next(data.glob('mid360-right-rear-board.*/board-plane.json'))
    for scene,pairs in links.items():
        out=dest/(scene+'.csv')
        if out.exists():continue
        if (root/'STOP').exists():return
        if scene=='white-wall':
            f=json.loads((study/'navigation-cloud/white-wall.json').read_text())
            path=Path(f['bag']);coef=f['base_y_slope_offset']
        else:
            path=next(data.glob('mid360-right-rear-*/'+scene+'.bag'))
            plane={'empty':board,'board':board,'unplugged':path.parent/'board-plane-comparison.json',
                   'removed':path.parent/'board-comparison.json'}[scene]
            coef=json.loads(plane.read_text())['coef']
        tip=.115 if scene=='removed' else .035
        pending=set(pairs.values())
        observations=[{},{}]
        with rosbag.Bag(str(path)) as bag:
            mounts={t.child_frame_id:[getattr(t.transform.translation,k) for k in 'xyz']+
                    [getattr(t.transform.rotation,k) for k in 'xyzw']
                    for _,m,_ in bag.read_messages(topics=['/tf_static']) for t in m.transforms if t.header.frame_id=='base_link'}
            assert np.allclose(mounts['body'],[.071,.02329,.07088,0,0,0,1])
            assert np.allclose(mounts['laser_link'],[.06,0,.115,0,0,0,1])
            for topic,wire,_ in bag.read_messages(topics=['/livox/lidar','/cloud_registered_body'],raw=True):
                raw=topic=='/livox/lidar'
                stamp,cloud=decode(wire[1],raw)
                if stamp in (pairs if raw else pending):
                    p=pack(lib,cloud,near_only=False)
                    observations[int(not raw)][stamp]=count(scene,p,coef,tip)
                if all(len(s)==len(pairs) for s in observations):break
        rows=[]
        for t,ct in pairs.items():
            a,(seen,prefix,_,edge,far)=observations[0][t]
            b,(registered,_,q,_,_)=observations[1][ct]
            row=dict(raw_ns=t,reg_ns=ct)
            for name,d in [('raw',a),('reg',b)]:
                row.update({name+'_'+k:v for k,v in d.items()})
            row.update(shared=len(seen&registered),raw_only=len(seen-registered),reg_only=len(registered-seen),
                       from_under30=len(seen-prefix),unique_under30=len(seen-prefix-registered))
            if len(edge) and len(q):
                row['poses_added'],row['poses_new']=phase_test(edge,far,q)
                row.update(max_xy_gap=float(np.linalg.norm(edge[:,None,:]-q[None,:,:],axis=2).min(axis=1).max()))
            else:row.update(poses_added=0,poses_new=0,max_xy_gap=None)
            rows.append(row)
        with out.with_suffix('.tmp').open('w') as f:
            w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
        out.with_suffix('.tmp').replace(out)
        print(scene,len(rows),flush=True)
if __name__=='__main__':analyse(*map(Path,sys.argv[1:]))
