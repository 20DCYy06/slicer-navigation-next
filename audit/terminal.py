"""Field path reconstruction and controlled native Smac experiments, without a ROS graph."""
from pathlib import Path
import json, os, subprocess, sys
import numpy as np
import yaml

def angles(d):
    return np.arctan2(d[...,1],d[...,0])

def length(p):
    return float(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1).sum()) if len(p) else None

def field_params(cfg):
    c=cfg['controller_server']['ros__parameters']
    infl=cfg['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'].copy()
    infl.pop('plugin')
    return {'Grid':cfg['planner_server']['ros__parameters']['GridBased'],
            'Follow':c['FollowPath'],'controller_frequency':c['controller_frequency'],'inflation_layer':infl}

def prepare(folder,field):
    dest=folder/'terminal'
    cfg=yaml.safe_load((field/'effective-nav2.yaml').read_text())
    (dest/'field.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':field_params(cfg)}}))
    events=[json.loads(s) for s in (field/'bridge.jsonl').read_text().splitlines()]
    goals=[e for e in events if e.get('type')=='goal']
    assert len(goals)==6 and all(not g['has_yaw'] and g['xy_tol']==.08 for g in goals)
    history=sorted(p.parent for p in (folder/'history').glob('*/ready.json'))
    for k in ('global_costmap_timing','global_costmap','global','body_velocity'):
        pieces=[]
        for d in history:
            with np.load(d/'bag.npz') as a:
                if k in a:pieces.append(a[k])
        locals_ = np.concatenate(pieces)
        if k=='global_costmap_timing': timing=locals_
        if k=='global_costmap': maps=locals_
        if k=='global': global_pose=locals_
        if k=='body_velocity': vel=locals_
    snaps=[];cases=[];last=None
    for block in history:
        for rt,stamp,path in json.loads((block/'events.json').read_text())['paths']:
            g=next(g for g in reversed(goals) if g['wall']<=rt)
            gt=np.array([g['x'],g['y']])
            # Only the most recently received costmap as of planning, not the future path.
            t=min(rt,stamp)
            j=np.nonzero((timing[:,0]<=t)&(timing[:,1]<=t))[0][-1]
            assert np.allclose(timing[j,3:5],-5.)
            p=np.asarray(path)
            loc=global_pose[np.nonzero(global_pose[:,0]<=t)[0][-1]]
            v=vel[np.nonzero(vel[:,0]<=t)[0][-1]]
            bearing=float(angles(gt-p[0,:2]))
            if last is None or last['gen']!=g['gen']: tangent=bearing
            else:
                src=np.array(last['recorded'])
                prev=src[np.linalg.norm(src[:,:2]-src[-1,:2],axis=1)>.05]
                tangent=float(angles(src[-1,:2]-prev[-1,:2])) if len(prev) else bearing
            # The first reported heading is already quantized by Smac. Do not infer RPP performance from it.
            last=dict(gen=g['gen'],id=len(cases),t=rt-g['wall'],rt=rt,stamp=stamp,age=t-timing[j,0],
                dims=timing[j,3:].tolist(),map_id=int(j),start=p[0].tolist(),loc=loc[2:5].tolist(),speed=v[2:].tolist(),
                goal=gt.tolist(),fixed=g['yaw'],bearing=bearing,previous_tangent=tangent,
                gap=float(np.linalg.norm(gt-p[0,:2])),length=length(p),recorded=path)
            cases.append(last)
            # Reverse only lethal/unknown labels. Inflate with native InflationLayer in the worker.
            snaps.append(np.where(maps[j]==100,254,np.where(maps[j]<0,255,0)).astype('u1'))
    assert len(cases)==120 and all(c['age']>=0 for c in cases)
    np.save(dest/'snapshots.npy',snaps)
    (dest/'cases.json').write_text(json.dumps(cases))

class Native:
    def __init__(self,config='field.yaml',angle=-1,xy=.08):
        self.err=open(Path(config).with_suffix('.log'),'w')
        launch=[]
        if os.getenv('NAV2_ROOTFS'):
            launcher=Path(__file__).resolve().parents[1]/'research/mature_navigation/nav2_in_image.sh'
            launch=[str(launcher),str(Path.cwd())]
        self.p=subprocess.Popen([*launch,'build/nav2_worker','grid.bin','indoor-lattice',str(xy),str(angle),
                                   '--ros-args','--params-file',str(config)],
                                  stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.err,text=True)
        assert self.p.stdout.readline().strip()=='READY', config

    def step(self,m,start,goal,dims=(-5,-5,.05),vel=(0,0),obs=None,plan=1,path=None):
        if m is not None:
            self.size=m.shape
            with open('grid.bin','wb') as f:
                f.write(m.tobytes())
                if obs is not None:
                    assert m.shape==obs.shape
                    f.write(obs.tobytes())
        x,y,res=dims
        fields=(*self.size[::-1],res,x,y,*start,*vel,*goal,0 if m is None else 1+int(obs is not None),
                2 if path is not None else int(plan))
        if path is not None:fields+= (len(path),*np.asarray(path).ravel())
        print(' '.join(map(str,fields)),file=self.p.stdin,flush=True)
        data=self.p.stdout.readline()
        if not data: raise RuntimeError('native plugin exited '+str(self.p.poll()))
        return json.loads(data)

    def __enter__(self):return self
    def __exit__(self,*args):
        self.p.stdin.close()
        ret=self.p.wait(timeout=15)
        self.err.close()
        if ret: raise RuntimeError('native exit '+str(ret))

def variants(name):
    return {'native':{},'discrete':{'analytic_expansion_max_length':0.0},
        'short':{'analytic_expansion_max_length':1.5},'unsmoothed':{'smooth_path':False},
        'no_penalty':{'cost_penalty':0.0},'turn':{'rotation_penalty':1.0},
        'tol':{'tolerance':.075},'backward':{'allow_reverse_expansion':True},
        'compact':{'lattice_filepath':'/run-data/primitives/r0.2.json'},
        'lines':{'lattice_filepath':'/run-data/primitives/short-lines.json'},
        'lines_discrete':{'lattice_filepath':'/run-data/primitives/short-lines.json',
                          'analytic_expansion_max_length':0.0}}[name]

def run(name):
    out=Path('result-'+name+'.json')
    if out.exists():return
    cfg=yaml.safe_load(Path('field.yaml').read_text())
    cfg['/**']['ros__parameters']['Grid'].update(variants(name))
    fn='test-'+name+'.yaml'
    Path(fn).write_text(yaml.safe_dump(cfg))
    cases=json.loads(Path('cases.json').read_text());maps=np.load('snapshots.npy')
    records=[]
    with Native(fn) as nav:
        for c,m in zip(cases,maps):
            if name in ('turn','backward','no_penalty','unsmoothed') and c['gap']>.5:continue
            options={'fixed':c['fixed'],'bearing':c['bearing'],'previous_tangent':c['previous_tangent'],'aligned':c['start'][2]}
            if name in ('native','discrete') and c['gap']<.25:
                headings=json.loads(Path(cfg['/**']['ros__parameters']['Grid']['lattice_filepath']).read_text())['lattice_metadata']['heading_angles']
                options.update({f'bin_{i}':t for i,t in enumerate(headings)})
            for control in (['map','open'] if c['gap']<.5 else ['map']):
                for key,angle in options.items():
                    if key.startswith('bin_') and control=='open':continue
                    if key not in ('fixed','bearing') and name not in ('native','discrete'):continue
                    goal=[*c['goal'],angle]
                    result=nav.step(m if control=='map' else np.zeros_like(m),c['start'],goal,c['dims'],c['speed'])
                    p=np.asarray(result['global_plan'])
                    log=np.asarray(c['recorded'])
                    exact=p.shape==log.shape and np.max(np.abs(p-log))<1e-5
                    records.append(dict(id=c['id'],control=control,heading=key,match=bool(exact),length=length(p),
                                     end_gap=float(np.linalg.norm(p[-1,:2]-c['goal'])) if len(p) else None,**result))
    out.with_suffix('.tmp').write_text(json.dumps(records))
    out.with_suffix('.tmp').replace(out)
    print(name,len(records),flush=True)

if __name__=='__main__':
    if sys.argv[1]=='prepare':
        prepare(*map(Path,sys.argv[2:]))
    else:
        for name in sys.argv[1:]:run(name)
