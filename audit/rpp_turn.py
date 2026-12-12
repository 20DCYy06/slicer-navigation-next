"""Stationary start counterfactuals. Does the original Guard accept native RPP alternatives?"""
from pathlib import Path
import csv,json,math,sys
import numpy as np
import yaml
from turn_replay import attempts, blocks, cfg, g, lim, pose, replay
from terminal import Native

def odom(p,alignment):
    x,y,a=alignment
    c,s=math.cos(a),math.sin(a)
    return ((p[0]-x)*c+(p[1]-y)*s,-(p[0]-x)*s+(p[1]-y)*c,p[2]-a)

def test(root,source,variant):
    rows=attempts(root,source)
    cases=json.loads(Path("cases.json").read_text())
    settings=yaml.safe_load(Path('field.yaml').read_text())
    follow=settings['/**']['ros__parameters']['Follow']
    assert follow['rotate_to_heading_min_angle']==.65 and follow['lookahead_dist']==.35
    follow['use_rotate_to_heading']=False
    Path('pursuit.yaml').write_text(yaml.safe_dump(settings))
    follow.update(use_rotate_to_heading=True,rotate_to_heading_min_angle=3*math.pi/4,lookahead_dist=.5)
    Path('gentle.yaml').write_text(yaml.safe_dump(settings))
    mem=g.LocalFreeSpaceMemory(lim.free_memory_s,lim.footprint)
    with Native() as spin,Native('pursuit.yaml') as pursuit,Native('gentle.yaml') as gentle:
        for d in blocks(root):
            if (root/'STOP').exists():raise SystemExit('paused')
            with np.load(d/'bag.npz') as data:
                timings=data['observed_timing'];ot=data['observed_odom_timing'];transforms=data['transforms']
            if not any(round(t*1e6) in rows for t in timings[:,1]):continue
            src=replay(root,variant,d)
            for j,(timing,tr,snap) in enumerate(zip(timings,transforms,src)):
                rt,ts,seq,x,y,res=timing
                align=pose(tr[44:51])
                grid=dict(frame='map',origin=(x,y,0.),width=200,height=200,
                          resolution=g.observation_resolution(float(res)),sequence=int(seq),
                          data=memoryview(snap['maps'][0].reshape(-1)))
                mem.observe(grid,ts,rt,tr[9:11],pose(tr[2:9]),align)
                for gen,t,z,p in rows.get(round(ts*1e6),[]):
                    if gen not in (1,3,6): continue
                    assert z['observed_check_motion_type']=='stationary'
                    c=next((c for c in reversed(cases) if c['rt']<=t and c['gen']==gen),None)
                    k=np.nonzero((ot[:j+1,0]<=t)&(ot[:j+1,1]<=ts))[0]
                    if c is None or not len(k):continue
                    k=int(k[-1])
                    assert abs(ot[k,1]-src[k]['ns']/1e9)<2e-6
                    vel=(0.,0.)
                    w=float(z['output_check_w_radps'])
                    dt=float(z['output_check_stop_time_s'])-abs(w)/lim.angular_acceleration_rps2-lim.guard_reaction_sec
                    view=dict(grid,data=mem.view(grid,t,t))
                    obs=src[k]['maps'][3]
                    m=np.where(obs<0,255,np.where(obs>0,254,0)).astype('u1')
                    path=[odom(q,align) for q in c['recorded']]
                    for label,worker in [('field',spin),('pursuit',pursuit),('gentle',gentle)]:
                        n=worker.step(m,odom(p,align),path[-1],ot[k,3:6],path=path)
                        target=n['vx'],n['wz']
                        out,reason=cfg.command(target,vel,dt,p,(0.,0.,0.),view,ts)
                        yield dict(gen=gen,t=t,path_id=c['id'],mode=label,valid=n['valid'],
                             requested_v=target[0],requested_w=target[1],output_v=out[0],output_w=out[1],reason=reason,
                             turn_sign_correct=int(target[1]*w>0),passed=int(any(out)),dt=dt)

if __name__=='__main__':
    root,field=map(Path,sys.argv[1:3])
    name=sys.argv[3]
    dst=root/'turn'/('rpp-'+name+'.csv')
    records=list(test(root,field,name))
    with dst.with_suffix('.tmp').open('w') as f:
        w=csv.DictWriter(f,fieldnames=records[0].keys());w.writeheader();w.writerows(records)
    dst.with_suffix('.tmp').replace(dst)
    for gen in (1,3,6):
        for label in ['field','pursuit','gentle']:
            s=[r for r in records if r['gen']==gen and r['mode']==label]
            print(gen,label,len(s),{k:sum(i[k] for i in s) for k in ['valid','turn_sign_correct','passed']},
                  np.median([(i['requested_v'],i['requested_w']) for i in s],axis=0))
