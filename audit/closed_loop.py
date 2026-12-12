"""Small indoor counterfactuals, physical start/goal pairs in artificial rooms.
Use only generated observations. No future bag poses, paths or obstacle labels."""
import ctypes as ct
import json,math,sys
from pathlib import Path
import numpy as np
import yaml
from terminal import Native,variants
from turn_replay import ROOT,lim,g,cfg
sys.path.insert(0,str(ROOT/'research/mature_navigation'))
import worlds
from worlds import World,Simulator,body_distance,integrate

def dist(p,q):
    return math.hypot(p[0]-q[0],p[1]-q[1])

def delta(a,b):
    return math.remainder(a-b,2*math.pi)

def room(name,start,goal,boxes=(),yaw=-1):
    x,y=start[:2]
    wall=[(x-4.1,x-4,y-4.1,y+4.1),(x+4,x+4.1,y-4.1,y+4.1),
          (x-4,x+4,y-4.1,y-4),(x-4,x+4,y+4,y+4.1)]
    worlds._GEOMETRY[name]=np.array([*wall,*boxes],dtype=float)
    return World(name,tuple(start),tuple(goal),.08,yaw)

def indoor_cases():
    cases=json.loads(Path('cases.json').read_text())
    worlds_=[]
    for gen in [1,2,3,4,5,6]:
        case=next(c for c in cases if c['gen']==gen)
        worlds_.append(room(f'pair{gen}',case['loc'],[*case['goal'],case['fixed']]))
    for i in [67,69,74]:
        c=cases[i]
        worlds_.append(room('near'+str(i),[*c['start'][:2],c['loc'][2]],[*c['goal'],c['fixed']]))
    worlds_.append(room('straight',(0.,.025,0.),(2.,.025,0.)))
    worlds_.append(room('oblique',(.015,.025,0.),(2.,1.,.46)))
    worlds_.append(room('behind',(.015,.025,0.),(-2.,.025,math.pi)))
    worlds_.append(room('obstacle',(.014,.025,0.),(2.8,.025,0.),[(1.,1.3,-.55,.4)]))
    worlds_.append(room('narrow',(.01,.025,0.),(2.8,.025,0.),[(.6,2.3,.425,1.2),(.6,2.3,-1.2,-.425)]))
    worlds_.append(room('close_front',(.01,.025,0.),(-.65,1.4,2.),[(.265,.32,-.32,.32)]))
    worlds_.append(room('blocked',(.01,.025,0.),(2.,.025,0.),[(.55,.62,-4.,4.)]))
    for name in ('temporary','detour','barrier','near_crossing'):
        worlds_.append(room(name,(.01,.025,0.),(2.8,.025,0.)))
    worlds_.append(room('heading',(.01,.025,0.),(1.3,.025,math.pi/2),yaw=.20))
    worlds_.append(room('aligned',(.01,.025,0.),(1.3,.025,0.),yaw=.20))
    return {w.name:w for w in worlds_}

def change_world(t,sim,sensor):
    # The plant injects obstacles. The planner learns about them only from subsequent scans.
    scenario=sim.world.name
    if t==3.:
        box={'temporary':(.66,.72,-.27,.32),'near_crossing':(.54,.58,-.27,.32),
             'detour':(1.55,1.66,-.38,.32),
             'barrier':(1.55,1.66,-4.,4.)}.get(scenario)
        if box:sim._obstacles=np.vstack((sim._obstacles,box))
    if scenario=='temporary' and t==3.5:sim._obstacles=sim._obstacles[:-1]
    if scenario=='near_crossing' and t==3.2:sim._obstacles=sim._obstacles[:-1]

class Sensor:
    def __init__(self,sim,lib,blind=(-11.,9.),vary=False):
        self.sim=sim
        self.vary=vary
        self.lib=ct.CDLL(str(lib))
        self.lib.new_map.restype=ct.c_void_p
        self.lib.delete_map.argtypes=[ct.c_void_p]
        self.lib.virtual_frame.argtypes=[ct.c_void_p,ct.c_uint,ct.c_void_p,ct.c_int,ct.c_void_p,
                                       ct.c_void_p,ct.c_void_p,ct.c_void_p]
        self.state=self.lib.new_map()
        self.angles=np.deg2rad(np.arange(-180-blind[0],180-blind[1],.5)+.25)
        self.origin=np.zeros(2)
        self.memory=g.LocalFreeSpaceMemory(lim.free_memory_s,lim.footprint)

    def close(self):
        if self.state:self.lib.delete_map(self.state);self.state=None

    def samples(self,seq,p,laser):
        phase=np.deg2rad(.5*((.618033989*seq+.5)%1-.5)) if self.vary else 0.
        angles=self.angles+phase
        r=self.sim.raycast(*laser,angles+p[2])[0]
        xy=np.column_stack([.06+r*np.cos(angles),r*np.sin(angles)]).astype('f4')
        assert np.isfinite(xy).all()  # indoor rooms have surrounding walls
        return xy

    def observe(self,seq,stamp):
        p=np.array(self.sim.pose,dtype='f8')
        laser=p[0]+.06*math.cos(p[2]),p[1]+.06*math.sin(p[2])
        xy=self.samples(seq,p,laser)
        obs=np.empty((200,200),'i1');belief=np.empty_like(obs)
        frame=self.lib.virtual_frame
        if xy.shape[1]==3:
            frame=self.lib.virtual_xyz_frame
            frame.argtypes=self.lib.virtual_frame.argtypes
        rc=frame(self.state,seq,p.ctypes.data,len(xy),xy.ctypes.data,obs.ctypes.data,
                 belief.ctypes.data,self.origin.ctypes.data)
        if rc:raise RuntimeError('failed to create virtual scan')
        res=float(np.float32(.05))
        self.grid=dict(frame='map',origin=(*self.origin.tolist(),0.),resolution=g.observation_resolution(res),width=200,height=200,
                       data=memoryview(obs.ravel()),sequence=seq)
        self.memory.observe(self.grid,stamp,stamp,laser,self.sim.pose,(0.,0.,0.))
        self.dims=(*self.origin,res)
        def cost(a):return np.where(a==0,0,np.where(a==100,254,255)).astype('u1')
        self.plan,self.now=cost(belief),cost(obs)

    def view(self,t):
        return dict(self.grid,data=self.memory.view(self.grid,t,t))

def params(label, alternatives=False):
    config=yaml.safe_load(Path('field.yaml').read_text())
    p=config['/**']['ros__parameters']
    if alternatives:p['bench_alternatives']=True
    primitive,follow,refresh=label.split('-')
    if follow=='indoor':
        # Reuse live candidate parameters, retaining the recorded primitive file and speed.
        settings=Path(__file__).resolve().parents[1]/'research/mature_navigation/indoor/jazzy_nav.yaml'
        indoor=yaml.safe_load(settings.read_text())
        p['Grid'].update(indoor['planner_server']['ros__parameters']['GridBased'])
        p['Follow'].update(indoor['controller_server']['ros__parameters']['FollowPath'])
        p['Goal']={'stateful':indoor['controller_server']['ros__parameters']['arrival']['stateful']}
        p['bench_restore_goal_heading']=True
    p['Grid'].update(variants(primitive))
    if follow=='arc':p['Follow']['use_rotate_to_heading']=False
    elif follow=='front':p['Follow']['rotate_to_heading_min_angle']=math.pi/2
    elif follow=='track':p['Follow']['rotate_to_heading_min_angle']=math.pi
    elif follow in ('wide','gentle'):
        # Retain native goal alignment and in-place rotation for a carrot almost directly behind.
        p['Follow']['rotate_to_heading_min_angle']=3*math.pi/4
        if follow=='gentle':p['Follow']['lookahead_dist']=.50
    elif follow not in ('spin','indoor'):raise ValueError(label)
    file='sim-'+label+'.yaml'
    Path(file).write_text(yaml.safe_dump(config))
    return file,refresh

def constrain(prev,cmd,budget):
    return prev+min(budget,max(-budget,cmd-prev))

def run(world,nav,refresh,folder,limit=70.,blind=(-11.,9.),stepper=None,project=False,vary=False,
        first_path=None,mission=None,sensor_factory=Sensor):
    sim=Simulator(world)
    sensor=sensor_factory(sim,Path('../bin/edge/libvirtual.so'),blind,vary)
    start=world.start;goal=world.goal
    path=[];log=[];events=[];control=[];plan=[]
    substitutions=0;last=(0.,0.);request=(0.,0.);stuck=None
    reason='timeout';distance=rotation=0.;dmin=dist(start,goal)
    margin=body_distance(start,sim._obstacles);rejects=pauses=0
    check=start;since=0.;arrived=False
    recompute=True;cycle=-1;probe=0.;moving=False
    dt=.05;failure=None
    try:
        for k in range(round(limit/dt)):
            if k%20==0 and Path('../STOP').exists():
                raise SystemExit('Offline work paused. Rerun the same batch to finish this trial.')
            t=k*dt; q=sim.pose
            if stepper:stepper(t,sim,sensor)
            if k%2==0:sensor.observe(k//2,t)
            if not arrived and not failure and k*3//4!=cycle:
                cycle=k*3//4
                change=dist(check,q)>.05 or abs(delta(q[2],check[2]))>.15
                if change:check=q;since=t
                if t-since>6.:
                    if mission and mission.stalled(t,q):
                        recompute=True;check=q;since=t
                    else:failure='no_progress'
                replan=recompute or (refresh=='periodic' and k%20==0)
                if not recompute and refresh=='valid' and k%20==0:replan=3
                if mission:
                    n=mission.step(t,nav,sensor.plan,q,goal,sensor.dims,sim.velocity,sensor.now,replan)
                else:
                    n=nav.step(sensor.plan,q,goal,sensor.dims,sim.velocity,sensor.now,plan=replan,
                               path=first_path if k==0 else None)
                if n['refreshed']:
                    probe=t
                    path=n['global_plan']
                    plan.append(n['plan_ms'])
                    events.append([t,'plan',path])
                    recompute=False
                control.append(n['control_ms'])
                if not n['global_valid']:
                    failure='no_path'
                elif not n['valid']:
                    if stuck is None:stuck=t
                    if t-stuck>=1.:
                        failure='controller_unavailable'
                        folder.mkdir(parents=True,exist_ok=True)
                        # Last rejected control query, including the plan and current observations.
                        np.savez_compressed(folder/'control.npz', pose=q, feedback=sim.velocity,
                                            path=path, dims=sensor.dims, obs=sensor.now, plan=sensor.plan)
                        nav.err.flush()
                        (folder/'controller.log').write_text(Path(nav.err.name).read_text()[-2048:])
                    if t-probe>=.5:recompute=True
                else:stuck=None
                if n['goal_reached']:
                    arrived=True
                    events.append([t,'controller_arrival',dist(goal,q)])
                request=(n['vx'],n['wz']) if n['valid'] and not arrived else (0.,0.)
                if failure:
                    events.append([t,'brake',failure])
                    request=(0.,0.)
            v,w=sim.velocity
            view=sensor.view(t)
            out,why=cfg.command(request,last,dt,q,(v,0.,w),view,t)
            # Counterfactual only. Reduce curvature while keeping the RPP speed.
            # Never replace a stopped controller, a measured hazard or an occupied sweep.
            if project and why and request[0]>0 and request[1]:
                tr=g.GuardTrace()
                cfg.command(request,last,dt,q,(v,0.,w),view,t,tr)
                if tr.trigger=='output' and tr.checks['output'].cause=='unknown':
                    for scale in ((0.,) if project=='straight' else (.5,0.)):
                        if project!='project' and not n['half_ok' if scale else 'straight_ok']:
                            continue
                        alt=(request[0],request[1]*scale)
                        u,reason_alt=cfg.command(alt,last,dt,q,(v,0.,w),view,t)
                        if not reason_alt and u[0]>0:
                            substitutions+=1
                            events.append([t,'curvature_trial',alt])
                            out,why=u,''
                            break
            if why:
                rejects+=1
                if not log or why!=log[-1][-1]:events.append([t,'guard',why])
            last=out
            vn=constrain(v,out[0],lim.linear_braking_mps2*dt)
            wn=constrain(w,out[1],lim.angular_acceleration_rps2*dt)
            ds,da=(vn+v)*.5*dt,(wn+w)*.5*dt
            clear=sim._sweep_clearance(q,ds,da)
            margin=min(margin,clear)
            sim.pose=integrate(q,ds,da)
            sim.velocity=(vn,wn)
            distance+=abs(ds);rotation+=abs(da)
            dmin=min(dmin,dist(sim.pose,goal))
            was=moving;moving=abs(vn)>.01 or abs(wn)>.05
            if was and not moving and not arrived:pauses+=1
            log.append([round(t,3),*q,v,w,*request,*out,dist(q,goal),clear,why])
            if clear<=0:
                reason='contact_or_unresolved';break
            if failure and not any(sim.velocity):
                reason=failure;break
            if arrived and not any(sim.velocity):
                reason='arrived' if dist(sim.pose,goal)<=world.xy_tol and (world.yaw_tol<0 or
                         abs(delta(sim.pose[2],goal[2]))<=world.yaw_tol) else 'endpoint_error'
                break
    finally:sensor.close()
    # Unsuccessful runs terminate the virtual trial; a moving failure is never counted as arrival.
    stats=dict(scene=world.name,status=reason,t=round(t,3),goal=goal,final=sim.pose,
               error=dist(sim.pose,goal),best=dmin,length=distance,turn=rotation,stops=pauses,guard=rejects,
               clearance_lower=margin,plans=len(plan),still=not any(sim.velocity),alternatives=substitutions,
               plan_p95=float(np.percentile(plan,95)) if plan else None,
               control_p95=float(np.percentile(control,95)) if control else None)
    folder.mkdir(parents=True,exist_ok=True)
    if mission:
        stats.update(mission.stats())
        events=sorted(events+mission.events,key=lambda e:e[0])
    (folder/'trace.json').write_text(json.dumps(dict(log=log,events=events)))
    (folder/'stats.tmp').write_text(json.dumps(stats))
    (folder/'stats.tmp').replace(folder/'stats.json')
    return stats

if __name__=='__main__':
    out=Path('../loops')/sys.argv[1]
    cases=indoor_cases()
    for label in sys.argv[2].split(','):
        mode,*flags=label.split('+')
        alternatives=next((f for f in flags if f in ('straight','checked','project')),None)
        file,refresh=params(mode,alternatives in ('straight','checked'))
        with Native(file,angle=.20 if 'pose' in flags else -1.) as nav:
            for name in sys.argv[3:] or list(cases)[:16]:
                assert ('pose' in flags)==(cases[name].yaw_tol>=0)
                if Path('../STOP').exists():raise SystemExit('Offline work paused')
                dest=out/label/name
                if (dest/'stats.json').exists():continue
                first=None
                if 'record' in flags:
                    # One pre-existing route at time zero, never subsequent logged observations or paths.
                    first=next(c['recorded'] for c in json.loads(Path('cases.json').read_text())
                               if name=='pair'+str(c['gen']))
                r=run(cases[name],nav,refresh,dest,project=alternatives,vary='phase' in flags,
                      first_path=first,stepper=change_world)
                print(label,name,r['status'],r['t'],round(r['length'],3),round(r['error'],3),r['guard'],flush=True)
