"""Test the existing explore_lite adapter against online rays, Smac, RPP and the motion guard."""
from pathlib import Path
import sys,time,math
import numpy as np
import yaml
from closed_loop import Native,Sensor,indoor_cases,params,run,room,dist,change_world
from mission import FrontierTargets

class Mission:
    """Use known approaches to frontiers. No access to the simulated world or future data."""
    def __init__(self,visible=False,preview=0.,handoff=.30,bearing=False):
        self.visible=visible
        self.bearing=bearing
        self.handoff=.12 if visible=='potential' else handoff
        self.frontier=FrontierTargets()
        self.target=None
        self.retry=0.
        self.events=[]
        self.queries=0
        self.failed_at=None
        self.preview=preview
        self.approach=None

    def stalled(self,t,q):
        if self.failed_at and dist(q,self.failed_at)<.05:return False
        self.failed_at=q
        self.events.append([t,'no_progress',self.target])
        if self.preview:
            # Submit a fresh Smac query along the observed heading. Nothing is sent
            # to the wheels here, and the original task stays unchanged.
            self.approach=(q[0]+self.preview*math.cos(q[2]),q[1]+self.preview*math.sin(q[2]),q[2])
            self.preview=0.
            return True
        self.frontier.exclude(self.target,t+50)
        self.target=None
        self.retry=t+9.
        return True

    def step(self,t,nav,grid,q,goal,dims,velocity,obs,plan):
        x,y,r=dims
        gx,gy=math.floor((goal[0]-x)/r),math.floor((goal[1]-y)/r)
        free=(0<=gy<len(grid) and 0<=gx<grid.shape[1] and grid[gy,gx]==0)
        def request(target,mode):
            if mode:self.queries+=1
            # A position-only dispatch takes the bearing at dispatch. An
            # internal path refresh must not change that terminal heading.
            if self.bearing and target==goal:
                if self.target!=goal:
                    self.arrival_yaw=math.atan2(goal[1]-q[1],goal[0]-q[0])
                target=(*goal[:2],self.arrival_yaw)
            return nav.step(grid,q,target,dims,velocity,obs,plan=mode)
        def reject(target):
            if target==goal:self.retry=t+9.
            else:self.frontier.exclude(target,t+20)
            self.events.append([t,'invalid',target])
        if self.approach is not None:
            p=self.approach
            i,j=math.floor((p[0]-x)/r),math.floor((p[1]-y)/r)
            if dist(p,q)>.30 and 0<=j<len(grid) and 0<=i<grid.shape[1] and grid[j,i]==obs[j,i]==0:
                result=request(p,plan if self.target==p else True)
                if result['global_valid'] and result['valid'] and not result['goal_reached']:
                    if self.target!=p:self.events.append([t,'observe',p])
                    self.target=p
                    return result
            self.target=None
            self.approach=None
            self.retry=0.
            plan=True
        if self.target and self.target!=goal and dist(q,self.target)<=self.handoff:
            if self.visible!='potential':self.frontier.exclude(self.target,t+35)
            self.target=None
        if self.target!=goal and t>=self.retry and free and (self.target is None or plan):
            result=request(goal,True)
            if result['global_valid']:
                self.target=goal
                self.events.append([t,'direct',goal])
                return result
            reject(goal)
            plan=True
        if self.target:
            result=request(self.target,plan)
            if result['global_valid']:return result
            reject(self.target)
            self.target=None
        observed=np.where(grid==255,-1,np.where(grid==0,0,100)).astype('i1')
        if self.visible:observed[obs==254]=100
        for p in self.frontier.candidates(observed,r,x,y,q,goal,t,self.visible):
            result=request(p,True)
            if result['global_valid']:
                self.target=p
                self.events.append([t,'frontier',p])
                return result
            reject(p)
        self.events.append([t,'no_frontier',None])
        return dict(global_plan=[],refreshed=True,global_valid=False,goal_reached=False,
                    valid=False,plan_ms=0.,control_ms=0.)

    def stats(self):
        return dict(frontiers=sum(e[1]=='frontier' for e in self.events),requests=self.queries,
                    failed_plans=sum(e[1]=='invalid' for e in self.events),
                    stalled=sum(e[1]=='no_progress' for e in self.events))

def rooms():
    cases=indoor_cases()
    for angle in (60,90,120,150,180,-90,-150):
        yaw=math.radians(angle)
        x,y=1.5*math.cos(yaw),1.5*math.sin(yaw)
        test=room('direction'+str(angle),(0.,0.,0.),(x,y,yaw))
        cases[test.name]=test
    for w in [
        room('u_exit',(.015,.025,0.),(2.5,.025,0.),
             [(-1.1,1.2,-1.15,-1.),(-1.1,1.2,1.,1.15),(1.1,1.2,-1.,1.)]),
        room('wall',(.015,.025,0.),(3.,.025,0.),[(1.5,1.6,-2.,1.4)]),
        room('blind_turn',(.015,.025,0.),(-1.8,.3,math.pi),[(.55,.68,-.5,.05)]),
        room('no_exit',(.015,.025,0.),(2.,.025,0.),
             [(-1.1,-1.,-1.,1.),(-1.1,1.2,-1.15,-1.),(-1.1,1.2,1.,1.15),(1.1,1.2,-1.,1.)])]:
        cases[w.name]=w
    return cases

def evaluate(folder,labels,cases,names,limit=165.,sensor=Sensor):
    for label in labels.split(','):
        mode,*flags=label.split('+')
        alternatives=next((f for f in flags if f in ('straight','checked','project')),None)
        file,refresh=params(mode,alternatives in ('straight','checked'))
        preview=yaml.safe_load(Path(file).read_text())['/**']['ros__parameters']['Follow']['lookahead_dist']
        # Independent factors. Keep the old combined "potential" trial reproducible.
        ranking=next((f for f in flags if f in ('route','potential')),'visible' in flags)
        xy=.04 if 'split' in flags else (.07 if 'margin' in flags else .08)
        with Native(file,xy=xy) as nav:
            for name in names:
                if Path('../STOP').exists():raise SystemExit('Paused')
                dest=folder/label/name
                if (dest/'stats.json').exists():continue
                start=time.monotonic()
                r=run(cases[name],nav,refresh,dest,limit=limit,project=alternatives,
                      vary='phase' in flags,stepper=change_world,
                      blind=(-45.,45.) if 'wideblind' in flags else (-11.,9.),
                      mission=Mission(ranking,preview if 'observe' in flags else 0.,
                                      preview if 'handoff' in flags else .30,
                                      bearing='bearing' in flags),sensor_factory=sensor)
                print(label,name,r['status'],r['t'],round(r['length'],3),round(r['error'],3),
                      r['guard'],r['frontiers'],r['failed_plans'],r['stalled'],
                      round(time.monotonic()-start,2),flush=True)
if __name__=='__main__':
    evaluate(Path('../loops')/sys.argv[1],sys.argv[2],rooms(),sys.argv[3:])
