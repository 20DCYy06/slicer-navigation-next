"""Test the existing explore_lite adapter against online rays, Smac, RPP and the motion guard."""
from pathlib import Path
import sys,time,math
import numpy as np
from closed_loop import Native,Sensor,indoor_cases,params,run,room,dist,change_world
from mission import FrontierTargets

class Mission:
    """Use known approaches to frontiers. No access to the simulated world or future data."""
    def __init__(self,visible=False):
        self.visible=visible
        self.frontier=FrontierTargets()
        self.target=None
        self.retry=0.
        self.events=[]
        self.queries=0
        self.failed_at=None

    def stalled(self,t,q):
        if self.failed_at and dist(q,self.failed_at)<.05:return False
        self.failed_at=q
        self.events.append([t,'no_progress',self.target])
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
            return nav.step(grid,q,target,dims,velocity,obs,plan=mode)
        def reject(target):
            if target==goal:self.retry=t+9.
            else:self.frontier.exclude(target,t+20)
            self.events.append([t,'invalid',target])
        if self.target and self.target!=goal and dist(q,self.target)<=(.12 if self.visible=='potential' else .30):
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
        file,refresh=params(mode)
        with Native(file) as nav:
            for name in names:
                if Path('../STOP').exists():raise SystemExit('Paused')
                dest=folder/label/name
                if (dest/'stats.json').exists():continue
                start=time.monotonic()
                r=run(cases[name],nav,refresh,dest,limit=limit,project='project' in flags,
                      vary='phase' in flags,stepper=change_world,
                      mission=Mission('potential' if 'potential' in flags else 'visible' in flags),sensor_factory=sensor)
                print(label,name,r['status'],r['t'],round(r['length'],3),round(r['error'],3),
                      r['guard'],r['frontiers'],r['failed_plans'],r['stalled'],
                      round(time.monotonic()-start,2),flush=True)
if __name__=='__main__':
    evaluate(Path('../loops')/sys.argv[1],sys.argv[2],rooms(),sys.argv[3:])
