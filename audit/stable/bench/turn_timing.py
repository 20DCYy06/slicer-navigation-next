"""Angular timing sensitivity only, without TEB, positioning noise, obstacles or the stop observer."""
import sys, json, itertools, math
from pathlib import Path
import numpy as np
import yaml

from slicer_base.motion_guard import MotionLimits
from slicer_navigation.relative_motion import OpenLoopTurn

limits=MotionLimits(yaml.safe_load(Path('preview/track.yaml').read_text()))
fit=json.load(open('../turn-fit.json'))
tick=.005

def trial(angle,phase,age,delay,gain,lead,rate=.60):
    start=.1
    turn=OpenLoopTurn(start,(0,0,0),math.radians(angle),limits,rate=rate,tolerance=math.radians(10))
    turn.rate=rate  # Same source for all arms. Restore the old rate for ablations.
    poses=[0.]
    speeds=[0.]
    target=command=0.
    zero=None
    queue=round(delay/tick)
    for i in range(1,1601):
        t=i*tick
        poses.append(poses[-1]+(speeds[i-queue-1] if i>queue else 0.)*gain*tick)
        if (i-age-phase)%20==0 and i>age:
            turn.observe(start+(i-age)*tick,(0.,0.,poses[i-age]))
        if i%4==1:
            sample_age=t+start-turn.stamp
            target=turn.command(sample_age=sample_age if lead else 0.)
            if not target and zero is None:zero=t
        if i%10==0:
            command=limits.output((0.,target),(0.,command),.05)[1]
        speeds.append(command)
        if zero and t-zero>1.2:break
    return math.degrees(poses[-1])-angle,zero

def summary():
    data={}
    for desc,delay,gain in [('fit',fit['delay_s'],fit['fit_gain']),('late',.15,1.),('short',.045,1.)]:
        for kind,lead in [('sample',False),('age',True),('triangle',True),('bound',False)]:
            key=desc+'-'+kind
            values=[]
            for goal,phase,age in itertools.product([10.2,12.,15.,20.,25.,35.,45.,75.,90.,135.,175.],(1,6,11,16),(7,13,21,30)):
                rate=.6
                if kind in ('triangle','bound'):
                    rate=min(rate,math.sqrt(limits.angular_acceleration_rps2*math.radians(goal)))
                e,z=trial(goal,phase,age,delay,gain,lead,rate)
                values.append([goal,e,z])
            a=np.array(values)
            sel=a[:,0]<=25.
            e=a[:,1]
            out={'cases':len(e),'outside':int((abs(e)>10).sum()),'small_outside':int((abs(e[sel])>10).sum()),
                 'min_median_max':np.round(np.percentile(e,[0,50,100]),3).tolist(),
                 'abs_p95':round(float(np.percentile(abs(e),95)),3),
                 'time_to_zero_mean':round(float(a[:,2].mean()),3)}
            print(key,out,flush=True)
            data[key]=out
    Path('turn-timing.json').write_text(json.dumps(data,indent=2)+'\n')
if __name__=='__main__':summary()
