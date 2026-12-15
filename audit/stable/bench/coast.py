"""Sensitivity model only. Nominal 20 Hz status with one tick of extra response delay."""
import math
def update(speed, yaw, linear, angular, dt):
    # Approximate motor control at nonzero target. Decay after a zero demand is slower.
    if linear == angular == 0:
        speed = math.copysign(max(0,abs(speed)-dt*(.24+.25*abs(speed))),speed)
        yaw = math.copysign(max(0,abs(yaw)-dt*1.0),yaw)
    else:
        speed += (min(linear,.51)-speed)*(1-math.exp(-dt/.085))
        yaw += (angular-yaw)*(1-math.exp(-dt/.16))
    return speed,yaw

def check():
    import json,numpy as np
    from pathlib import Path
    root=Path(__file__).parents[1]
    stops=json.load((root/'physical.json').open())
    samples={}
    for key,item in stops.items():
        if not item['stops']:continue
        cmd=np.loadtxt(root/'observed'/key/'body_velocity.csv',delimiter=',')
        m=np.loadtxt(root/'observed'/key/'mcu_feedback.csv',delimiter=',')
        v=w=0;pred=[]
        for i,t in enumerate(m[:,0]):
            # Start each step from last prediction, using only causally available commands.
            k=np.searchsorted(cmd[:,0],t-.11,side='right')-1
            x,z=cmd[k,2:4] if k>=0 else (0.,0.)
            if i:v,w=update(v,w,x,z,t-m[i-1,0])
            pred.append([v,w])
        err=np.abs(m[:,2:4]-np.array(pred))
        sel=(np.abs(m[:,2:6]).max(axis=1)>.02)
        print(key[:15], 'v,w abs error med and p95',np.round(np.percentile(err[sel],[50,95],axis=0),3))
        for stop in item['stops']:
            v,w=stop['initial_v'],stop['initial_w']
            coast=v*.075
            for _ in range(80):
                v0=v;v,w=update(v,w,0,0,.05);coast+=.025*(v0+v)
            print('  speed predicted wheel lio',*[round(x,3) if x is not None else '-' for x in (stop['initial_v'],coast,stop['wheel_integral_m'],stop['lio_net_m'])])
if __name__=='__main__':check()
