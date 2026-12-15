"""Replay published wheel, fresh MCU and projected planar motion in original receipt order."""
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
import rospy
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

import compare
from driver_node import BaseDriver, StopObservation
from lio_projector import LioProjector


def run(i, dst):
    assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:12130' and not Path('/dev/input').exists()
    rospy.init_node('causal_localization_inputs')
    assert rospy.get_param('/use_sim_time')
    w,b,l,g=compare.inputs(Path('../observed/20261213T080011.278717Z'))
    t0, t1, gap = list(compare.gaps(l))[i]
    begin, end = t0-6., t1+3.
    def stamp(t):
        return rospy.Time.from_sec(5000.+float(t))
    clock=rospy.Publisher('/clock',Clock,queue_size=10)
    outs={'stock':[], 'candidate':[]}
    def receive(msg,name):
        p,q,m=msg.pose.pose.position,msg.pose.pose.orientation,msg.twist.twist
        outs[name].append([msg.header.stamp.to_sec()-5000,rospy.Time.now().to_sec()-5000,
                           p.x,p.y,2.*math.atan2(q.z,q.w),m.linear.x,m.linear.y,m.angular.z])
    subscriptions=[rospy.Subscriber('/compare/'+name, Odometry, receive, callback_args=name,queue_size=100)
                   for name in outs]
    driver=BaseDriver.__new__(BaseDriver)
    driver.still=StopObservation(.01,.05,1.,.3)
    driver.odom_pub=rospy.Publisher('/ugv/internal/wheel_odom',Odometry,queue_size=50)
    driver.measured_pub=rospy.Publisher('/ugv/internal/measured_twist',TwistWithCovarianceStamped,queue_size=50)
    lio=LioProjector.__new__(LioProjector)
    lio.global_motion=rospy.Publisher('/lio/global_motion',TwistWithCovarianceStamped,queue_size=50)
    links=[(driver.odom_pub,2),(driver.measured_pub,1),(lio.global_motion,2)]+[(s,1) for s in subscriptions]
    for _ in range(160):
        clock.publish(stamp(begin))
        time.sleep(.05)
        if all(p.get_num_connections()>=n for p,n in links):break
    else: raise RuntimeError([(p.resolved_name,p.get_num_connections()) for p,n in links])
    items=sorted((row[1],key,j) for key,src in [('W',w),('B',b),('L',l)]
                 for j,row in enumerate(src) if begin<=row[1]<=end)
    counts={k:0 for k in ('W','B','L')}
    lateness=[]
    max_age=float(os.environ.get('INPUT_MAX_AGE', 'inf'))
    start=time.monotonic()
    last=begin
    for rx,key,j in items:
        # Don't fast-forward quiet intervals or move queued LIO ahead of its receipt.
        while last<rx:
            last=min(last+.005,rx)
            wait=(last-begin)-(time.monotonic()-start)
            if wait>0:time.sleep(wait)
            clock.publish(stamp(last))
        lateness.append(time.monotonic()-start-(rx-begin))
        if key=='W':
            t,_,x,y,yaw,v,_,a,_=w[j]
            driver.publish_odom(stamp(t),(x,y,yaw,v,a))
        elif key=='B':
            t,_,v,a=b[j,:4]
            driver.update_velocity(rx,stamp(t),v,a,(0,)*4)
        else:
            dt=l[j,0]-l[j-1,0]
            if not (.02<=dt<=.25):continue
            if rx-(l[j-1,0]+dt/2)>max_age:continue
            lio.last_planar_pose=tuple(l[j-1,2:5])
            lio.publish_motion(*l[j,2:5],dt,stamp(l[j-1,0]+dt/2))
        counts[key]+=1
    clock.publish(stamp(end))
    time.sleep(.25)
    out={k:np.array(v) for k,v in outs.items()}
    np.savez_compressed(dst/'tracks.npz',**out)
    print('sent',counts,'received', {k:len(a) for k,a in out.items()})
    result={'input_max_age':max_age if np.isfinite(max_age) else None,'delivery_gap':gap,'sent':counts,'schedule_lag_ms':compare.numbers(np.percentile(lateness,[50,95,100])*1000),
            'measurement':{},'trajectory':{}}
    t,u=t0-.1,t1+.5
    ref=compare.change(l,t,u)
    for key,p in {'lio':l,'recorded':g,**out}.items():
        if key in out:
            assert len(p)>100 and p[0,0]<t-1 and p[-1,0]>u+1
            result['trajectory'][key]=[len(p),int((np.diff(p[:,0])<0).sum())]
            # Compare the last estimate for repeated or corrected timestamps.
            p=p[np.argsort(p[:,0],kind='stable')]
        a=compare.change(p,t,u)
        result['measurement'][key]=compare.numbers([np.linalg.norm(a[:2]),np.degrees(a[2]),
            np.linalg.norm(a[:2]-ref[:2]),np.degrees(compare.value(a[2]-ref[2]))])
    print(result)
    (dst/'result.tmp').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    (dst/'result.tmp').replace(dst/'result.json')


if __name__=='__main__':
    run(int(sys.argv[1]),Path(sys.argv[2]))
