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
    gap_override=float(os.environ.get("EXTRA_GAP","0"))
    local=bool(os.environ.get("COMPARE_LOCAL"))
    projected=bool(os.environ.get('USE_PROJECT'))
    if gap_override:
        # Stress only, preserving measurement content and sequence. Hold delivery,
        # then catch up at up to ~33 Hz, never earlier than the recorded receipt.
        k=np.searchsorted(l[:,0],t0,side="right")
        held=l[k-1,1]+gap_override
        l[k:,1]=np.maximum(l[k:,1],held+.03*np.arange(len(l)-k))
        t0,t1,gap=list(compare.gaps(l))[i]
    begin, end = t0-6., t1+3.
    def stamp(t):
        return rospy.Time.from_sec(5000.+float(t))
    clock=rospy.Publisher('/clock',Clock,queue_size=10)
    outs={'stock':[], 'candidate':[], 'no_yaw':[]}
    if local:
        outs.update(local_stock=[],local_candidate=[])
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
    links=[(driver.odom_pub,len(outs)),(driver.measured_pub,2+int(local)),(lio.global_motion,3)]+[(s,1) for s in subscriptions]
    if local:
        local_odom=rospy.Publisher('/lio/odom',Odometry,queue_size=50)
        links.append((local_odom,2))
        if projected:
            # Already projected original poses. Keep identity mounts and origin.
            lio.origin=lio.imu_to_base=np.eye(4)
            lio.variances=[.0025]*3
            lio.last_stamp,lio.last_planar_pose=rospy.Time(),None
            lio.local=local_odom
            class Sink:
                def publish(self,_):pass
            lio.map_reference=lio.base_attitude=Sink()
    for _ in range(160):
        clock.publish(stamp(begin))
        time.sleep(.05)
        if all(p.get_num_connections()>=n for p,n in links):break
    else: raise RuntimeError([(p.resolved_name,p.get_num_connections()) for p,n in links])
    mask = list(rospy.get_param('/candidate/twist1_config'))
    assert mask[11]
    mask[11] = False
    assert mask == rospy.get_param('/no_yaw/twist1_config')
    for node in outs:
        q = rospy.get_param('/' + node + '/process_noise_covariance')
        assert len(q) == 225 and q[11*15+11] == .2
    items=sorted((row[1],key,j) for key,src in [('W',w),('B',b),('L',l)]
                 for j,row in enumerate(src) if begin<=row[1]<=end)
    drive_gap = None
    if os.environ.get("HIDE_DRIVE"):
        # Only a fault injection at estimator inputs. No assumption about
        # how the vehicle would actually move without its chassis link.
        k = np.searchsorted(l[:,0], t0)
        a, z = l[k:k+2,1]
        assert abs(z-a-gap) < 1e-6
        drive_gap = [float(a),float(z)]
        items = [row for row in items if row[1]=='L' or not a<=row[0]<z]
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
            if local:
                msg=Odometry()
                msg.header.stamp=stamp(l[j,0])
                msg.header.frame_id='odom'
                msg.child_frame_id='base_link'
                msg.pose.pose.position.x,msg.pose.pose.position.y=l[j,2:4]
                msg.pose.pose.orientation.z=math.sin(l[j,4]/2)
                msg.pose.pose.orientation.w=math.cos(l[j,4]/2)
                for index in (0,7,35):msg.pose.covariance[index]=.0025
                for index in (14,21,28):msg.pose.covariance[index]=1.e6
                if projected:
                    msg.header.frame_id='camera_init'
                    msg.child_frame_id='body'
                    lio.project(msg)
                    counts[key]+=1
                    continue
                local_odom.publish(msg)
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
    result={'projected':projected,'window':[float(t0),float(t1)],'synthetic':bool(gap_override or drive_gap),'hidden_drive':drive_gap,'input_max_age':max_age if np.isfinite(max_age) else None,'delivery_gap':gap,'sent':counts,'schedule_lag_ms':compare.numbers(np.percentile(lateness,[50,95,100])*1000),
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
