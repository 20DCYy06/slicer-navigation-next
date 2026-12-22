"""Small offline actuator traces for system identification. No ROS node or replay."""
import argparse
from collections import defaultdict
from pathlib import Path
import json
import numpy as np


MCU=('body_mcu_tick_us','body_vx_mps','body_wz_rps','body_target_vx_mps',
     'body_target_wz_rps','wheel_voltage_v','body_rx_monotonic_s','wheel_mcu_tick_us',
     'wheel_rx_monotonic_s','wheel_command_ack_seq','body_status_flags','body_imu_age_ms')
POWER=('wheel_speed_mm_s_abcd','wheel_pwm_ticks_abcd')


def collect(q,out,lab=False):
    import rosbag
    from series import sessions, xyh, NAV, BODY, BASE, GUARD, T
    import genpy
    topics={'/ugv/status':'status', NAV:'nav', BODY:'body', BASE:'base',
            '/ugv/internal/mcu_feedback':'mcu','/odom':'odom','/lio/odom':'lio',
            T+'command':'cmd',GUARD:'guard'}
    segs,tasks=sessions(q,lab)
    out.mkdir(exist_ok=True,parents=True)
    for key,task in tasks.items():
        target=out/(key+'.npz')
        start,end=float(task['send_s']),float(task['result_s'])
        if target.exists():
            with np.load(target,allow_pickle=False) as a:
                if tuple(a['window'])!=(start,end) or a['mcu'].shape[1]!=2+len(MCU)+10:
                    raise ValueError('changed window or schema, use new folder')
            continue
        data=defaultdict(list)
        for s in segs:
            if s['session']!=task['session'] or float(s['start'])>end+.1 or float(s['end'])<start-.6:
                continue
            with rosbag.Bag(str(q/'runs'/s['session']/s['file'])) as bag:
                for k,m,t in bag.read_messages(topics=list(topics),start_time=genpy.Time.from_sec(start-.6),
                                                end_time=genpy.Time.from_sec(end+.1)):
                    topic=topics[k]
                    pre=(t.to_sec(),m.header.stamp.to_sec())
                    if topic=='status':
                        v=(m.phase,m.stopped,m.manual_override,m.estop,m.hold)
                        data['reason'].append(m.navigation_reason)
                    elif topic in ('base','nav','body','cmd'):
                        x=m.velocity if topic=='base' else m
                        v=(x.twist.linear.x,x.twist.angular.z)
                        if topic=='base':
                            v+= (x.header.stamp.to_sec(),m.velocity_valid,m.stop_valid,m.stopped)
                            data['owner'].append(m.active_velocity_source)
                    elif topic in ('odom','lio'):
                        v=(*xyh(m.pose.pose),m.twist.twist.linear.x,m.twist.twist.angular.z,m.twist.twist.linear.y)
                    else:
                        d={p.key:p.value for a in m.status for p in a.values}
                        if topic=='guard':
                            v=tuple(float(d.get(n,np.nan)) for n in
                                ('requested_v_mps','requested_w_radps','output_v_mps','output_w_radps','elapsed_ms'))
                            data['guard_reason'].append(' '.join(a.message for a in m.status))
                        else:
                            vals=[float(d[n]) if d.get(n) not in (None,'','None') else np.nan for n in MCU]
                            for ax in POWER:
                                vals.extend(json.loads(d[ax]))
                            v=(*vals,d['body_fresh']=='True',d['wheel_fresh']=='True')
                    data[topic].append((*pre,*v))
        arrays={k:np.asarray(v) for k,v in data.items()}
        # A controller can publish only stale commands (A04), or a task can
        # stop before the local planner even starts. Preserve an empty stream.
        for name in ('cmd','nav'):
            arrays.setdefault(name,np.empty((0,4)))
        for k in ('mcu','status','body','nav','cmd','odom','base','guard'):
            if k not in arrays or (np.diff(arrays[k][:,0])<0).any():
                raise ValueError((key,k))
        tmp=target.with_suffix('.partial')
        with tmp.open('wb') as f:
            np.savez_compressed(f,window=[start,end],code=int(task['code']),**arrays)
        with np.load(tmp,allow_pickle=False) as a:
            for k in a.files:
                if k in arrays and arrays[k].shape!=a[k].shape:raise ValueError(k)
        tmp.replace(target)
        print(key,len(data['mcu']),target.stat().st_size,min(arrays['body'][:,2]),
              [v for v in sorted(set(data['reason'])) if 'spin' in v.lower()],flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('q',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--lab',action='store_true')
    a=p.parse_args()
    collect(a.q,a.out,a.lab)
