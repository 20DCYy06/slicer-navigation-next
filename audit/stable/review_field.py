#!/usr/bin/python3
"""Offline review of sealed, possibly split, field bags. Never registers a ROS node."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re
import struct

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rosbag
from rospy.numpy_msg import numpy_msg

NAV = '/ugv/navigate/'
PRIVATE = '/ugv/internal/'
MB = PRIVATE+'move_base/'
GRID = MB+'global_costmap/costmap'
PLAN = MB+'GlobalPlanner/plan'
GUARD = PRIVATE+'guard_debug'
SPEED = {PRIVATE+'body_velocity':'command', PRIVATE+'nav_velocity':'candidate'}
TIMING = ('/scan','/lio/odom','/livox/lidar','/cloud_registered_body',MB+'local_costmap/costmap')
WANTED = set(TIMING) | set(SPEED) | {
    NAV+'goal', NAV+'cancel', NAV+'result', NAV+'feedback', '/ugv/status',
    MB+'goal', MB+'result', PRIVATE+'base_status', '/cup_nav/emergency_stop',
    GUARD, GRID, PLAN}


def xy(pose):
    return [pose.position.x, pose.position.y]


def stamp(raw):
    _,seconds,ns=struct.unpack_from('<III',raw)
    return seconds+ns*1e-9


def read(directory):
    paths=sorted(directory.glob('*.bag'),key=lambda p:[
        int(x) if x.isdigit() else x for x in re.split(r'(\d+)',p.name)])
    pending=sorted(p.name for p in directory.glob('*.bag.active'))
    if not paths:
        raise SystemExit('尚无已封口录包。保留 .active 原件，必要时在副本上恢复。')
    events=defaultdict(list)
    actions,counts,files={},Counter(),[]
    grid=None
    ended=None
    for p in paths:
        print('Reading',p.name,flush=True)
        with rosbag.Bag(str(p),'r') as bag:
            if not bag.get_message_count():
                continue
            info=bag.get_type_and_topic_info().topics
            counts.update({t:v.message_count for t,v in info.items()})
            ended=bag.get_end_time()
            files.append([p.name,bag.get_start_time(),ended])
            for topic,raw,receipt in bag.read_messages(topics=WANTED,raw=True):
                t=receipt.to_sec()
                if topic in TIMING:
                    events[topic].append((t,stamp(raw[1])))
                    continue
                if topic==GRID:
                    grid=(t,raw[1])
                    continue
                m=raw[4]().deserialize(raw[1])
                if topic==NAV+'goal':
                    g=m.goal
                    actions[m.goal_id.id]=dict(start=t,goal_id=m.goal_id.id,
                        map_xy=xy(g.local_target.pose) if g.mode==g.LOCAL_POSE else None,
                        mode='map' if g.mode==g.LOCAL_POSE else 'WGS84',yaw_required=g.has_yaw)
                elif topic==NAV+'feedback':
                    a=actions.get(m.status.goal_id.id)
                    if a and m.feedback.projected_target_valid and a['mode']=='WGS84':
                        a['map_xy']=xy(m.feedback.projected_target.pose)
                elif topic==NAV+'result':
                    a=actions.get(m.status.goal_id.id)
                    if a is None:
                        events['unmatched'].append((t,m.status.goal_id.id))
                        continue
                    r=m.result
                    a.update(end=t,result=r.code,reason=r.reason,status=m.status.status,
                             stopped=r.stopped if r.stop_valid else None,error_source=r.error_source,
                             reported_error_m=r.position_error_m if r.position_error_valid else None,
                             picture=grid)
                elif topic==NAV+'cancel':
                    events['cancels'].append((t,m.id))
                elif topic==MB+'goal':
                    events['legs'].append((t,m.goal_id.id,*xy(m.goal.target_pose.pose)))
                elif topic==MB+'result':
                    events['leg_results'].append((t,m.status.goal_id.id,m.status.status))
                elif topic=='/ugv/status':
                    events['state'].append((t,m.goal_id,m.phase,m.navigation_reason,m.hold,m.estop,
                                            m.manual_override,m.pose_valid,m.base_online))
                    if m.pose_valid and m.pose.header.frame_id=='map':
                        events['poses'].append((t,*xy(m.pose.pose)))
                elif topic==PRIVATE+'base_status':
                    if m.velocity_valid and m.base_online:
                        events['measured'].append((t,m.velocity.twist.linear.x,
                             m.velocity.twist.angular.z,m.velocity.header.stamp.to_sec()))
                elif topic in SPEED:
                    events[SPEED[topic]].append((t,m.twist.linear.x,m.twist.angular.z))
                elif topic==GUARD:
                    for value in m.status:
                        data={v.key:v.value for v in value.values}
                        events['guard'].append((t,value.message,data.get('trigger','')))
                elif topic==PLAN and m.header.frame_id=='map' and m.poses:
                    events['routes'].append((t,np.array([xy(p.pose) for p in m.poses])))
                elif topic=='/cup_nav/emergency_stop' and m.data:
                    events['emergency'].append((t,))
    for a in actions.values():
        if 'end' not in a:
            a.update(end=ended,result=None,reason='缺少终态',stopped=None,reported_error_m=None,
                     status=None,error_source=None,picture=grid)
    return list(actions.values()),events,dict(files=files,pending=pending,counts=counts,
                                             orphan_results=events['unmatched'])


def percentile(x,n=95):
    return float(np.percentile(x,n)) if len(x) else None


def reduce_action(a,events):
    start,end=a['start'],a['end']
    samples={k:[p for p in v if start<=p[0]<=end] for k,v in events.items()}
    for k in ('poses','measured','candidate','command'):
        samples[k]=np.asarray(samples.get(k,[]),dtype=float).reshape(-1,4 if k=='measured' else 3)
    a['duration_s']=end-start
    a['legs']=samples.get('legs',[])
    a['leg_results']=samples.get('leg_results',[])
    a['confirmed_success']=a['result']==0 and a['status']==3 and a['stopped'] is True
    a['emergency_requests']=len(samples.get('emergency',[]))
    a['cancel_requests']=[t for t,ident in samples.get('cancels',[]) if not ident or ident==a['goal_id']]
    states=[p for p in samples.get('state',[]) if p[1]==a['goal_id']]
    a['states']=[]
    for t,_,phase,reason,*flags in states:
        if not a['states'] or a['states'][-1][1:]!=[phase,reason,*flags]:
            a['states'].append([t,phase,reason,*flags])
    a['guard_hard']=dict(Counter(trigger or reason for _,reason,trigger in samples.get('guard',[])
                                 if 'HARD_STOP' in reason))
    a['gaps']={}
    for topic in (*TIMING,'command','measured'):
        pair=np.array(samples.get(topic,[]))
        if len(pair)>=2:
            dt=np.diff(pair[:,0])
            a['gaps'][topic]=dict(samples=len(pair),interval_p95_ms=percentile(dt)*1000,
                                  max_ms=float(dt.max())*1000)
            if topic in TIMING:
                a['gaps'][topic]['receipt_age_p95_ms']=percentile(pair[:,0]-pair[:,1])*1000
    v=samples['measured']
    if len(v)>1:
        # Pair by receipt, without compensating latency. No ground-truth speed implied.
        cmd=samples['command']
        if len(cmd):
            prev=np.searchsorted(cmd[:,0],v[:,0],side='right')-1
            have=(prev>=0)&(v[:,0]-cmd[prev,0]<=.25)
            err=np.abs(v[have,1:3]-cmd[prev[have],1:3])
            a['unshifted_command_error_p95']=dict(pairs=int(have.sum()),
                                                  mps=percentile(err[:,0]),radps=percentile(err[:,1]))
        dt=np.diff(v[:,3])
        continuous=(dt>0)&(dt<=.25)&(v[:-1,3]>0)
        a['feedback_covered_s']=float(dt[continuous].sum())
        a['wheel_distance_m']=float((np.abs(v[:-1,1])+np.abs(v[1:,1]))[continuous]@dt[continuous]/2)
        a['peak_mps']=float(np.max(np.abs(v[:,1])))
        moving=(np.abs(v[:,1])>.01)|(np.abs(v[:,2])>.05)
        i=np.flatnonzero(moving)
        if len(i):
            a['start_to_motion_s']=float(v[i[0],0]-start)
            a['interior_stops_s']=[float(v[j,3]-v[k+1,3]) for k,j in zip(i,i[1:])
                if j>k+1 and np.all(continuous[k:j]) and v[j,3]-v[k+1,3]>=.25]
    return samples


def segmented(v,cols,limit):
    result=v[:,cols].copy()
    gaps=np.flatnonzero(np.diff(v[:,0])>limit)
    return np.insert(result,gaps+1,np.nan,axis=0).T


def plot(a,samples,picture,output,label):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if font.exists():
        plt.rcParams['font.family']=font_manager.FontProperties(fname=str(font)).get_name()
    plt.rcParams['axes.unicode_minus']=False
    fig=plt.figure(figsize=(13,6.4))
    layout=fig.add_gridspec(2,2,left=.065,right=.98,bottom=.15,top=.84,hspace=.32,wspace=.25)
    panel=fig.add_subplot(layout[:,0])
    axes=[fig.add_subplot(layout[i,1]) for i in range(2)]
    if picture is not None:
        grid=numpy_msg(OccupancyGrid)().deserialize(picture[1])
        info=grid.info
        if grid.header.frame_id=='map' and abs(info.origin.orientation.z)<1e-5:
            origin=info.origin.position
            cells=grid.data.reshape(info.height,info.width)
            colors=np.array([[214,222,229],[251,250,246],[250,224,184],[64,80,96]],dtype='uint8')
            idx=(cells>=0).astype('uint8')+(cells>0)+(cells>=99)
            panel.imshow(colors[idx],origin='lower',interpolation='nearest',
                         extent=[origin.x,origin.x+info.width*info.resolution,
                                 origin.y,origin.y+info.height*info.resolution])
            a['last_grid_s_before_end']=a['end']-picture[0]
    bounds=[]
    routes=samples.get('routes',[])
    for j,(_,route) in enumerate(routes):
        panel.plot(*route.T,color='#8f6caf',lw=.95,alpha=.36,label='全局规划查询' if j==0 else None)
    p=samples['poses']
    if len(p):
        panel.plot(*segmented(p,[1,2],.4),color='#00766c',lw=2.6,label='估计轨迹')
        panel.scatter(*p[0,1:],marker='o',s=55,color='#173760',zorder=4,label='起点')
        panel.scatter(*p[-1,1:],marker='s',s=38,color='#00766c',zorder=4,label='末次定位')
        bounds.extend(p[:,1:])
    for j,(_,_,x,y) in enumerate(a['legs']):
        panel.scatter(x,y,marker='o',s=150,edgecolors='#bd6204',facecolors='none',zorder=5,
                      label='内部目标' if j==0 else None)
        bounds.append([x,y])
    if a.get('map_xy') is not None:
        panel.scatter(*a['map_xy'],marker='x',s=62,color='#b0222e',lw=2,zorder=6,label='原目标')
        bounds.append(a['map_xy'])
    if bounds:
        lo=np.min(bounds,axis=0)
        hi=np.max(bounds,axis=0)
        r=max(1.35,(hi-lo).max()*.61+.3)
        x,y=(hi+lo)/2
        panel.set(xlim=(x-r,x+r),ylim=(y-r,y+r))
        panel.legend(loc='lower left',fontsize=8,ncol=2)
    panel.set_aspect('equal')
    panel.set(xlabel='map  x (m)',ylabel='map  y (m)')
    panel.grid(alpha=.15)
    palette=[('candidate','候选','#9775b5'),('command','仲裁输出','#dc730c'),('measured','底盘反馈','#00766c')]
    hard=[t-a['start'] for t,reason,_ in samples.get('guard',[]) if 'HARD_STOP' in reason]
    for i,ax in enumerate(axes):
        for k,caption,color in palette:
            x,y=segmented(samples[k],[0,i+1],.25)
            ax.plot(x-a['start'],y,lw=1.4,color=color,label=caption)
        if hard:
            ax.vlines(hard,0,1,color='#c32e3d',alpha=.22,transform=ax.get_xaxis_transform(),
                      label='Guard 硬停')
        ax.set_xlim(0,max(.1,a['duration_s']))
        ax.grid(alpha=.2)
        ax.set_ylabel(['前向速度 (m/s)','角速度 (rad/s)'][i])
    axes[0].legend(loc='upper center',bbox_to_anchor=(.5,1.23),ncol=4,fontsize=9)
    axes[-1].set_xlabel('收到任务后的时间 (s)')
    result='成功且已停稳' if a['confirmed_success'] else (
        '缺少终态' if a['result'] is None else '结果码 '+str(a['result']))
    fig.text(.04,.925,f"{label}    {a['mode']}    {result}    {a['duration_s']:.1f} s",fontsize=15)
    fig.text(.04,.044,'背景为收到终态或记录结束前的末次全局代价图。灰色为未知。轨迹来自车载估计，规划查询可能未执行。',fontsize=9)
    fig.savefig(output,dpi=124)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--label',default='')
    args=parser.parse_args()
    out=args.output or args.run/'review'
    out.mkdir(parents=True,exist_ok=True)
    actions,events,report=read(args.run)
    manifest=args.run/'run.json'
    report['version']=json.loads(manifest.read_text()).get('candidate') if manifest.exists() else None
    report['actions']=actions
    if report['pending']:
        print('未读取未封口文件',report['pending'])
    for j,a in enumerate(actions,1):
        picture=a.pop('picture')
        samples=reduce_action(a,events)
        name=out/f'goal-{j:02d}'
        np.savetxt(name.with_suffix('.csv'),samples['poses'],delimiter=',',fmt='%.8f',
                   header='receipt_s,map_x_m,map_y_m',comments='')
        plot(a,samples,picture,name.with_suffix('.png'),f'{args.label}   目标 {j}')
        print(j,a['reason'],f"{a['duration_s']:.2f} s",len(a['legs']),'内部目标')
    dst=out/'results.json'
    dst.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(dst)


if __name__=='__main__':
    main()
