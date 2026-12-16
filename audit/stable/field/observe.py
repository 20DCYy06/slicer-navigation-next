"""Wait for handoff/recording evidence. Real motion is left to the field UI."""
import json
import os
import sys
import time
from pathlib import Path

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan
from slicer_interfaces.msg import UgvStatus
from slicer_interfaces.srv import Control


def require(ok, reason):
    if not ok:
        raise SystemExit(reason)


def fresh(stamp):
    return not stamp.is_zero() and 0 <= (rospy.Time.now() - stamp).to_sec() <= .5


def stopped(m):
    return (m.base_online and fresh(m.header.stamp) and m.stop_valid and m.stopped
            and m.velocity_valid and fresh(m.velocity.header.stamp)
            and m.active_velocity_source == 'zero' and not m.manual_override
            and not m.goal_id and not m.nav_goal_id)


def team(master, base):
    # No service calls, no cancels. A live operator panel alone is not a mission.
    pubs, subs, services = master.getSystemState()
    nodes = {node for _, names in pubs+subs+services for node in names}
    busy = [n for n in nodes if n.startswith(('/scheme1/', '/scheme1_mission',
            '/slicer_operator_ui', '/slicer_air_ground', '/record_', '/rosbag'))]
    require(not busy, '请先让队友正常退出正在使用的节点 ' + ', '.join(sorted(busy)))
    commands, tasks, status = [], {}, []
    def cmd(m):
        if any(abs(x) > 1e-6 for x in (m.linear.x, m.linear.y, m.angular.z)):
            commands.append(True)
    def action(m, topic):
        tasks[topic] = any(s.status in (0,1,6,7) for s in m.status_list)
    listeners = [rospy.Subscriber('/ugv/cmd_vel/mission', TwistStamped, lambda m: cmd(m.twist)),
                 rospy.Subscriber('/teleop/cmd_vel', Twist, cmd)]
    topics = [t for t,_ in pubs if t.endswith('/status') and t.startswith((
        '/ugv/navigate/', '/ugv/base/', '/ugv/navigate_direct/', '/ugv/grasp/',
        '/ugv/calibrate_rtk/', '/scheme1/move_base/', '/ugv/grip/move/'))]
    listeners += [rospy.Subscriber(t, GoalStatusArray, action, callback_args=t) for t in topics]
    if base:
        listeners.append(rospy.Subscriber('/ugv/status', UgvStatus, status.append, queue_size=3))
    deadline = time.monotonic()+3
    time.sleep(.7)
    while (len(tasks)<len(topics) or (base and len(status)<3)) and time.monotonic()<deadline:
        time.sleep(.05)
    require(not commands and len(tasks)==len(topics) and not any(tasks.values()),
            '团队仍有控制输入、活动任务或任务状态不可确认，未交接')
    if base:
        require(len(status)>=3 and all(stopped(m) and not m.estop for m in status[-3:]),
                '当前底盘未确认空闲停稳，或有人工接管、急停，未交接')
        print(json.dumps({'hold':status[-1].hold,'source':status[-1].active_velocity_source}))
    else:
        require(not nodes.intersection({'/slicer_base_driver','/slicer_velocity_mux',
                '/livox_lidar_publisher','/laserMapping','/slicer_gnss'}),'仍有设备节点运行')


def research(master, mode):
    run = Path(os.environ['SLICER_TRIAL_DIR'])
    if mode=='ready':
        deadline=time.monotonic()+12
        while time.monotonic()<deadline and not rospy.has_param('/research/session'):
            time.sleep(.1)
    require(rospy.get_param('/research/session','')==str(run) and
            rospy.get_param('/research/version','')==os.environ['SLICER_TRIAL_REV'],
            '研究 ROS 会话不匹配')
    if mode == 'identify':
        return
    if mode=='screen':
        deadline=time.monotonic()+18
        while time.monotonic()<deadline:
            pubs, subs, _=master.getSystemState()
            if ('/slicer_operator_ui' in dict(subs).get('/slicer_operator_ui/map_point',[]) and
                    '/trial_recorder' in dict(subs).get('/ugv/navigate/result',[]) and
                    any(run.glob('field*.bag.active'))):
                return
            time.sleep(.2)
        raise SystemExit('小屏或录包尚未就绪，保持驻车')
    scans, states = [], []
    readers = [rospy.Subscriber('/ugv/status', UgvStatus, states.append, queue_size=2),
               rospy.Subscriber('/scan', LaserScan, lambda m: scans.append(m.header.stamp), queue_size=2)]
    deadline = time.monotonic()+(45 if mode=='ready' else 4)
    while time.monotonic()<deadline:
        if states and fresh(states[-1].header.stamp):
            m=states[-1]
            if (mode=='status' and scans) or (stopped(m) and m.hold and not m.estop and m.pose_valid and
                                  scans and fresh(scans[-1])):
                break
        time.sleep(.08)
    require(states and fresh(states[-1].header.stamp), '无新鲜底盘状态')
    m=states[-1]
    print('在线',m.base_online,'Hold',m.hold,'停稳',m.stop_valid and m.stopped,
          '急停',m.estop,'控制源',m.active_velocity_source,'定位',m.pose_valid,
          '扫描',bool(scans and fresh(scans[-1])), '任务',m.goal_id or '无', flush=True)
    if mode=='status':
        return
    require(not m.estop, '急停已锁定，不会自动解锁。请现场确认安全后按原有流程处理。')
    require(stopped(m) and m.hold, '尚未确认驻车停稳，保持现状')
    require(m.pose_valid and scans and fresh(scans[-1]), '扫描或定位未就绪，保持驻车')
    pubs, subs, _ = master.getSystemState()
    require('/ugv/internal/slicer_navigate' in dict(subs).get('/ugv/navigate/goal', []),
            '导航 Action 暂不可用')
    if mode=='release':
        require('/slicer_operator_ui' in dict(pubs).get('/cup_nav/emergency_stop',[]) and
                '/slicer_velocity_mux' in dict(subs).get('/cup_nav/emergency_stop',[]),
                '小屏急停连接未确认，保持驻车')
        require('/trial_recorder' in dict(subs).get('/ugv/navigate/result',[]) and
                any(run.glob('field*.bag.active')), '录包未启动，请先查看状态')
        result=rospy.ServiceProxy('/ugv/control/release', Control)()
        require(result.accepted,result.reason)
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            state=states[-1]
            if fresh(state.header.stamp) and not (state.hold or state.estop or state.manual_override):
                print('已解除 Hold，请在研究界面发送目标。')
                return
            time.sleep(.05)
        raise SystemExit('未确认解除 Hold，先查看状态')
    elif mode=='ready':
        params = {k:rospy.get_param(k) for k in (
            '/ugv/motion', '/ugv/internal/move_base','/slicer_local_ekf','/slicer_global_ekf',
            '/slicer_lio_projector','/slicer_scan_filter','/slicer_cloud_to_scan',
            '/slicer_velocity_mux','/slicer_base_driver','/slicer_gamepad',
            '/slicer_arm_cloud_filter','/ugv/internal/slicer_navigate','/point_filter_num','/preprocess'
        ) if rospy.has_param(k)}
        (run/'params.json').write_text(json.dumps(params,indent=2)+'\n')
        require('/ugv/motion' in params and '/ugv/internal/move_base' in params,'参数尚未加载')


if __name__=='__main__':
    mode=sys.argv[1]
    rospy.init_node('slicer_trial_observe', anonymous=True, disable_signals=True)
    master=rosgraph.Master(rospy.get_name())
    if mode=='team':
        team(master,sys.argv[2]=='base')
    else:
        research(master,mode)
