"""Confirmed position goals for an active indoor field session."""
import argparse
import fcntl
import math
import signal
from pathlib import Path
import sys
import time

import actionlib
import rosgraph
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from slicer_interfaces.msg import NavigateToPointAction, NavigateToPointGoal, UgvStatus
from slicer_interfaces.srv import Control
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion

from supervise import BASE, BRIDGE, HOLD, MUX, base_sample, fresh, graph_state, require_owner, wait_for_goal_recorder

ACTION = '/ugv/navigate'
RELEASE = '/ugv/control/release'
SESSION = '/ugv/research/field_session'
PICK = '/ugv/research/rviz_target'
NAV_STATUS = '/ugv/internal/navigation_status'


def parse_args():
    parser = argparse.ArgumentParser(prog='./point', description='室内实车发点（米）。确认后发车，结束后恢复 Hold。')
    commands = parser.add_subparsers(dest='command', required=True)
    rel = commands.add_parser('rel', help='车体相对坐标，前和左为正')
    rel.add_argument('forward', type=float)
    rel.add_argument('left', type=float, nargs='?', default=0.)
    absolute = commands.add_parser('map', help='map 绝对坐标')
    absolute.add_argument('x', type=float)
    absolute.add_argument('y', type=float)
    pick = commands.add_parser('confirm', help='确认 RViz 的 2D Nav Goal 选点')
    pick.add_argument('--dialog', action='store_true', help=argparse.SUPPRESS)
    pick.add_argument('--stamp-ns', type=int, help=argparse.SUPPRESS)
    for name, desc in [('status','查看底盘、Guard 和录包'), ('hold','请求 Hold 并核对停车'), ('cancel','取消当前导航动作')]:
        commands.add_parser(name, help=desc)
    return parser.parse_args()


def master():
    return rosgraph.Master(rospy.get_name())


def mux_identity():
    pubs, _, services = graph_state()
    require_owner(pubs, BASE, MUX)
    require_owner(services, HOLD, MUX)
    return master().lookupNode(MUX)


def nav_identity():
    pubs, _, _ = graph_state()
    require_owner(pubs, ACTION+'/status', BRIDGE)
    require_owner(pubs, ACTION+'/result', BRIDGE)
    return master().lookupNode(BRIDGE)


def field_session():
    msg = rospy.wait_for_message(SESSION, String, timeout=2.)
    owner = msg._connection_header['callerid']
    if not owner.startswith('/slicer_indoor_supervisor_') or msg._connection_header.get('latching') != '1':
        raise RuntimeError('研究现场入口尚未就绪')
    pubs, _, _ = graph_state()
    require_owner(pubs, SESSION, owner)
    path = Path(msg.data)
    if not path.is_absolute() or not path.is_dir():
        raise RuntimeError('现场记录目录不可用')
    return path, master().lookupNode(owner)


def snapshot():
    b = base_sample()
    if (not b.base_online or not b.stop_valid or not b.stopped or not b.velocity_valid or
            not fresh(b.velocity.header.stamp) or b.estop or b.manual_override or
            b.nav_goal_id or b.active_velocity_source != 'zero'):
        raise RuntimeError(f'发点需要底盘在线、停稳且由操作员控制；当前 {b.reason or b.active_velocity_source}')
    nav = rospy.wait_for_message(NAV_STATUS, UgvStatus, timeout=2.)
    if nav._connection_header['callerid'] != BRIDGE or not fresh(nav.header.stamp) or nav.goal_id:
        raise RuntimeError('研究导航状态未更新或另一个动作仍在执行')
    return b


def map_pose():
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    tr = buffer.lookup_transform('map','base_link',rospy.Time(),rospy.Duration(2.))
    if not fresh(tr.header.stamp):
        raise RuntimeError('map → base_link 的 TF 已过期')
    p, q = tr.transform.translation, tr.transform.rotation
    yaw = euler_from_quaternion((q.x,q.y,q.z,q.w))[2]
    return p.x,p.y,yaw


def picked():
    m = rospy.wait_for_message(PICK, PoseStamped, timeout=2.)
    if (m.header.frame_id != 'map' or m.header.stamp.is_zero() or
            m._connection_header.get('callerid') != '/slicer_indoor_view' or
            m._connection_header.get('latching') != '1'):
        raise RuntimeError('请在当前研究 RViz 使用 2D Nav Goal 重新选点')
    return m.header.stamp.to_nsec(), m.pose.position.x, m.pose.position.y


def control(name):
    _, _, services = graph_state()
    require_owner(services, name, MUX)
    reply = rospy.ServiceProxy(name, Control)()
    if not reply.accepted:
        raise RuntimeError(reply.reason)


def hold(expected_mux):
    if mux_identity() != expected_mux:
        raise RuntimeError('底盘控制进程已切换，请核对当前现场状态')
    control(HOLD)
    deadline = time.monotonic()+5.
    while time.monotonic()<deadline:
        b = base_sample()
        if b.hold and b.velocity_valid and fresh(b.velocity.header.stamp) and b.stop_valid and b.stopped:
            print('Hold 已生效，底盘反馈已停稳。', flush=True)
            return
    raise RuntimeError('已请求 Hold，底盘尚未确认停稳')


def client():
    c = actionlib.SimpleActionClient(ACTION,NavigateToPointAction)
    if not c.wait_for_server(rospy.Duration(3.)):
        raise RuntimeError('研究导航动作服务不可用')
    return c


def status():
    b = base_sample()
    actual = b.stop_valid and b.velocity_valid and fresh(b.velocity.header.stamp)
    stopped = ('已停稳' if b.stopped else '运动中') if actual else '待确认'
    print(f'底盘 {"在线" if b.base_online else "离线"}  Hold={b.hold}  急停={b.estop}  人工接管={b.manual_override}  {stopped}')
    print(f'Guard/Mux {b.reason or b.active_velocity_source}  速度源 {b.active_velocity_source}  目标 {b.nav_goal_id or "无"}')
    if b.velocity_valid and fresh(b.velocity.header.stamp):
        print(f'底盘反馈 {b.velocity.twist.linear.x:+.3f} m/s  {b.velocity.twist.angular.z:+.3f} rad/s')
    try:
        path,_ = field_session()
    except (rospy.ROSException,RuntimeError):
        print('研究现场会话尚未就绪。')
    else:
        print(f'本次录包 {path / "navigation.bag"}')


def show_dialog(text, *, confirmation=False):
    from PyQt5 import QtWidgets
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    box = QtWidgets.QMessageBox()
    box.setWindowTitle('研究导航 · 发点确认' if confirmation else '研究导航')
    box.setText(text)
    if confirmation:
        box.setStandardButtons(box.Yes | box.No)
        box.button(box.Yes).setText('确认并发车')
        box.button(box.No).setText('取消')
        box.setDefaultButton(box.No)
        box.setEscapeButton(box.No)
    return box.exec_() == box.Yes


def send(args):
    session, nav, mux = field_session(), nav_identity(), mux_identity()
    b = snapshot()
    x0,y0,yaw = map_pose()
    pick = None
    if args.command=='rel':
        x = x0+args.forward*math.cos(yaw)-args.left*math.sin(yaw)
        y = y0+args.forward*math.sin(yaw)+args.left*math.cos(yaw)
    elif args.command=='confirm':
        pick = picked()
        if args.stamp_ns is not None and pick[0] != args.stamp_ns:
            raise RuntimeError('RViz 选点已被替换')
        _,x,y = pick
    else:
        x,y = args.x,args.y
    if not all(map(math.isfinite,(x0,y0,yaw,x,y))):
        raise ValueError('目标和定位坐标须为有限数')
    dx,dy = x-x0,y-y0
    radius = .20 if pick else .08
    preview = (f'位置目标 map  X={x:.3f}  Y={y:.3f} m\n'
               f'相对当前车体  前 {dx*math.cos(yaw)+dy*math.sin(yaw):+.3f} m，'
               f'左 {-dx*math.sin(yaw)+dy*math.cos(yaw):+.3f} m\n')
    if pick:
        preview += '先去选点。若规划受阻，允许另试一次，在原选点 20 厘米内停稳。\n'
    preview += '确认后发送目标，若处于 Hold 将先 Release。任务结束后恢复 Hold。'
    print(preview, flush=True)
    dialog = getattr(args,'dialog',False)
    yes = show_dialog(preview,confirmation=True) if dialog else input('确认发车？[y/N] ').strip().lower()=='y'
    if not yes:
        print('已放弃发点。')
        return 0
    with (session[0]/'operator_goal.lock').open('a+') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('其他发点正在执行；可用 ./point cancel 或 ./point hold')
        c = client()
        wait_for_goal_recorder(c)
        if (field_session(), nav_identity(), mux_identity()) != (session, nav, mux):
            raise RuntimeError('现场会话已变化，请重新发点')
        current = snapshot()
        if current.control_epoch != b.control_epoch or current.hold != b.hold:
            raise RuntimeError('确认期间底盘控制状态已变化，请重新发点')
        if pick:
            if picked() != pick:
                raise RuntimeError('确认期间 RViz 选点已更改，请重新确认')
            lock.seek(0)
            if lock.read().strip() == str(pick[0]):
                raise RuntimeError('该 RViz 选点已经使用，请重新选点')
        goal = NavigateToPointGoal(mode=NavigateToPointGoal.LOCAL_POSE,xy_tolerance_m=radius,timeout=rospy.Duration(120.))
        goal.local_target.header.frame_id='map'
        goal.local_target.pose.position.x,goal.local_target.pose.position.y=x,y
        goal.local_target.pose.orientation.w=1.
        if pick:
            lock.seek(0)
            lock.truncate()
            lock.write(str(pick[0]))
            lock.flush()
        try:
            if current.hold:
                control(RELEASE)
                deadline = time.monotonic()+2.
                while base_sample().hold:
                    if time.monotonic()>deadline:
                        raise RuntimeError('Release 未得到底盘状态确认')
            if nav_identity()!=nav or mux_identity()!=mux:
                raise RuntimeError('控制进程已切换')
            c.send_goal(goal)
            print('目标已发出。Ctrl-C 可取消并请求 Hold。',flush=True)
            if not c.wait_for_result(rospy.Duration(128.)):
                c.cancel_goal()
                raise RuntimeError('未收到动作终态')
            r=c.get_result()
            if r is None:
                raise RuntimeError('动作结果丢失')
            summary = f'动作结果 {r.code}  {r.reason}'
            if r.position_error_valid:
                summary += f'\n定位距原目标 {100*r.position_error_m:.1f} 厘米'
            print(summary,flush=True)
            succeeded = c.get_state()==GoalStatus.SUCCEEDED and r.code==r.SUCCESS and r.stop_valid and r.stopped
        except KeyboardInterrupt:
            c.cancel_goal()
            raise
        finally:
            hold(mux)
    if dialog:
        show_dialog(summary+'\nHold 已生效，底盘反馈已停稳。')
    return 0 if succeeded else 1


def main():
    args=parse_args()
    try:
        if not rosgraph.is_master_online():
            raise RuntimeError('ROS master 未启动')
        rospy.init_node('slicer_indoor_point',anonymous=True,disable_signals=True)
        if args.command=='status':
            status()
        elif args.command=='hold':
            # Protective Hold also works while field is still running its preview.
            hold(mux_identity())
        elif args.command=='cancel':
            nav_identity()
            c=client()
            cutoff=rospy.Time.now()
            c.cancel_goals_at_and_before_time(cutoff)
            deadline=time.monotonic()+5.
            while time.monotonic()<deadline:
                n=rospy.wait_for_message(NAV_STATUS,UgvStatus,timeout=2.)
                if n._connection_header['callerid']==BRIDGE and n.header.stamp>cutoff and not n.goal_id:
                    print('导航已取消或当前没有活动目标。')
                    break
            else:
                raise RuntimeError('取消尚未得到导航状态确认；可用 ./point hold')
        else:
            return send(args)
        return 0
    except (KeyboardInterrupt,EOFError):
        print('已中止操作。',file=sys.stderr)
        return 130
    except (RuntimeError,ValueError,OSError,rospy.ROSException,tf2_ros.TransformException,rosgraph.MasterException) as exc:
        print(str(exc),file=sys.stderr,flush=True)
        if getattr(args,'dialog',False):
            show_dialog(str(exc))
        return 1


if __name__=='__main__':
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    sys.exit(main())
