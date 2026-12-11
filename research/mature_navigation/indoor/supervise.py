"""Process lifetime and field handover for the supervised indoor entry points."""
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
import time

import rosgraph
import roslib.packages
import rospy
from geometry_msgs.msg import TwistStamped
from slicer_interfaces.msg import UgvStatus, NavigationVelocity
from slicer_interfaces.srv import Control
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, TriggerResponse
import yaml

HERE=Path(__file__).resolve().parent
REPO=HERE.parents[2]
PY='/usr/bin/python3'


BASE='/ugv/internal/base_status'
BODY='/ugv/internal/body_velocity'
DRIVER='/ugv/internal/driver_status'
NAV='/ugv/internal/nav_velocity'
HOLD='/ugv/control/hold'
MUX='/slicer_velocity_mux'
BASE_DRIVER='/slicer_base_driver'
BRIDGE='/indoor_nav2_navigation'
RESEARCH='/ugv/research'
END_FIELD=RESEARCH+'/end_field'
BAG_PREFIX='/slicer_indoor_bag_'
RECORD_TOPICS = (
    '/tf', '/tf_static', '/odom', '/odometry/global', '/lio/odom',
    '/scan', '/scan_raw', '/cloud_registered_body', RESEARCH+'/map', RESEARCH+'/observed',
    RESEARCH+'/nav2/global_costmap', RESEARCH+'/nav2/local_costmap', RESEARCH+'/nav2/path',
    RESEARCH+'/field_session', RESEARCH+'/rviz_target', RESEARCH+'/nav2/candidate_velocity', NAV,
    '/ugv/internal/guard_debug', '/ugv/internal/guard_sweep', BODY, BASE, DRIVER,
    '/ugv/internal/wheel_odom', '/ugv/internal/mcu_feedback', '/ugv/internal/navigation_status',
    '/ugv/internal/manual_override', '/cup_nav/emergency_stop',
) + tuple('/ugv/navigate/'+channel for channel in ('goal','cancel','status','feedback','result'))


def runtime():
    return Path(os.environ.get('XDG_RUNTIME_DIR','/run/user/'+str(os.getuid())))


def graph_state():
    return tuple(dict(items) for items in rosgraph.Master(rospy.get_name()).getSystemState())


def require_owner(group,topic,owner):
    found=set(group.get(topic,[]))
    expected={owner} if owner else set()
    if found!=expected:
        raise RuntimeError(f'{topic} owners {sorted(found)}; expected {sorted(expected)}')


def check_interfaces(base, navigation=None):
    pubs,subs,services=graph_state()
    for topic,owner in ((BASE,MUX),(BODY,MUX),(DRIVER,BASE_DRIVER),('/ugv/status','/slicer_status'),
                        ('/ugv/internal/manual_override','/slicer_gamepad')):
        require_owner(pubs,topic,owner if base else None)
    if base and BASE_DRIVER not in subs.get(BODY,[]):
        raise RuntimeError('real driver is not subscribed to Mux body output')
    for endpoint in (HOLD,'/ugv/control/release','/ugv/internal/nav_authority'):
        require_owner(services,endpoint,MUX if base else None)
    for topic in (NAV,'/ugv/navigate/status','/ugv/navigate_direct/status','/ugv/base/turn/status',
                  '/ugv/base/go/status','/ugv/calibrate_rtk/status'):
        require_owner(pubs,topic,navigation)


def no_research_nodes():
    graph=graph_state()
    for topic in (RESEARCH+'/observed',RESEARCH+'/map'):
        require_owner(graph[0],topic,None)
    for group in graph:
        for owners in group.values():
            for node in owners:
                if node!=rospy.get_name() and node.startswith(('/slicer_indoor_supervisor_', '/indoor_nav2_',
                        '/slicer_indoor_observed_map')):
                    raise RuntimeError('research node still registered: '+node)


def wait_until(fn,timeout):
    end=time.monotonic()+timeout
    while True:
        try:
            fn()
            return
        except RuntimeError:
            if time.monotonic()>=end: raise
            time.sleep(.1)


def fresh(stamp):
    return not stamp.is_zero() and 0 <= (rospy.Time.now()-stamp).to_sec() < .5


def base_sample():
    status=rospy.wait_for_message(BASE,UgvStatus,timeout=3)
    header=status._connection_header or {}
    if (header.get('callerid')!=MUX or header.get('latching','0')!='0' or not fresh(status.header.stamp)):
        raise RuntimeError('fresh unlatched status from resident Mux required')
    return status


def hold_and_verify(idle_first=True,require_estop=None):
    rospy.wait_for_service(HOLD,timeout=5)
    if idle_first:
        initial=base_sample()
        if initial.manual_override or initial.nav_goal_id or initial.active_velocity_source!='zero':
            raise RuntimeError('operator control or another source active; field handover refused')
    reply=rospy.ServiceProxy(HOLD,Control)()
    if not reply.accepted: raise RuntimeError(reply.reason)
    stamp=rospy.Time.now()
    end=time.monotonic()+6
    while time.monotonic()<end:
        b=base_sample()
        if (b.hold and (require_estop is None or b.estop==require_estop) and not b.manual_override and
                not b.nav_goal_id and b.base_online and b.stopped and b.stop_valid and b.velocity_valid and
                b.active_velocity_source=='zero' and b.velocity.header.stamp>stamp and fresh(b.velocity.header.stamp)):
            return
    raise RuntimeError('no fresh measured stop under Hold')


def marker_file():
    return Path(os.environ.get('XDG_STATE_HOME',Path.home()/'.local/state'))/'slicer-field/estop'


def hold_for_exit():
    # This runs before shutting down the controller, Mux or driver, even on Ctrl-C.
    hold_and_verify(idle_first=False)


def end_field():
    rospy.init_node('slicer_indoor_return',anonymous=True)
    pubs,_,services=graph_state()
    owners=pubs.get(RESEARCH+'/field_session',[])
    if len(owners)!=1 or not owners[0].startswith('/slicer_indoor_supervisor_') or services.get(END_FIELD)!=owners:
        raise SystemExit('现场尚在预检、交接或退出。可在 field 终端按 Ctrl-C，等待退出后再 restore。')
    reply=rospy.ServiceProxy(END_FIELD,Trigger)()
    if not reply.success: raise SystemExit(reply.message)
    print(reply.message,flush=True)


def service(site,action,name):
    subprocess.run([site/'current/run','service',action,name],check=True,timeout=45)


def service_state(name):
    return subprocess.check_output(['systemctl','--user','show','-p','ActiveState','--value',
                                    'slicer-field-'+name+'.service'],text=True,timeout=4).strip()


def check_site(site):
    pin=runtime()/'slicer-field/release'
    if service_state('master')!='active' or Path(pin.read_text().strip()).resolve()!=(site/'current').resolve(strict=True):
        raise RuntimeError('active managed master must belong to the selected current release')


def restore(site):
    check_site(site)
    wait_until(no_research_nodes,4)
    base=service_state('base')
    if base not in ('active','inactive','failed'):
        raise RuntimeError('official base service in transition: '+base)
    marker=marker_file()
    research_estop=marker.with_name('indoor-research-estop')
    alarm=None
    try:
        if research_estop.exists():
            # The official Mux maps its persistent startup marker to Hold. Replay
            # a real latched emergency as well, so Release stays refused after handover.
            alarm=rospy.Publisher('/cup_nav/emergency_stop',Bool,latch=True,queue_size=1)
            alarm.publish(True)
        if base!='active':
            wait_until(lambda: check_interfaces(False),4)
            marker.parent.mkdir(parents=True,exist_ok=True)
            marker.touch(exist_ok=True)
            service(site,'start','base')
        rospy.wait_for_service(HOLD,timeout=8)
        pubs,_,services=graph_state()
        require_owner(pubs,BODY,MUX)
        require_owner(services,HOLD,MUX)
        if rospy.get_param(BASE_DRIVER+'/mock',None) is not False:
            raise RuntimeError('restored base driver is not in real mode')
        hold_and_verify(idle_first=(base=='active' and not research_estop.exists()),
                        require_estop=True if research_estop.exists() else None)
        if research_estop.exists(): research_estop.unlink()
    finally:
        if alarm is not None: alarm.unregister()
    print('Official base and Guard active, measured stopped under Hold. Use current/run service start navigation if needed.',flush=True)


def private_settings(role,settings):
    namespace=RESEARCH+'/indoor_'+role
    rospy.set_param(namespace,settings)
    return ['~'+name+':='+namespace+'/'+name for name in settings]


def stop(p,timeout=7):
    if p.poll() is not None: return
    try:
        os.killpg(p.pid,signal.SIGINT)
        try: p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid,signal.SIGKILL)
            p.wait()
    except ProcessLookupError:
        p.wait()

def wait_for_goal_recorder(client):
    # wait_for_server checks the action server TCP connection. A newly started
    # command-line publisher must also connect to rosbag before its first goal.
    channels=client.action_client
    def connected():
        subscribers=graph_state()[1].get('/ugv/navigate/goal',[])
        if not any(n.startswith(BAG_PREFIX) and channels.pub_goal.impl.has_connection(n)
                   for n in subscribers):
            raise RuntimeError('录包尚未连接本次发点客户端')
    wait_until(connected,5)


def start_recording(work,launch,check):
    bag=work/'navigation.bag'
    node=BAG_PREFIX+str(os.getpid())
    executable=roslib.packages.find_node('rosbag','record')
    if not executable:
        raise RuntimeError('Noetic rosbag/record unavailable')
    if shutil.disk_usage(work).free < 1024**3:
        raise RuntimeError(f'录包目录剩余空间不足 1 GiB：{work}')

    def finish(process):
        # Allow the native writer to drain its queue and close the bag index.
        stop(process,timeout=45)
        if not bag.is_file() or process.returncode != 0:
            raise RuntimeError(f'录包未正常写完，请检查 {work}/recorder.log')
        print(f'录包已保存 {bag}',flush=True)

    launch('recorder',[executable[0],'__name:='+node.lstrip('/'),'--lz4','-O',bag,*RECORD_TOPICS],finish)
    def ready():
        check()
        subscribers=graph_state()[1]
        if not bag.with_suffix('.bag.active').exists() or any(
                node not in subscribers.get(topic,[]) for topic in RECORD_TOPICS):
            raise RuntimeError(f'等待录包写入及话题订阅：{bag}')
    wait_until(ready,8)
    print(f'正在录包 {bag}',flush=True)

def preview_status(preview):
    audit=preview/'bridge.jsonl'
    if audit.exists():
        for line in reversed(audit.read_text().splitlines()):
            try: entry=json.loads(line)
            except ValueError: continue
            if entry.get('type')=='shadow_summary':
                return (f"路径 {entry['paths']} 条，Guard 放行 {entry['guard_allowed']}/{entry['nonzero']} 条非零候选。"
                        f" {entry.get('guard_reasons') or entry['outcome']}")
    return f'详情见 {preview}/bridge.log'


def run(mode,work,site=None):
    print(str(work),flush=True)
    field=mode=='field'
    with ExitStack() as stack:
        children=[]
        def launch(name,args,on_exit=stop):
            log=stack.enter_context((work/(name+'.log')).open('w'))
            p=subprocess.Popen(['setpriv','--pdeathsig','SIGINT','--',*[str(a) for a in args]],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            stack.callback(on_exit,p)
            children.append((name,p))
            return p
        def check():
            for name,p in children:
                if p.poll() is not None: raise RuntimeError(f'{name} exited {p.returncode}; see {work}')
        if field:
            check_site(site)
            if service_state('navigation')!='inactive' or service_state('vision')!='inactive' or service_state('base')!='active':
                raise RuntimeError('field requires official base active, navigation and vision inactive')
            # The child finishes and unregisters its sensor node before field
            # performs the switch. The shell keeps the exclusive indoor lock.
            preview=work/'preflight'
            preview.mkdir()
            print('正在 Hold 下用真实扫描预检车头前方 0.60 m，等待规划、Guard 和停车反馈。',flush=True)
            probe=launch('preflight',[PY,'-u',HERE/'supervise.py','shadow',preview,site])
            if probe.wait(timeout=125)!=0:
                raise RuntimeError(f'本次预检未放行，正式底盘仍持有控制。{preview_status(preview)}')
            children.remove(('preflight',probe))
            print('预检通过。'+preview_status(preview),flush=True)
        if mode=='fake':
            if Path('/dev/c30d').exists(): raise RuntimeError('fake requires isolated /dev')
            launch('master',['roscore','-p','11479'])
            end=time.monotonic()+8
            while not rosgraph.is_master_online():
                check()
                if time.monotonic()>end: raise RuntimeError('private master unavailable')
                time.sleep(.10)
        rospy.init_node('slicer_indoor_supervisor',anonymous=True,disable_signals=True)
        motion=yaml.safe_load((HERE/'motion.yaml').read_text())
        ns='/ugv/motion' if mode=='fake' else RESEARCH+'/motion'
        # rospy remaps individual parameter keys exactly; descendants require
        # their own mapping when the original public interface reads a leaf.
        redirects=(['/ugv/motion:='+ns]+['/ugv/motion/'+k+':='+ns+'/'+k for k in motion]) if field else []
        if mode in ('shadow','field'):
            check_site(site)
            wait_until(no_research_nodes,4)
            vehicle_footprint=rospy.get_param('/ugv/motion/footprint')
            (work/'profiles.json').write_text(json.dumps(dict(resident_footprint=vehicle_footprint,
                research_footprint=motion['footprint'],resident_driver_config=rospy.get_param(BASE_DRIVER+'/hardware_config'),
                resident_driver_root=rospy.get_param(BASE_DRIVER+'/hardware_root','')),indent=2))
            if field:
                if (service_state('navigation')!='inactive' or service_state('vision')!='inactive' or
                        service_state('base')!='active'):
                    raise RuntimeError('field requires official base active, navigation and vision inactive')
                check_interfaces(True)
            pubs,_,services=graph_state()
            for topic,owner in ((BODY,MUX),(BASE,MUX),(DRIVER,BASE_DRIVER)):
                require_owner(pubs,topic,owner)
            require_owner(services,HOLD,MUX)
            if rospy.get_param(BASE_DRIVER+'/mock',None) is not False:
                raise RuntimeError('a real official chassis driver is required')
            if field and rospy.get_param(MUX+'/estop_marker','')!=str(marker_file()):
                raise RuntimeError('managed Mux restart Hold marker differs from field environment')
            hold_and_verify(require_estop=False)
        if mode in ('fake','field'):
            start_recording(work,launch,check)
        if field:
            if marker_file().with_name('indoor-research-estop').exists():
                raise RuntimeError('previous research emergency pending; run restore')
            # Field/restore already share indoor/run's lifetime flock. Also exclude
            # managed current/run service starts while research owns the chassis.
            # A killed supervisor may leave the official service stopped. Keep
            # its next start held even when an unrelated service starts it.
            marker_file().touch(exist_ok=True)
            stack.callback(restore,site)
            service(site,'stop','base')
            control=stack.enter_context((runtime()/'slicer-field-control.lock').open('a'))
            fcntl.flock(control,fcntl.LOCK_EX|fcntl.LOCK_NB)
            if service_state('base')!='inactive': raise RuntimeError('official base still active')
            wait_until(lambda: check_interfaces(False),4)
        rospy.set_param(ns,motion)
        launch('observed',[HERE.parent/'build/indoor/observed_map','_motion_ns:='+ns])
        if mode!='shadow':
            cfg=REPO/'src/slicer_base/config/c30d_v110.yaml'
            marker=marker_file().with_name('indoor-research-estop') if field else (work/'estop')
            mux_args=private_settings('mux',dict(costmap_topic='/ugv/research/observed',lio_topic='/lio/odom',
                start_held=True,grid_freshness_s=.25,allow_unguarded_relative=False,hardware_config=str(cfg),estop_marker=str(marker)))
            launch('mux',[PY,REPO/'src/slicer_base/scripts/velocity_mux.py',*mux_args,*redirects])
            driver=REPO/'src/slicer_base/scripts/driver_node.py'
            driver_args=(private_settings('driver',dict(mock=False,hardware_config=str(cfg),hardware_root=''))
                         if field else ['_mock:=true','_hardware_config:='+str(cfg)])
            launch('driver',[PY,driver,*driver_args,*redirects])
            if field:
                gamepad_args=private_settings('gamepad',dict(config=str(REPO/'src/slicer_base/config/gamepad.yaml'),
                                                           device=os.environ.get('SLICER_GAMEPAD_DEVICE','')))
                launch('gamepad',[PY,REPO/'src/slicer_base/scripts/gamepad_node.py',*gamepad_args])
                launch('status',[PY,REPO/'src/slicer_bringup/scripts/status_node.py','__name:=slicer_status'])
                wait_until(lambda: check_interfaces(True),6)
                hold_and_verify(require_estop=False)
            else:
                launch('plant',[PY,HERE/'fake.py','plant'])
        cmd=[PY,'-u',HERE/'ros1_bridge.py','--run-dir',work]
        if mode=='shadow': cmd.extend(['--shadow','--duration','32','--distance','.60'])
        if mode=='shadow':
            audit={'status_samples':0,'hold_lost':0,'max_feedback_v':0.,'max_feedback_w':0.,
                   'body_samples':0,'max_body_v':0.,'max_body_w':0.,'nav_commands':0}
            def feedback(m):
                audit['status_samples']+=1
                audit['hold_lost']+=int(not (m.hold and m.stopped and m.stop_valid))
                audit['max_feedback_v']=max(audit['max_feedback_v'],abs(m.velocity.twist.linear.x))
                audit['max_feedback_w']=max(audit['max_feedback_w'],abs(m.velocity.twist.angular.z))
            def body(m):
                audit['body_samples']+=1
                audit['max_body_v']=max(audit['max_body_v'],abs(m.twist.linear.x))
                audit['max_body_w']=max(audit['max_body_w'],abs(m.twist.angular.z))
            def navigation(_):
                audit['nav_commands']+=1
            listeners=[rospy.Subscriber(topic,kind,cb,queue_size=5) for topic,kind,cb in [
                ('/ugv/internal/base_status',UgvStatus,feedback),('/ugv/internal/body_velocity',TwistStamped,body),
                ('/ugv/internal/nav_velocity',NavigationVelocity,navigation)]]
        if mode in ('field','fake'):
            launch('view',[PY,HERE/'rviz_view.py','_motion_ns:='+ns,'_dialog:='+('true' if field else 'false')])
        if field:
            launch('rviz',['env','DISABLE_ROS1_EOL_WARNINGS=1','rviz','-d',HERE/'indoor.rviz',
                           '__name:=slicer_indoor_rviz'])
        bridge=launch('bridge',cmd+redirects)
        if field: stack.callback(hold_for_exit)
        if mode=='shadow':
            # If the inputs disappear the bridge either reports the blocker or times out.
            try:
                rc=bridge.wait(timeout=110)
            finally:
                for sub in listeners: sub.unregister()
                (work/'chassis_shadow.json').write_text(json.dumps(audit,indent=2))
            quiet=(audit['status_samples']>0 and audit['body_samples']>0 and
                   not any(audit[k] for k in ('hold_lost','max_body_v','max_body_w','nav_commands')))
            return rc if quiet else 3
        end=time.monotonic()+65
        while time.monotonic()<end:
            check()
            audit=work/'bridge.jsonl'
            if audit.exists() and any(json.loads(l).get('type')=='ready' for l in audit.read_text().splitlines() if l.endswith('}')): break
            time.sleep(.20)
        else: raise RuntimeError('native navigation did not become ready')
        if field:
            wait_until(lambda: check_interfaces(True,BRIDGE),8)
            def view_ready():
                check()
                pubs,subs,_=graph_state()
                require_owner(pubs,RESEARCH+'/rviz_markers','/slicer_indoor_view')
                for topic in (RESEARCH+'/nav2/global_costmap',RESEARCH+'/nav2/local_costmap',RESEARCH+'/nav2/path'):
                    if '/slicer_indoor_rviz' not in subs.get(topic,[]):
                        raise RuntimeError('正在等待 RViz 订阅 '+topic)
            wait_until(view_ready,18)
            hold_and_verify(require_estop=False)
        session=rospy.Publisher(RESEARCH+'/field_session',String,latch=True,queue_size=1)
        session.publish(String(data=str(work)))
        stack.callback(session.unregister)
        if mode=='fake':
            tester=launch('exercise',[PY,'-u',HERE/'fake.py','exercise',work,bridge.pid])
            return tester.wait(timeout=160)
        ending=threading.Event()
        def request_end(_):
            try: hold_for_exit()
            except (RuntimeError,rospy.ROSException,rospy.ServiceException) as exc:
                return TriggerResponse(False,'停车尚未确认：'+str(exc))
            ending.set()
            return TriggerResponse(True,'Hold 已确认停稳，正在保存录包并恢复正式底盘。')
        stop_service=rospy.Service(END_FIELD,Trigger,request_end)
        stack.callback(stop_service.shutdown)
        print('Research navigation ready under Hold · 车辆已停稳。',flush=True)
        print('首测请在另一个终端运行 ./point rel 0.65，核对目标后确认。RViz 的 2D Nav Goal 也会先显示确认框。',flush=True)
        print('停车 ./point hold    状态 ./point status    退出并恢复正式底盘 Ctrl-C',flush=True)
        while not rospy.is_shutdown() and not ending.wait(.25): check()
    return 0


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='end_field':
        end_field()
        sys.exit(0)
    site=Path(sys.argv[3]) if len(sys.argv)>3 else None
    def interrupted(signum,frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    signal.signal(signal.SIGHUP,interrupted)
    if mode=='restore':
        rospy.init_node('slicer_indoor_restore',anonymous=True)
        restore(site)
    else:
        try: sys.exit(run(mode,Path(sys.argv[2]),site))
        except KeyboardInterrupt: sys.exit(130)
