"""One field seat. The team's ROS master, installed units and current stay in place."""
import fcntl
import json
import os
import shutil
import socket
import subprocess as sp
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
HOME = Path.home()
DATA = HOME/'workspace/data/field-1217'
CURRENT = HOME/'.config/slicer/services/workspace/current'
TEAM = '394c85924cf88228e9cfc272598b5f54bc6de0a3'
RUNTIME = Path(os.environ['XDG_RUNTIME_DIR'])
LINK = RUNTIME/'slicer-trial-1217'
MARKER = HOME/'.local/state/slicer-field/estop'
ROLES = ('base','rtk','localization','navigation','vision')
STACK, BAG, UI = ('slicer-trial-' + n + '.service' for n in ('a','bag','ui'))
LIB = ROOT/'release/install/lib'
NEUTRAL = {k:os.environ[k] for k in ('HOME','USER','PATH','XDG_RUNTIME_DIR',
                                     'DBUS_SESSION_BUS_ADDRESS','LANG')}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def execute(*args, capture=False, env=None, limit=35):
    p = sp.run(args, env=env, stdout=sp.PIPE if capture else None,
               text=True, timeout=limit, check=True)
    return p.stdout.strip() if capture else None


def unit(role):
    return 'slicer-field-' + role + '.service'


def ctl(*args):
    return execute('systemctl','--user',*args,capture=True,limit=50)


def active(name):
    p=sp.run(['systemctl','--user','is-active',name],stdout=sp.PIPE,text=True,timeout=5)
    state=p.stdout.strip()
    require(state in ('active','inactive','unknown','failed'), name+' 正在切换或无法查询 '+state)
    return state=='active'


def team_version():
    version=CURRENT.resolve(strict=True)
    require(active(unit('master')) and version.name==TEAM and
            (RUNTIME/'slicer-field/release').read_text().strip()==str(version),
            '团队版本或 ROS 主服务已变动，请重新核对交接环境')
    return str(version)


def team_idle(base):
    for file in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args=file.read_bytes().split(b'\0')
        except (PermissionError,ProcessLookupError,FileNotFoundError):
            continue
        require(not (b'-m' in args and b'mission' in args or
                     any(b'roslaunch' in x and b' ' not in x for x in args[:2])
                     and any(b'scheme1_amcl' in x for x in args)),
                '检测到比赛任务或 AMCL 启动进程，请先由队友正常退出')
    out=execute(sys.executable,'observe.py','team','base' if base else 'empty',
        env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:11311'),capture=True,limit=10)
    return json.loads(out.splitlines()[-1]) if base else {}


def owner(role, action):
    execute(CURRENT/'run','service',action,role,env=NEUTRAL,limit=55)


def dropin(role):
    return RUNTIME/'systemd/user'/(unit(role)+'.d')/'90-slicer-trial-1217.conf'


def exclude_team(enable):
    # Only in /run, only until hand-back or reboot. Inhibit accidental restarts.
    content='[Unit]\nConditionPathExists=!'+str(LINK)+'\n'
    for role in ROLES:
        path=dropin(role)
        if enable:
            path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('x') as f:
                f.write(content)
        elif path.exists():
            require(path.read_text()==content,'交接文件已被外部修改 '+str(path))
            path.unlink()
            try:
                path.parent.rmdir()
            except OSError:
                pass
    ctl('daemon-reload')
    for role in ROLES:
        applied=ctl('show',unit(role),'-p','DropInPaths','--value').split()
        require((str(dropin(role)) in applied)==enable,'服务互斥状态未确认 '+role)


def port_free():
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        sock.bind(('0.0.0.0',12177))


def display():
    x=RUNTIME/'gdm/Xauthority'
    if not x.is_file():
        x=HOME/'.Xauthority'
    env=dict(DISPLAY=':0', XAUTHORITY=str(x), QT_QPA_PLATFORM='xcb')
    execute('xdpyinfo',env=dict(os.environ,**env),capture=True,limit=4)
    return [k+'='+v for k,v in env.items()]


def check(rtk=False):
    require(not LINK.exists() and not LINK.is_symlink(),'已有研究会话，请用 ./run status')
    team=team_version()
    require(not any(active(n) for n in (STACK,BAG,UI)) and
            not any(dropin(r).exists() for r in ROLES),'有残留研究服务或交接文件')
    port_free()
    display()
    roles=[r for r in ROLES if active(unit(r))]
    require('vision' not in roles,'请队友先结束视觉作业')
    require('base' in roles,'团队底盘未在线，请核实状态')
    require(not MARKER.exists(),'存在上次急停记录，保留急停')
    free=shutil.disk_usage(DATA.parent).free/2**30
    require(free>3,'录包空间小于 3 GiB')
    state=team_idle(True)
    if not Path('/dev/input/by-id/usb-2563_USB_WirelessGamepad-joystick').exists():
        print('未发现配置中的手柄，请勿依靠手柄接管或急停。')
    print('原版',Path(team).name[:7], *roles, '停稳', 'Hold',state['hold'],
          '剩余 %.1f GiB'%free,'独立端口和桌面可用',flush=True)
    return dict(team=team,roles=roles,previous_hold=state['hold'],rtk=rtk,
                candidate=os.environ['SLICER_TRIAL_REV'],boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip())


def session():
    run=LINK.resolve(strict=True)
    require(run.parent==DATA and (run/'run.json').is_file(),'研究会话目录不匹配')
    return run


def launch(name,log,*args):
    execute('systemd-run','--user','--collect','--service-type=exec','--unit='+name,
            '-p','KillSignal=SIGINT','-p','KillMode=mixed','-p','TimeoutStopSec=30s',
            '-p','StandardOutput=append:'+str(session()/log),'-p','StandardError=inherit',
            ROOT/'env',*args,limit=15)


def observe(mode):
    execute(ROOT/'env',sys.executable,'observe.py',mode,limit=52 if mode=='ready' else 12)


def ui():
    if not active(UI):
        launch(UI,'ui.log','/usr/bin/env',*display(),LIB/'slicer_operator_ui/operator_ui.py')


def hold():
    observe('identify')
    execute(ROOT/'env',LIB/'slicer_bringup/quiesce_node.py',limit=13)


def start(rtk):
    meta=check(rtk)
    run=DATA/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    (run/'ros').mkdir(parents=True)
    (run/'run.json').write_text(json.dumps(meta,indent=2)+'\n')
    for src in (ROOT/'release/release.json', ROOT/'a.launch',ROOT/'SHA256SUMS'):
        if src.is_file():
            shutil.copyfile(src,run/src.name)
    LINK.symlink_to(run)
    print(run,flush=True)
    exclude_team(True)
    team_idle(True)
    for role in ('base','navigation','localization','rtk'):
        if active(unit(role)):
            owner(role,'stop')
    require(not any(active(unit(r)) for r in ROLES),'原设备仍在使用')
    team_idle(False)
    port_free()
    execute(sys.executable,ROOT/'release/service/wait_lidar_ready.py',
            ROOT/'release/install/share/slicer_localization/config/MID360.json',
            ROOT/'release/release.json',limit=49)
    launch(STACK,'a.log','roslaunch','-p','12177',ROOT/'a.launch','physical:=true',
           'marker:='+str(MARKER),'rtk:='+str(rtk).lower())
    launch(BAG,'bag.log',sys.executable,ROOT/'record.py')
    observe('ready')
    ui()
    observe('screen')
    observe('status')
    print('A 版已驻车，正在录包。现场确认后 ./run release，再用小屏 2D Nav Goal 发点。')


def restore():
    run=session()
    meta=json.loads((run/'run.json').read_text())
    if active(STACK):
        hold()
    require(meta['team']==team_version(),'团队版本已改变')
    for name in (UI,BAG,STACK):
        if active(name):
            ctl('stop',name)
    port_free()
    team_idle(active(unit('base')))
    exclude_team(False)
    for r in meta['roles']:
        if not active(unit(r)):
            owner(r,'start')
    if meta['previous_hold'] and 'base' in meta['roles']:
        execute(CURRENT/'install/lib/slicer_bringup/quiesce_node.py',limit=14,
                env=dict(os.environ,ROS_MASTER_URI='http://127.0.0.1:11311'))
    require(all(active(unit(r))==(r in meta['roles']) for r in ROLES),'队友服务状态未恢复')
    deadline=time.monotonic()+15
    while True:
        try:
            state=team_idle('base' in meta['roles'])
            break
        except sp.CalledProcessError:
            if time.monotonic()>=deadline:
                raise
            time.sleep(.4)
    (run/'restored.json').write_text(json.dumps(dict(time=time.time(),team=state))+'\n')
    LINK.unlink()
    print('已恢复原版',TEAM[:7],*meta['roles'],'未启动比赛任务。记录保存在',run)
    if list(run.glob('*.bag.active')):
        print('有未封口的分段，保留原件供离线恢复。')


def main(args):
    if args in (['a'],['a','--rtk'],['restore']):
        lock=(RUNTIME/'slicer-trial-1217.lock').open('a')
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args[0]=='restore':
            if LINK.is_symlink():
                restore()
            else:
                print('没有需要交还的研究会话。')
        else:
            start('--rtk' in args)
    elif args==['check']:
        check()
    elif args==['status']:
        if not LINK.is_symlink():
            print('未切换研究版，团队 current',CURRENT.resolve().name)
            return
        run=session()
        print(run,'导航',active(STACK),'录包',active(BAG),'分段',len(list(run.glob('field*.bag*'))),
              '小屏',active(UI),'剩余 %.1f GiB'%(shutil.disk_usage(run).free/2**30),flush=True)
        if active(STACK):
            observe('status')
    elif args in (['hold'],['release'],['ui']):
        require(LINK.is_symlink() and active(STACK),'没有运行中的研究导航')
        if args==['hold']:
            hold()
        elif args==['ui']:
            ui()
        else:
            require(active(UI) and active(BAG),'请先确认小屏和录包')
            observe('release')
    else:
        sys.exit('用法  ./run check | a [--rtk] | status | release | hold | ui | restore')


if __name__=='__main__':
    try:
        main(sys.argv[1:])
    except (RuntimeError,OSError,sp.SubprocessError,KeyboardInterrupt) as e:
        print('操作未完成',str(e) or '中断',file=sys.stderr)
        if LINK.is_symlink():
            print('先核对车辆停稳。用 ./run status 查状态，./run hold 请求驻车，./run restore 交还。',file=sys.stderr)
        sys.exit(1)
