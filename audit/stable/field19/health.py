"""Passive process / hardware counters while a single private ROS session exists."""
from pathlib import Path
import json,os,sys,time,shutil
p=Path('/proc');t=Path('/sys/class/thermal');cpu=Path('/sys/devices/system/cpu/cpufreq')
def read(f):
 try:return f.read_text().strip()
 except OSError:return ''
link=Path('/run/user')/str(os.getuid())/'slicer-trial-1217'
d=link.resolve(strict=True)
assert d==Path(os.environ['SLICER_TRIAL_DIR']) and d.parent==Path(__file__).resolve().parents[1]/'runs'
sensors={read(f/'type'):f/'temp' for f in t.glob('thermal_zone*')}
freq={f.name:f/'scaling_cur_freq' for f in cpu.glob('policy*')}
target=set();j=0
with (d/'runtime.jsonl').open('a',buffering=1) as out:
 while link.resolve()==d:
  if j%12==0:
   target={f.parent for f in p.glob('[0-9]*/comm') if read(f) in ('move_base','record','laserMapping','livox_ros_drive','slicer_velocity','slicer_base_dri','navigate_server')}
  u=dict(wall_ns=time.time_ns(),mono_ns=time.monotonic_ns(),raw_ns=time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW),free=shutil.disk_usage(d).free,cpu=read(p/'stat').splitlines()[0],pressure=read(p/'pressure/cpu'),temp_mC={k:read(f) for k,f in sensors.items()},freq_kHz={k:read(f) for k,f in freq.items()},proc={})
  for task in target:
   stat=read(task/'stat')
   if not stat: continue
   name=read(task/'comm')
   row={'stat':stat,'schedstat':read(task/'schedstat')}
   if name=='move_base':
    row['threads']={f.parent.name:read(f) for f in (task/'task').glob('*/schedstat')}
   u['proc'][task.name]=row
  print(json.dumps(u,separators=(',',':')),file=out)
  j+=1;time.sleep(.5)
