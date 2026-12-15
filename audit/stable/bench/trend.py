"""Motion and planned tangent at each published map path. For diagnosis, not a tracking replay."""
import sys,json,math
from pathlib import Path
import numpy as np

def yaw(path,span):
 if not path:return None
 p=np.array(path)[::-1]
 vec=p[0]-p[1:];r=np.linalg.norm(vec,axis=1)
 ix=np.flatnonzero(r>=span)
 if not len(ix):return None
 return round(math.degrees(math.atan2(*vec[ix[0]][::-1])),2)
def past(data,t):
 if not len(data):return math.nan,math.nan
 i=np.searchsorted(data[:,0],t,side="right")-1
 if i<0 or t-data[i,0]>.25:return math.nan,math.nan
 return data[i,1:3]
def report(d):
 q=json.loads((d/'trial.json').read_text())
 p=np.loadtxt(d/'pose.csv',delimiter=',')
 c=np.loadtxt(d/'planner.csv',delimiter=',',ndmin=2)
 b=np.loadtxt(d/'body.csv',delimiter=',',ndmin=2)
 data=json.loads((d/'plans.json').read_text())
 used=-1
 for t,stamp,frame,path in data:
  if t-used<.46 or frame!='map':continue
  used=t
  idx=np.searchsorted(p[:,0],t,side="right")-1
  if idx<0:continue
  _,x,y,a=p[idx]
  # Sample at t+0.2 s, using only the commands available by that time.
  v,w=past(c,t+.2)
  bv,bw=past(b,t+.2)
  print('%4.1f %.2f %.2f %5.1f  cmd %5.2f %5.2f  mux %5.2f %5.2f '%(t-q['start'],x,y,math.degrees(a),v,w,bv,bw),yaw(path,.1),yaw(path,.4))
for k in sys.argv[1:]:
 print(k)
 report(Path(k))
