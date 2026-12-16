"""Timing of the original check_teb_ros.py, no additional trial validity rules."""
import csv
import sys
from math import degrees
from pathlib import Path

def events(folder):
    rows=[]
    with (folder/'trace.csv').open() as f:
        for t,stamp,k,v,w,d in csv.reader(f):
            rows.append((float(t),float(stamp),k,float(v),float(w),d))
    keys=('nav','body','phase','stop')
    print(folder, {k:sum(r[2]==k for r in rows) for k in keys})
    last=None
    spans=[]
    for t,s,k,v,w,d in rows:
        if k!='phase' or (v,d)==last:continue
        if last:spans[-1][1]=t
        last=v,d
        spans.append([t,rows[-1][0],v,d])
    for t,end,phase,label in spans:
        if not int(phase)==1:continue
        b=[r for r in rows if r[2]=='body' and t-.06<=r[0]<=end+.06]
        if len(b)<2:continue
        measured=[r for r in rows if r[2]=='stop' and t<=r[0]<=end]
        stop=next((r[0]-t for r in measured if r[4] and 'Confirming measured stop' in label),None)
        print(round(t-rows[0][0],3),label,'dt',round(end-t,3),
              'body n',len(b),'peak w',round(max(abs(r[4])for r in b),3),
              'max gap',round(max(y[0]-x[0]for x,y in zip(b,b[1:])),3),
              'delta yaw',round(degrees(float(b[-1][5])-float(b[0][5])),2),'stop',round(stop,3) if stop else '-')
    times=[r[0] for r in rows if r[2]=='body']
    print('longest body interval s',round(max(b-a for a,b in zip(times,times[1:])),3))

for name in sys.argv[1:]:
    events(Path(name))
