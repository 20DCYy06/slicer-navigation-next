"""Portable audit of actuator traces. NumPy only, no ROS environment or hardware."""
import argparse
import csv
from pathlib import Path
import numpy as np


def elapsed_ticks(tick):
    # Same unsigned microsecond clock as driver_core.py. A reset or a long
    # dropout invalidates a trace. Do not unwrap it as a normal interval.
    if not np.isfinite(tick).all():
        raise ValueError('nonfinite clock')
    step=np.diff(tick.astype(np.float64)) % (1<<32)
    if not np.all((0<step)&(step<=300000)):
        raise ValueError('nonconsecutive MCU samples')
    return np.cumsum(np.r_[0.,step*1e-6])


def at(body,t):
    """Zero-order hold using only previously stamped output commands."""
    if not np.all(np.diff(body[:,1])>=0):
        raise ValueError('order')
    ids=np.searchsorted(body[:,1],t,side='right')-1
    if np.any(ids<0):
        raise ValueError('missing command history')
    return body[ids,2:4]


def features(name,a):
    s,e=a['window']
    def window(key):
        v=a[key]
        return v[(v[:,0]>=s)&(v[:,0]<=e)]
    m=window('mcu')
    b=window('body')
    clk=elapsed_ticks(m[:,2])
    status=window('status')
    reason=a['reason'][(a['status'][:,0]>=s)&(a['status'][:,0]<=e)]
    lag=np.diff(m[:,1])
    return dict(task=name,code=int(a['code']),mcu=len(m),
                commands=len(window('cmd')),nav=len(window('nav')),
                wrap=int((np.diff(m[:,2])<0).sum()),
                tick_max_ms=round(np.diff(clk).max()*1000,3),
                host_max_ms=round(lag.max()*1000,3),fresh=int(m[:,-2].sum()),
                manual_samples=int(status[:,4].sum()),hold_samples=int(status[:,6].sum()),
                reverse_body=int((b[:,2]<0).sum()),reverse_mcu=int((m[:,5]<0).sum()),
                spin_samples=sum('spin' in x.lower() for x in reason),
                circle_samples=sum('circl' in x.lower() for x in reason),
                volts=round(np.median(m[:,7]),3))


def save(path,rows):
    with path.open('w') as f:
        writer=csv.DictWriter(f,rows[0].keys(),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path)
    p.add_argument('output',type=Path)
    args=p.parse_args()
    rows=[]
    for src in sorted(args.input.glob('*.npz')):
        with np.load(src,allow_pickle=False) as a:
            rows.append(features(src.stem,a))
    save(args.output,rows)
    print(len(rows),'tasks, no navigation commands at', [r['task'] for r in rows if not r['nav']])
    for k in ('mcu','fresh','wrap','reverse_body','reverse_mcu','spin_samples','circle_samples','manual_samples'):
        print(k,sum(r[k] for r in rows))
