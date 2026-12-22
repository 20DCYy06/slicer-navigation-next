"""Offline noetic-devel replay. Pinned binary in private build_upstream.sh directory."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import numpy as np
from audit import WINDOWS, LAB


def cases(d):
    for seed in sorted((d/'history').glob('???.band')):
        task=seed.stem
        meta=json.loads(seed.with_suffix('.json').read_text())
        yield task,meta['start_s']+.001,seed
    for task in ('L05','L04','L06','B25','A03','B17','B36','A05'):
        yield task,(LAB if task in LAB else WINDOWS)[task],None


def analyze(file,task,mode,seed):
    a=np.atleast_1d(np.genfromtxt(str(file),names=True,delimiter=','))
    if not len(a) or not np.isfinite(a['chi2']).all() or (seed and len(a)!=3):
        raise ValueError(('no complete optimizer statistics',file))
    assert np.all(a['divergent']==(a['chi2']>(100 if mode=='ceiling' else 10)))
    unusable=(a['reset']>0)|(a['v']<-.01)
    return dict(task=task,input='prior' if seed else 'series',policy=mode,n=len(a),
                field_over_250_ms=int((a['field_age_ms']>250).sum()),
                peak=int(a['n'].max()),first=int(a['n'][0]),next_n=int(a['n'][1]),
                max_chi2=round(a['chi2'].max(),2),first_chi2=round(a['chi2'][0],2),
                flagged=int(a['divergent'].sum()),reset=int(a['reset'].sum()),
                unusable=int(unusable.sum()),worst_solver_ms=round(a['solver_ms'].max(),2),
                late_solves=int((a['solver_ms']>250).sum()))


def replay(up,d,root,summary_only=False):
    lib=(up/'build/devel/lib').resolve()
    env=dict(os.environ,LD_LIBRARY_PATH=str(lib)+':'+os.environ['LD_LIBRARY_PATH'])
    exe=up.resolve()/'checker'
    if not summary_only:
        libs=subprocess.check_output(['ldd',str(exe)],env=env,text=True)
        if ('libteb_local_planner.so => '+str(lib/'libteb_local_planner.so')+' ') not in libs:
            raise RuntimeError('unexpected TEB backend')
        root.mkdir(exist_ok=True)
    for task,end,seed in cases(d):
        src=d/task if (d/(task+'.bin')).exists() else d/'other'/task
        cmd=[str(exe),str(src.with_suffix('.json')),str(src.with_suffix('.bin')),
             '--grids',str(src.with_suffix('.grids.gz')),'--check','5','--end',str(end)]
        if seed:
            cmd+=['--repeat','3','--history',str(seed)]
        for mode,extra in (('audit',[]),('default',['--reject-divergent']),
                           ('ceiling',['--reject-divergent','--max-chi','100'])):
            f=root/(task+('-seed-' if seed else '-')+mode+'.csv')
            if not f.is_file():
                if summary_only:
                    continue
                if (d.parent/'sim/STOP').exists():
                    raise SystemExit('paused between cases')
                tmp=f.with_suffix('.partial')
                with tmp.open('w') as s:
                    subprocess.run(cmd+extra,stdout=s,env=env,check=True)
                analyze(tmp,task,mode,seed)
                tmp.replace(f)
            r=analyze(f,task,mode,seed)
            print(*r.values(),flush=True)
            yield r


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('up',type=Path)
    p.add_argument('data',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--summary-only',action='store_true',help='read completed cases without launching the solver')
    a=p.parse_args()
    result=list(replay(a.up,a.data,a.data/'upstream',a.summary_only))
    if not result:
        p.error('no completed cases')
    with a.out.open('w',newline='') as f:
        w=csv.DictWriter(f,result[0].keys(),lineterminator='\n')
        w.writeheader()
        w.writerows(result)
