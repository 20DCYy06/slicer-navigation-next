#!/usr/bin/env python3
"""Summarize original controller logs and separate replay counterfactuals."""
from pathlib import Path
import argparse
import csv
import numpy as np


WINDOWS = {'B25':17, 'A03':53, 'B17':54, 'B30':20, 'B06':61, 'B36':68,
           'B03':20, 'B04':38, 'A05':36, 'B27':7}
POLICIES = {'warm':[], 'refresh':['--reinit','.1'], 'cold':['--cold']}


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def save(out,rows):
    with out.open('w') as f:
        w=csv.DictWriter(f,rows[0].keys())
        w.writeheader()
        w.writerows(rows)


def field(src, d):
    rows=[]
    for goal in read(src/'records/client-actions.csv'):
        k=goal['client'].split('-')[0]
        series=read(d/(k+'.csv'))
        stale=[r for r in series if float(r['age_ms'])>.25e3]
        valid=[r for r in series if r.get('seq')]
        rows.append(dict(task=k,code=int(goal['code']),n=len(series),paired=len(valid),
                         peak=max([int(r['pose_n']) for r in valid],default=0),
                         length=max([float(r['length_m']) for r in valid],default=0),
                         max_ms=max([float(r['age_ms']) for r in series],default=0),
                         expired=len(stale),matched=sum(int(r['forwarded']) for r in stale),
                         zero_before=sum(r['owner']=='zero' for r in stale),
                         no_fresh_before=sum(r['guard']=='awaiting a fresh command' for r in stale),
                         internal_m=goal['residual_m']))
    save(d/'actions.csv',rows)
    for column in ('n','paired','expired','matched','zero_before','no_fresh_before'):
        print(column,sum(r[column] for r in rows))
    print('tasks',len(rows),'with stale',sum(r['expired']>0 for r in rows),
          'all-stale',[r['task'] for r in rows if r['n'] and r['n']==r['expired']])


def contrast(d):
    results=[]
    for k,end in WINDOWS.items():
        inputs=read(d/(k+'.csv'))
        limit=sum(float(r['elapsed'])<=end for r in inputs)
        sets={variant:np.genfromtxt(d/(k+'-'+variant+'.csv'),delimiter=',',names=True)
              for variant in POLICIES}
        t=sets['warm']['t']
        t=t[t<=end]
        if not len(t):
            raise ValueError('missing replay '+k)
        for mode,x in sets.items():
            s=x[x['t']<=end]
            if not np.array_equal(t,s['t']):
                raise ValueError('different input windows '+k)
            results.append(dict(task=k,policy=mode,horizon=end,n=len(t),commands=limit,
                                peak=int(s['n'].max()),peak_m=round(s['length'].max(),4),
                                peak_degrees=round(np.rad2deg(s['turn']).max(),1),
                                v_lt_neg_001=int((s['v']<-.01).sum()),failed=int((s['ok']==0).sum()),
                                solve_p95_ms=round(np.percentile(s['solver_ms'],95),2),
                                solve_max_ms=round(s['solver_ms'].max(),2),
                                gap_max_s=round(np.diff(t).max(),3)))
    save(d/'contrast.csv',results)
    for mode in POLICIES:
        a=[r for r in results if r['policy']==mode]
        print(mode,'n',sum(r['n'] for r in a),'peak',max(r['peak'] for r in a),
              'raw reverse',sum(r['v_lt_neg_001'] for r in a),'solver fail',sum(r['failed'] for r in a))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('site',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    field(args.site,args.out)
    contrast(args.out)
