#!/usr/bin/env python3
"""Summarize original controller logs and separate replay counterfactuals."""
from pathlib import Path
import argparse
import csv
import re
import numpy as np


WINDOWS = {'B25':17, 'A03':53, 'B17':54, 'B30':20, 'B06':61, 'B36':68,
           'B03':20, 'B04':38, 'A05':36, 'B27':7}
POLICIES = {'warm':[], 'refresh':['--reinit','.1'], 'cold':['--cold']}
LAB = {'L%02d'%i:999 for i in range(1,7)}
CHECKS = {'warm':['--reinit','1','--check','5'],
          'long':['--reinit','1','--check','50'],
          'refresh':['--reinit','.1','--check','5']}


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def save(out,rows):
    with out.open('w',newline='') as f:
        w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n')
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


def contrast(d,grids=False):
    dest=d/'grid' if grids else d
    modes=CHECKS if grids else POLICIES
    results=[]
    for k,end in (dict(WINDOWS,**LAB) if grids else WINDOWS).items():
        inputs=read(d/(k+'.csv'))
        limit=sum(float(r['elapsed'])<=end for r in inputs)
        sets={variant:np.genfromtxt(dest/(k+'-'+variant+'.csv'),delimiter=',',names=True)
              for variant in modes}
        t=sets['warm']['t']
        t=t[t<=end]
        if not len(t) or len(t)!=sum(1 for r in inputs if r.get('obstacles') and float(r['elapsed'])<=end):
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
            if grids:
                results[-1].update(horizon='all' if k in LAB else end,
                                   rejected=int(s['reset'].sum()),
                                   rejected_or_reverse=int(((s['v']<-.01)|(s['reset']>0)).sum()))
    save(dest/'contrast.csv',results)
    for mode in modes:
        a=[r for r in results if r['policy']==mode]
        print(mode,'n',sum(r['n'] for r in a),'peak',max(r['peak'] for r in a),
              'raw reverse',sum(r['v_lt_neg_001'] for r in a),'solver fail',sum(r['failed'] for r in a))


def directions(d,site=None):
    """Quantify geometric sign, not raw velocity. Count consecutive samples only."""
    rows,episodes=[],[]
    goals={} if site is None else {r['client'].split('-')[0]:r for r in read(site/'records/client-actions.csv')}
    log={}
    for path in sorted(d.glob('[ABL][0-9][0-9].csv')):
        raw=read(path)
        pts=[r for r in raw if r.get('seq')]
        def field(name):
            return np.array([float(r[name]) for r in pts])
        rear=field('first_forward_m')<0
        zero=(field('v')==0)&(field('w')==0)
        goal=field('goal_forward_m')<0
        elapsed=field('elapsed')
        long=0
        ids=np.flatnonzero(zero & rear)
        if len(ids):
            groups=np.split(ids,np.flatnonzero((np.diff(ids)>1)|(np.diff(elapsed[ids])>.2))+1)
            long=max(elapsed[g[-1]]-elapsed[g[0]] for g in groups)
            goal_row=goals.get(path.stem)
            if goal_row:
                session=goal_row['session']
                if session not in log:
                    messages=(site/'runs'/session/'a.log').read_text(errors='replace')
                    log[session]=[float(t) for t in re.findall(
                        r'\[(\d{10}\.\d+)\]: Aborting because a valid control could not be found',messages)]
                stamps=[t-float(goal_row['send_s']) for t in log[session]
                        if float(goal_row['send_s'])<=t<=float(goal_row['result_s'])]
                for g in groups:
                    if elapsed[g[-1]]-elapsed[g[0]]<.5:
                        continue
                    stop=elapsed[g[-1]]
                    event=next((t for t in stamps if 0<=t-stop<.5),None)
                    episodes.append(dict(task=path.stem,first_s=elapsed[g[0]],last_s=stop,
                                         duration_s=round(stop-elapsed[g[0]],3),cycles=len(g),
                                         tip_behind=int(goal[g].sum()),worst_age_ms=max(field('age_ms')[g]),
                                         control_abort_s=round(event,3) if event else ''))
        rows.append(dict(task=path.stem,cmd=len(raw),paired=len(pts),zero=int(zero.sum()),
                         step_back=int(rear.sum()),zero_back=int((zero&rear).sum()),
                         zero_back_tip_behind=int((zero&rear&goal).sum()),
                         active_back=int((~zero&rear).sum()),
                         negative_published=int((field('v')<0).sum()),
                         longest_zero_back_s=round(long,3)))
    save(d/'directions.csv',rows)
    if episodes:
        save(d/'episodes.csv',episodes)
    for label,lab in [('field',False),('lab',True)]:
        group=[r for r in rows if r['task'].startswith('L')==lab]
        print(label,len(group),{k:sum(r[k] for r in group) for k in list(rows[0])[1:-1]})


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('site',type=Path)
    p.add_argument('out',type=Path)
    args=p.parse_args()
    field(args.site,args.out)
    contrast(args.out)
