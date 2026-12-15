"""Correlate initial turn requests with the recorded planner, measured pose and RPC side effects."""
from collections import Counter
from field_events import root, rows, json, np
from math import degrees, remainder, tau
from slicer_navigation.relative_motion import initial_path_yaw

def join(d):
    f=rows(d,'feedback')
    data=json.loads((d/'turn_sources.json').read_text())
    configs=data['configs']
    poses=np.array(data['poses'])
    events=json.loads((root/'field_events.json').read_text())['turns']
    for evt in events:
        if evt['bag']!=d.name:continue
        s,t=evt['start'],evt['zero']
        ev=next((q for q in f if s-.05<=float(q[0])<=s+.3 and q[4]=='Turning to the first path segment'),None)
        if ev is None:continue
        goal=ev[2]
        knots=[(float(k[0]),int(k[3]),k[4])for k in f if goal==k[2] and t-.1<=float(k[0])<t+4.]
        confirm=[a for a,_,reason in knots if reason=='Confirming measured stop after initial turn']
        if not confirm:continue
        q=confirm[-1]
        next_change=next(((u,p,r) for u,p,r in knots if u>q and 'Retrying navigation' in r and u<q+.5),None)
        end=next((k[3]for k in rows(d,'result')if k[2]==goal),None)
        descr=dict(bag=d.name,goal=goal.partition('-')[2].partition('-')[0],start=s,nav_zero=t,
                   last_stop_check=q,result_code=end,duration=evt['duration'])
        paths=[p for p in data['plans'] if p[2]=='map' and s-.40<=p[1]<=s+.01]
        if len(paths)==1:
            plan=paths[0]
            tangent=initial_path_yaw(plan[4])
            assert tangent is not None
            descr.update(plan_stamp=plan[0],tangent_deg=degrees(tangent))
            for name,sample in [('start',s),('stop',q)]:
                eligible=poses[(poses[:,1]<=sample)&(poses[:,0]>=sample-.20)]
                if not len(eligible):continue
                yaw=eligible[-1,4]
                descr[name+'_map_deg']=degrees(yaw)
                descr[name+'_map_error_deg']=degrees(remainder(tangent-yaw,tau))
        if next_change:
            u,_,r=next_change
            descr.update(retry=r,lag_from_last_stop_check_s=u-q)
            if 'Planner configuration timed out' in r:
                pair=[c for c in configs if u-.40<=c[0]<=u+1.65]
                if len(pair)==2:
                    descr.update(first_config_relative_to_retry_s=pair[0][0]-u,config_gap_s=pair[1][0]-pair[0][0],
                                 same_tolerances=pair[0][1]==pair[1][1])
        yield descr

if __name__=='__main__':
    out=[e for d in sorted((root/'observed').iterdir())for e in join(d)]
    (root/'turn_evidence.json').write_text(json.dumps(out,indent=2)+'\n')
    print('fixed-rate periods with initial alignment feedback',len(out))
    print(Counter(r.get('retry') for r in out))
    for k in ['config_gap_s','first_config_relative_to_retry_s','lag_from_last_stop_check_s']:
        l=[r[k]for r in out if 'config_gap_s'in r];print(k,len(l),np.round(np.percentile(l,[0,50,100]),4))
    print('same params',sum(r.get('same_tolerances',False) for r in out))
    for e in out:
        print(e['bag'][:15],round(e['start'],2),*(round(e[k],1)if k in e else '-' for k in ('tangent_deg','start_map_error_deg','stop_map_error_deg')),e.get('retry','-')[27:])
