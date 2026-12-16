"""Compare the planner's guide against the observed history for the same map."""
from pathlib import Path
from collections import defaultdict
import csv, json
import numpy as np

def decode(v):
    return np.fromstring(v,sep=' ').reshape(-1,2)

def sign_path(path):
    if not len(path):return 'failed'
    points = path[(path[:,0]>1.) & (path[:,0]<3.64)]
    if not len(points):return 'past'
    low,high=points[:,1].min(),points[:,1].max()
    if low>-.32 and high<.53:return 'aisle'
    return 'south' if np.median(points[:,1])<0. else 'north'

def evaluate(name):
    ordered=sorted(csv.DictReader(Path(name).open()),key=lambda r:float(r['time']))
    loaded={}; rows=[]; lines=[]; nraw=0; matched=0
    for r in ordered:
        raw=Path(r['source'])
        d=raw.parent
        x,y=float(r['sx']),float(r['sy'])
        target=(float(r['gx']),float(r['gy']))
        if d not in loaded:
            loaded[d]=[p for fn in sorted(d.glob('leg-*/plans.json')) for p in json.loads(fn.read_text()) if p[2]=='map']
        plan=decode(r['points'])
        if r['key']=='frozen':
            nraw+=1
            for recv,stamp,frame,p in loaded[d]:
                if 0.<=recv-float(r['time'])<.75 and len(p)==len(plan) and np.allclose(np.array(p),plan,atol=1.e-5,rtol=0):
                    matched+=1
                    break
        if not d.name.endswith('outback'):continue
        port='return' if target==(0.,0.) and x>3.9 else ('out' if target[0]>0 and x<.8 else '')
        if port:
            rows.append(dict(source=d.name+'/'+raw.stem,t=float(r['time']),group=port,guide=r['key'],n=int(r['n']),
                             route=sign_path(plan),length=round(float(r['length']),4),maxcost=int(r['maxcost']),unknown=int(r['unknown'])))
    for key in sorted({r['key']for r in ordered}):
        sel=[r for r in ordered if r['key']==key]
        print(key,'#',len(sel),'max change',max(int(r['delta'])for r in sel),'hard',sum(int(r['hard_changes'])for r in sel),
              'diff frames',sum(int(r['delta'])>0 for r in sel),'radius',sel[0]['radius'])
    print('published shape matched',matched,'of',nraw)
    for group in ['out','return']:
        for k in ['frozen','ring','decay']:
            sel=[r for r in rows if r['group']==group and r['guide']==k]
            if not sel:continue
            print(group,k,len(sel),sum(r['route']=='aisle' for r in sel),round(np.mean([r['length']for r in sel]),3),
                  'peak',max(r['maxcost']for r in sel),'unknown',sum(r['unknown']for r in sel))
    Path('route_side.json').write_text(json.dumps(rows,indent=2)+'\n')
if __name__=='__main__':evaluate('route_cost.csv')
