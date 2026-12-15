"""Summarize installed global_planner free-space probes. Angles are signed errors in degrees."""
import json
from pathlib import Path
import numpy as np

def centiles(x):
    y = x[np.isfinite(x)]
    return dict(count=len(y), p50=round(float(np.median(y)),5),
                p95=round(float(np.percentile(y,95)),5), maximum=round(float(np.max(y)),5))

def digest(z):
    valid=z[z['points']>0]
    result=dict(requests=len(z), paths=len(valid))
    for comp in ('start','start40','last10','last40'):
        x=abs(valid[comp])
        result[comp]=dict(centiles(x), over10=int((x>10).sum()), backwards=int((x>90).sum()))
    result['max_offset']=centiles(valid['max_offset'])
    result['ratio']=centiles(valid['length']/valid['len'])
    return result

data=np.genfromtxt('phase.csv',delimiter=',',names=True)
out={}
for grid in (1,0):
    for old in (1,0):
        g=data[(data['grid']==grid)&(data['old']==old)]
        assert len(g)==500
        result=digest(g)
        print(grid,old,result["paths"],*[str(result[k]["over10"])+'/'+str(result[k]["count"]) for k in ("start","start40","last10","last40")],result["max_offset"])
        out[f'grid{grid}-old{old}']=dict(result,by_length={str(l):digest(g[g['len']==l]) for l in np.unique(g['len'])})
Path('phase.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
