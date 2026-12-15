"""Only score output published in each trial. Late LIO is a retrospective reference."""
import json
from pathlib import Path
import numpy as np
import compare

def score():
    _,_,lio,_=compare.inputs(Path('../observed/20261213T080011.278717Z'))
    gaps=list(compare.gaps(lio))
    summary={}
    for path in sorted(Path('.').glob('*-?/result.json')):
        d=path.parent
        n=int(d.name.split('-')[-1])
        t,u,gap=gaps[n]
        r=json.loads(path.read_text())
        t,u=r.get('window',(t,u))
        gap=r['delivery_gap']
        saved=np.load(d/'tracks.npz')
        for key in saved.files:
            # Examine the stream as published, including any backwards timestamp jumps.
            tr=saved[key]
            sub=tr[(tr[:,1]>=t+gap-1.) & (tr[:,1]<=u+.5)]
            r.setdefault('catch_up',{})[key]=compare.numbers([
                max(np.diff(sub[:,1])),max(sub[:,1]-sub[:,0]),
                max(np.linalg.norm(np.diff(sub[:,2:4],axis=0),axis=1)),
                max(abs(np.degrees(compare.value(np.diff(sub[:,4])))))])
        summary[d.name]=r
        print(d.name,*[r['measurement'][k][2:] for k in ('stock','candidate')],r['catch_up']['candidate'])
    return summary

if __name__=='__main__':
    result=score()
    Path('gaps.tmp').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    Path('gaps.tmp').replace('gaps.json')
