"""Count cell-level changes against bag and previous map replays."""
from pathlib import Path
from collections import Counter
import json,sys
import numpy as np

def blocks(root):
    return sorted(f.parent for f in (root/'history').glob('*/ready.json'))

def replay(root,variant,block):
    directory=root/'mapping'/variant/block.name
    assert (directory/'state.bin').is_file()
    return np.memmap(str(directory/'grids.bin'),mode='r',dtype=[('ns','<u8'),('maps','i1',(4,200,200))])

def compare(root,base,new):
    summary={}
    frames=0
    for block in blocks(root):
        a=replay(root,base,block)
        b=replay(root,new,block)
        assert np.array_equal(a['ns'],b['ns'])
        frames+=len(a)
        with np.load(block/'bag.npz') as z:
            for channel,topic in [(0,'observed'),(1,'map'),(3,'observed_odom')]:
                current=summary.setdefault(topic,Counter())
                before=a['maps'][:,channel]
                after=b['maps'][:,channel]
                logged=z[topic]
                assert np.max(abs(a['ns']/1e9-z[topic+'_timing'][:,1]))<2e-6
                actual=before!=logged
                current['base_vs_record_cells']+=int(actual.sum())
                current['base_vs_record_frames']+=int(actual.any((1,2)).sum())
                mask=before!=after
                current['frames_changed']+=int(mask.any((1,2)).sum())
                current['cells_changed']+=int(mask.sum())
                u,v=before[mask],after[mask]
                for i in np.unique(u):
                    for j in np.unique(v):
                        if i!=j:current[f'{i}->{j}']+=int(((u==i)&(v==j)).sum())
    return dict(frames=frames,base=base,new=new,changes=summary)

if __name__=='__main__':
    print(json.dumps(compare(Path(sys.argv[1]),*sys.argv[2:]),indent=2))
