"""After restore, inventory B without touching any original measurements."""
from pathlib import Path
import hashlib
import json
import sys


def inventory(folder):
    run = json.loads((folder/'run.json').read_text())
    expected = 'eb7858d5803aebb3dd0946ddd89c1e945faf9b08-B-47435d20e0a0'
    assert run['candidate'] == expected
    state = json.loads((folder/'restored.json').read_text())
    bags = sorted(folder.glob('field_*.bag'), key=lambda p:int(p.stem.split('_')[-1]))
    assert bags and all(p.name == f'field_{i}.bag' for i,p in enumerate(bags))
    files = ['run.json','params.json','topics.txt','release.json','a.launch','SHA256SUMS','restored.json']
    inventory = dict(run=folder.name,candidate=expected,restore=state,
                     segments_bytes={b.name:b.stat().st_size for b in bags},
                     incomplete={b.name:b.stat().st_size for b in folder.glob('*.bag.active')},
                     sha256={k:hashlib.sha256((folder/k).read_bytes()).hexdigest() for k in files})
    manifest = folder/'closed-B.json'
    if manifest.exists():
        assert json.loads(manifest.read_text())==inventory
    else:
        manifest.with_suffix('.part').write_text(json.dumps(inventory,indent=2)+'\n')
        manifest.with_suffix('.part').replace(manifest)
    print(len(bags), 'sealed segments', sum(inventory['segments_bytes'].values()), 'bytes',
          'still open', inventory['incomplete'], 'team', state.get('team'))
    return len(bags)


if __name__ == '__main__':
    path = Path(sys.argv[1])
    length = inventory(path)
    if len(sys.argv)>2:
        from events import run, np
        footprint=np.asarray(json.loads((path/'params.json').read_text())['/ugv/motion']['footprint'])
        dest = Path(sys.argv[2])
        dest.mkdir(parents=True,exist_ok=True)
        run(dest,footprint,range(length),float(sys.argv[3]),field_b=path)
