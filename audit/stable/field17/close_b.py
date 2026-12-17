"""After restore, inventory B without touching any original measurements."""
from pathlib import Path
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import sys
import time


# Last stationary observation in the 5 s operator trace before the operator
# confirmed picking up the vehicle. Preserve the entire session for audit.
CUTOFF = 1797521163000000000


def iso(t):
    return datetime.fromtimestamp(t,timezone.utc).isoformat(timespec='milliseconds')


def seal(folder, count):
    import rosbag
    assert folder.name=='20261217T151312.638886Z'
    info=json.loads((folder/'closed-B.json').read_text())
    assert not info['incomplete']
    digest=folder/'FIELD-B.sha256'
    index=folder/'segments-B.json'
    desc=folder/'window-B.json'
    marker=dict(stop_before_receipt_ns=CUTOFF,utc=iso(CUTOFF*1e-9),last_goal=11,
                explanation='现场确认最后搬车，按首次异常变化前的停稳样本保守截断。第 11 单只评估截断前的局部计算、命令及进展。取消和交还另记。')
    def save(path,data):
        if path.exists():
            assert json.loads(path.read_text())==data
            return
        tmp=path.with_suffix('.part')
        tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
        tmp.replace(path)
    save(desc,marker)
    info_by_name={}
    totals=Counter()
    for i in range(count):
        file=folder/f'field_{i}.bag'
        with rosbag.Bag(str(file)) as b:
            topics={t:v.message_count for t,v in b.get_type_and_topic_info().topics.items()}
            assert b.get_message_count()==sum(topics.values()) and b.get_end_time()>=b.get_start_time()
            info_by_name[file.name]=dict(start=iso(b.get_start_time()),end=iso(b.get_end_time()),
                                          topics=topics,records=b.get_message_count())
            totals.update(topics)
    save(index,dict(segments=info_by_name,total=dict(totals)))
    print('Indexed',len(info_by_name),'files',sum(totals.values()),'records',totals['/ugv/navigate/goal'],
          'goals',totals['/ugv/navigate/result'],'results',flush=True)
    ordered=[folder/k for k in list(info_by_name)+list(info['sha256'])]+[folder/'closed-B.json',index,desc]
    ordered += sorted(folder.glob('*.log'))
    partial=digest.with_suffix('.partial')
    checked={}
    for k,file in enumerate(ordered):
        original=file.stat()
        h=hashlib.sha256()
        with file.open('rb') as f:
            while True:
                chunk=f.read(2**21)
                if not chunk:
                    break
                h.update(chunk)
                if len(chunk)==2**21:
                    time.sleep(.07)
        assert file.stat().st_mtime_ns==original.st_mtime_ns
        checked[file.name]=h.hexdigest()
        if file.name in info['sha256']:
            assert info['sha256'][file.name]==h.hexdigest()
        partial.write_text(''.join(f'{val}  {name}\n' for name,val in checked.items()))
        if file.suffix=='.bag':
            print('hashed',file.name,flush=True)
    if digest.exists():
        assert partial.read_bytes()==digest.read_bytes()
    else:
        partial.replace(digest)
    print('SHA-256',len(checked),'files verified against sizes and available metadata')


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
    if sys.argv[2:]==['--seal']:
        seal(path,length)
    elif len(sys.argv)>2:
        from events import run, np
        footprint=np.asarray(json.loads((path/'params.json').read_text())['/ugv/motion']['footprint'])
        dest = Path(sys.argv[2])
        dest.mkdir(parents=True,exist_ok=True)
        run(dest,footprint,range(length),float(sys.argv[3]),field_b=path)
