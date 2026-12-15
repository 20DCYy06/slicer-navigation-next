"""Check whether a geographic correction was even available around recorded stalls."""
import rosbag, json
from pathlib import Path
from slicer_interfaces.msg import UgvStatus
from collections import Counter
base=Path.home()/'.local/share/slicer/field-data'
for d in sorted(Path('../observed').glob('20261213T0*'),reverse=True):
    if d.name[9:15]not in ('063611','080011'):continue
    dst=d/'geo_flags.json'
    if dst.exists(): continue
    labels=Counter()
    with rosbag.Bag(str(base/d.name/'navigation.bag')) as b:
        for i,(topic,buf,tr) in enumerate(b.read_messages(topics=['/ugv/internal/geographic_status'],raw=True)):
            if i%200==0 and Path('../../STOP').is_file():raise SystemExit(9)
            if buf[2]!=UgvStatus._md5sum:raise ValueError("different status definition")
            m=UgvStatus().deserialize(buf[1])
            labels[(m.alignment_state,m.gnss_valid,m.wgs84_valid,m.transform_version)]+=1
    values=[[list(k),n]for k,n in labels.items()]
    dst.with_suffix('.tmp').write_text(json.dumps(values))
    dst.with_suffix('.tmp').replace(dst)
    print(d.name,values[:5])
