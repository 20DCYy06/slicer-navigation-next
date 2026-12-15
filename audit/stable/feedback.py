"""Supplement collect.py without modifying the original extraction."""
import csv
from pathlib import Path
import rosbag
from slicer_interfaces.msg import NavigateToPointActionFeedback as Feedback

root = Path(__file__).resolve().parent
for d in sorted((root/'observed').iterdir()):
    dst = d/'feedback.csv'
    if dst.exists():
        continue
    f=Path.home()/'.local/share/slicer/field-data'/d.name/'navigation.bag'
    with rosbag.Bag(str(f)) as bag, dst.with_suffix('.tmp').open('w') as out:
        start=bag.get_start_time()
        w=csv.writer(out)
        for i,(_,buf,recv) in enumerate(bag.read_messages(topics=['/ugv/navigate/feedback'],raw=True)):
            if not i%100 and (root.parent/'STOP').exists():raise SystemExit(9)
            assert buf[2]==Feedback._md5sum
            m=Feedback().deserialize(buf[1])
            g=m.feedback
            w.writerow((m.header.stamp.to_sec()-start,recv.to_sec()-start,m.status.goal_id.id,
                        g.phase,g.reason,g.remaining_distance_m if g.remaining_distance_valid else ''))
    dst.with_suffix('.tmp').replace(dst)
    print(d.name,dst.stat().st_size,flush=True)
