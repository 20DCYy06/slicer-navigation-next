from pathlib import Path
import rosbag,itertools,math,statistics,collections
for f in sorted((Path.home()/'.local/share/slicer/field-data').glob('202612*/navigation.bag')):
 if f.parent.name[:8]<'20261205':continue
 with rosbag.Bag(str(f),'r') as b:
  seq=collections.Counter(); base=[]; tilts=[]; inst=[]
  for topic,m,t in b.read_messages(topics=['/gnss/heading','/tf_static']):
   if topic=='/tf_static':
    inst.extend((x.transform.translation.x,x.transform.translation.y)for x in m.transforms if x.child_frame_id=='gnss_link')
    continue
   seq[m.heading_type]+=1
   if m.usable:
    base.append(m.baseline_m)
    tilts.append(m.heading_std_deg)
  print(f.parent.name,dict(seq),'TF',inst[:1],'usable',len(base),'min median max', [min(base),statistics.median(base),max(base),statistics.median(tilts)]if base else None,flush=True)
