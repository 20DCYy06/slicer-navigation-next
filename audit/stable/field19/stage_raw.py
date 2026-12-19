"""Independent B copy. Record UM982 heading lines before parsing. No other serial consumer."""
from pathlib import Path
from hashlib import sha256
import sys,shutil,subprocess,difflib
a,b=map(Path,sys.argv[1:]);subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=a,check=True)
assert not b.exists()
shutil.copytree(a,b,symlinks=True)
gnss='release/install/lib/slicer_gnss/gnss_node.py'
patch=[]
for rel,insert in [(gnss,[('    nmea_pub = rospy.Publisher', '    raw_heading_pub = rospy.Publisher("/research/uniheading_raw", String, queue_size=100)\n    nmea_pub = rospy.Publisher'),('                if event["kind"] == "heading":\n','                if event["kind"] == "heading":\n                    raw_heading_pub.publish(String(data=event["raw"]))\n')]),('record.py',[("'/rosout_agg'","'/rosout_agg', '/research/uniheading_raw'")])]:
 p=b/rel;assert not p.is_symlink()
 before=after=p.read_text()
 for old,value in insert:
  assert after.count(old)==1
  after=after.replace(old,value)
 compile(after,str(p),'exec');p.write_text(after)
 patch.extend(difflib.unified_diff(before.splitlines(True),after.splitlines(True),'a/'+rel,'b/'+rel))
patch=''.join(patch);(Path(__file__).resolve().parent/'raw-heading.patch').write_text(patch)
rev=b/'release/install/.slicer-candidate-revision'
rev.write_text(rev.read_text().strip()+'-raw-'+sha256(patch.encode()).hexdigest()[:10]+'\n')
def hashes(d):
 return {str(p.relative_to(d)):sha256(p.read_bytes()).hexdigest() for p in sorted(d.rglob('*')) if p.is_file() and p!=d/'SHA256SUMS'}
old,new=hashes(a),hashes(b)
assert old.keys()==new.keys() and {p for p in new if new[p]!=old[p]}=={gnss,'record.py',str(rev.relative_to(b))}
(b/'SHA256SUMS').write_text(''.join(f'{s}  {p}\n' for p,s in new.items()))
subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],cwd=b,check=True)
print(rev.read_text().strip(),len(new))
