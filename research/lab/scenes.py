"""Add a closing dead end to a private copy of the existing simulated sensor bench."""
from pathlib import Path
from hashlib import sha256
import argparse
import shutil

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('original',type=Path)
p.add_argument('dest',type=Path)
a=p.parse_args()
a.dest.mkdir(parents=True,exist_ok=True)
source=(a.original/'world.py').read_bytes()
if sha256(source).hexdigest()!='b71a2e5b57465f33aeaa26bad87b55c61872b87e1dba435b3e6272dc7f09ece6':
    raise ValueError('review the changed replay bench before applying the experiment')
for f in ('score.py','coast.py','lag_driver.py'):
    shutil.copyfile(a.original/f,a.dest/f)
s=source.decode()
s=s.replace('SCENES={', '''SCENES={
 'door':((3.6,0.),[(.48,-.68,2.55,-.60),(.48,.60,2.55,.68)]),
 'door_memory':((3.6,0.),[(.48,-.68,2.55,-.60),(.48,.60,2.55,.68)]),
 'door_reopen':((3.6,0.),[(.48,-.68,2.55,-.60),(.48,.60,2.55,.68)]),
 'door_delayed':((3.6,0.),[(.48,-.68,2.55,-.60),(.48,.60,2.55,.68)]),
 'door_left':((3.6,0.),[(.48,-.68,2.55,-.60),(.48,.60,2.55,.68),(-.55,-4.98,-.47,-.60)]),
 'door_right':((3.6,0.),[(.48,-.68,2.55,-.60),(.48,.60,2.55,.68),(-.55,.60,-.47,4.98)]),
''')
# Add only to the synthetic raycaster. No ground-truth map goes to the planners.
s=s.replace(" if name=='board' and", """ if name in ('door_memory','door_reopen','door_delayed') and elapsed<8.:boxes=[]
 if name.startswith('door') and elapsed>=8.:boxes=boxes+[(2.46,-.60,2.55,.60)]
 if name=='door_reopen' and elapsed>=14.:boxes=SCENES[name][1]
 if name=='door_delayed' and elapsed>=18.:boxes=SCENES[name][1]
 if name=='board' and""")
s=s.replace('req.timeout=rospy.Duration(34)',"req.timeout=rospy.Duration(95 if name.startswith('door') else 34)")
s=s.replace('wait_for(done,43)','wait_for(done,req.timeout.to_sec()+9)')
s=s.replace(' def local(m):',''' bands=[]
 def band(m):
  if len(m.poses)<2:return
  p,q=m.poses[0].pose,m.poses[1].pose
  a=2*math.atan2(p.orientation.z,p.orientation.w)
  vx,vy=math.cos(a),math.sin(a)
  v=q.position.x-p.position.x;w=q.position.y-p.position.y
  last=m.poses[-1].pose.position
  bands.append((m.header.stamp.to_sec(),len(m.poses),v*vx+w*vy,(last.x-p.position.x)*vx+(last.y-p.position.y)*vy,last.x,last.y))
 def local(m):''')
s=s.replace(' subs=[rospy.Subscriber(',""" subs=[rospy.Subscriber('/ugv/internal/move_base/TebLocalPlannerROS/local_plan',RosPath,band,queue_size=4),
  rospy.Subscriber(""")
s=s.replace("('planner',planner),","('planner',planner),('bands',bands),")
# Preserve estimated twist as well as physical truth in the diagnostic runs.
s=s.replace('if p.outage or name in TOURS:',"if p.outage or name in TOURS or name.startswith('door'):")
(a.dest/'world.py').write_text(s)
score=a.dest/'score.py'
score.write_text(score.read_text().replace("    if name=='board':t=", """    if name.startswith('door') and t[0]<=8.<=t[-1]:t=np.unique(np.r_[t,8.])
    if name=='door_reopen' and t[0]<=14.<=t[-1]:t=np.unique(np.r_[t,14.-1.e-6,14.])
    if name=='door_delayed' and t[0]<=18.<=t[-1]:t=np.unique(np.r_[t,18.-1.e-6,18.])
    if name=='board':t="""))
