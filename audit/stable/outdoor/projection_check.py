from types import SimpleNamespace
import math
import rospy
from slicer_interfaces.msg import UgvStatus
from observe import motor_summary, paired_positions

def state(t, x):
    m=UgvStatus()
    m.pose.header.frame_id="map"
    m.pose.header.stamp=rospy.Time.from_sec(t)
    m.pose.pose.position.x=x
    m.pose.pose.position.y=-10.081
    m.pose.pose.orientation.w=1.
    m.pose_valid=True
    m.transform_version=49895
    m.wgs84_stamp=rospy.Time.from_sec(1.05)
    m.wgs84_valid=True
    m.alignment_state=m.ALIGNMENT_READY
    return m

s=[state(1,62.263),state(1.1,62.303)]
p=SimpleNamespace(x=-3.478,y=8.567,transform_version=49895)
geo=SimpleNamespace(project=lambda *args:p)
ref=SimpleNamespace(max_fix_age=rospy.Duration.from_sec(2.5))
rospy.Time.now=staticmethod(lambda:rospy.Time.from_sec(1.2))
ekf,gps=paired_positions(s,geo,ref)
assert math.dist(ekf,(62.283,-10.081))<1e-7 and 68.35<math.dist(ekf,gps)<68.36
print('paired residual in metres',math.dist(ekf,gps))
p.x,p.y=ekf
assert math.dist(*paired_positions(s,geo,ref))<1e-7
s[0].transform_version=0
assert paired_positions(s,geo,ref) is None
s[0].transform_version=49895
p.transform_version=2
assert paired_positions(s,geo,ref) is None
p.transform_version=49895
s[-1].wgs84_stamp=rospy.Time.from_sec(1.12)
assert paired_positions(s,geo,ref) is None
s[-1].wgs84_stamp=rospy.Time.from_sec(1.05)
rospy.Time.now=staticmethod(lambda:rospy.Time.from_sec(5.))
assert paired_positions(s,geo,ref) is None
print('same-epoch projection checks OK')

assert 'Motor OFF' in motor_summary({'wheel_fresh':'True','wheel_flags':'42'})
assert '有电' in motor_summary({'wheel_fresh':'True','wheel_flags':'42'})
assert 'Motor ON' in motor_summary({'wheel_fresh':'True','wheel_flags':'57'})
assert '未检出' in motor_summary({'wheel_fresh':'True','wheel_flags':'24'})
assert '故障' in motor_summary({'wheel_fresh':'True','wheel_flags':'46'})
for fields in ({}, {'wheel_fresh':'False','wheel_flags':'57'}, {'wheel_fresh':'True'}):
    assert 'Motor ON' not in motor_summary(fields)
print('motor bit checks OK')
