"""Read-only view of a stopped scene, axes in metres. No navigation commands."""
import math
import sys
import numpy as np


def inspect(m, scans):
    p=m.pose.pose
    print('map %.3f %.3f yaw %.1f deg'%(p.position.x,p.position.y,
        math.degrees(math.atan2(p.orientation.z,p.orientation.w))*2),
        'held',m.hold,'stopped',m.stopped,'source',m.active_velocity_source,'frame',scans[-1].header.frame_id)
    xys=[]
    for s in scans:
        r=np.array(s.ranges)
        a=np.arange(len(r))*s.angle_increment+s.angle_min
        keep=np.isfinite(r)&(r>=s.range_min)&(r<s.range_max)
        xys.append(np.stack([r[keep]*np.cos(a[keep]),r[keep]*np.sin(a[keep])]))
    x,y=np.hstack(xys)
    # ASCII projection keeps gaps visible. It cannot certify traversability.
    for i in range(13,-14,-1):
        a=x[np.rint(y*10)==i]
        row=set(np.rint(a*10))
        print('%4.1f '%(i/10)+''.join('+' if j==i==0 else '#' if j in row else '|' if j%10==0 else ' ' for j in range(-5,66)))
    k=(x>.2)&(x<5.6)&(abs(y)<.34)
    if k.any():
        print('central hits x %.2f to %.2f'%(x[k].min(),x[k].max()))


if __name__=='__main__':
    if len(sys.argv)>1:
        import rosbag
        with rosbag.Bag(sys.argv[1]) as b:
            end=b.get_end_time()-.45
            import genpy
            data=list(b.read_messages(topics=['/ugv/status','/scan'],start_time=genpy.Time.from_sec(end)))
        inspect([m for k,m,_ in data if k=='/ugv/status'][-1],[m for k,m,_ in data if k=='/scan'])
    else:
        import rospy
        from sensor_msgs.msg import LaserScan
        from slicer_interfaces.msg import UgvStatus
        rospy.init_node('lab_read_scan',anonymous=True)
        s=[rospy.wait_for_message('/scan', LaserScan,timeout=3) for _ in range(3)]
        inspect(rospy.wait_for_message('/ugv/status',UgvStatus,timeout=3),s)
