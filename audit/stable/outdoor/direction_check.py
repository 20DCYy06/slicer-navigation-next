"""No master. Signed motion, lever arm, yaw wrap and unmatched times."""
import math
from slicer_localization.alignment import AlignmentPair, PlanarPose
from slicer_localization.geographic_transform import rotate_xy, wrap_yaw
from direction import motion, angle_between, report, windows

origin = math.radians(177)
lever, final = (.06, .163), (.06, .153)
def pose(t, x=0, y=0, yaw=0):
    return PlanarPose(round(t*1e9), x, y, yaw)

def pair(p, offset):
    return AlignmentPair(p, rotate_xy(p.antenna_xy(offset), origin), offset)

for sign in (1,-1):
    a = pose(1,2,3,.31)
    d = rotate_xy((sign*.52, .05), a.yaw)
    b = pose(2,2+d[0],3+d[1],a.yaw+.24)
    # Compare against an independently oriented wheel frame.
    c = pose(1,0,0,-1.6)
    z = rotate_xy((sign*.52,.05),c.yaw)
    e = pose(2,*z,c.yaw+.24)
    ab, ce = motion(a,b,lever,final), motion(c,e,lever,final)
    assert math.dist(ab, ce)<1e-8
    p,q = pair(a,lever), pair(b,final)
    g = tuple(j-i for i,j in zip(p.antenna_en,q.antenna_en))
    yaw = angle_between(ce,g)
    assert abs(wrap_yaw(yaw-a.yaw-origin)) < 1e-8
    assert abs(abs(wrap_yaw(yaw-a.yaw-origin-math.pi))-math.pi)<1e-8
frames = [pair(pose(1+i*.1),lever) for i in range(32)]
assert [(i,j) for i,j in windows(frames)] == [(0,10),(10,20),(20,30)]
assert not list(windows([frames[0],frames[11]]))
print("signed direction / circular difference / gap checks OK")


# A forward movement and a valid-looking dual reading with the opposite sign.
track = [pose(1+i*.1,i*.04) for i in range(11)]
fixes = [pair(p,lever) for p in track]
results = report(fixes,track,track,{10**9:origin+math.pi},-origin)
assert abs(abs(results['LIO-dual'][0])-math.pi)<1e-8
assert abs(results['wheel-EKF'][0])<1e-8
assert abs(results['wheel-LIO'][0])<1e-8
# No independent wheel motion while being carried.
still = [pose(1+i*.1) for i in range(11)]
results = report(fixes,still,track,{},-origin)
assert 'wheel-LIO' not in results and 'wheel-EKF' not in results and 'LIO-dual' not in results
print("inverted heading and unobservable sign checks OK")
