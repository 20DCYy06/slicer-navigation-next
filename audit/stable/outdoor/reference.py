"""Compare a live reference with observed antenna motion. Subscribers only."""
import math
import sys
import time
from collections import Counter
from pathlib import Path
from statistics import median
import rospy
from tf2_msgs.msg import TFMessage
from slicer_localization.msg import GeographicReference
from slicer_localization.alignment import AlignmentPair, fit_trajectory, interpolate_pose
from slicer_localization.geographic_transform import EnuFrame, GeoPoint, MapFromEnu, wrap_yaw
from slicer_localization.geographic_client import REFERENCE_TOPIC
from slicer_localization.geographic_node import _pose
from direction import report
from paired import Inputs, AntennaMount, DiagnosticArray, Heading, Odometry, NavSatFix, QuaternionStamped
from survey_points import read_points, TARGETS


def compare(inputs, ref, points, wheels):
    s = inputs._session
    pairs = list(s.pairs)
    print("paired fixes", len(pairs))
    if len(pairs) < 2:
        print(s.reason)
        return
    lio, yaw_delta, errors = [], [], []
    r = ref.map_from_enu
    current = MapFromEnu(r.theta, (r.x, r.y), 0., 0.)
    matched = []
    for pair in pairs:
        m = pair.map_pose
        try:
            lp = interpolate_pose(s.lio_poses, m.stamp_ns, s.max_pose_gap_ns)
        except ValueError:
            continue
        matched.append(pair)
        lio.append(AlignmentPair(lp, pair.antenna_en, pair.lever_xy))
        yaw_delta.append(wrap_yaw(m.yaw - lp.yaw))
        errors.append(math.dist(m.antenna_xy(pair.lever_xy), current.project_xy(pair.antenna_en)))
    if not matched:
        print("No matching LIO poses")
        return
    pairs = matched
    yaw = {}
    for h in s.headings:
        if h.yaw_enu_rad is not None and h.receiver_session == s._receiver_session:
            try:
                yaw[h.stamp_ns] = s._heading_yaw(h)
            except ValueError:
                continue
    report(pairs, wheels, list(s.lio_poses), yaw, r.theta)
    deg = math.degrees
    print("reference", ref.version, "map from ENU deg", round(deg(r.theta),3))
    print("max antenna displacement m",round(max(math.dist(pairs[0].antenna_en,p.antenna_en) for p in pairs),3),
          "map - RTK antenna med/max m",round(median(errors),3),round(max(errors),3))
    center = math.atan2(sum(map(math.sin,yaw_delta)),sum(map(math.cos,yaw_delta)))
    print("map - LIO yaw center/deviation deg",round(deg(center),3),
          round(max(abs(deg(wrap_yaw(v-center))) for v in yaw_delta),3))
    for label, data, offset in (("LIO",lio,center),("map",pairs,0.)):
        try:
            fit = fit_trajectory(data, None)
        except ValueError as exc:
            print(label,"no independent estimate",exc)
            continue
        print(label, "fit rmse m",round(fit.rmse_m,3),
              "fit minus reference rotation deg",round(deg(wrap_yaw(fit.yaw-r.theta)),3))
        if label == "LIO":
            print("plus mean map - LIO yaw deg",round(deg(wrap_yaw(fit.yaw+offset-r.theta)),3))
        if label == "map":
            delta = {}
            for k in TARGETS:
                g = points[k]
                en = s.frame.project(GeoPoint(g["latitude_deg"],g["longitude_deg"]))[:2]
                delta[k] = round(math.dist(fit.project_xy(en),current.project_xy(en)),3)
            print("same target projection difference m, not truth",delta)


def main(folder, seconds):
    rospy.init_node("survey_reference_read", anonymous=True, disable_rosout=True)
    refs, antenna, kinds = [], {}, Counter()
    def tf(m):
        for x in m.transforms:
            if x.child_frame_id in ("gnss_link","gnss_secondary_link") and x.header.frame_id == "base_link":
                antenna[x.child_frame_id] = x.transform.translation
    subs = [rospy.Subscriber(REFERENCE_TOPIC,GeographicReference,refs.append,queue_size=5),
            rospy.Subscriber("/tf_static",TFMessage,tf,queue_size=5)]
    deadline = time.monotonic()+3.
    while time.monotonic()<deadline and (not refs or not refs[-1].ready or len(antenna)<2):
        time.sleep(.05)
    if not refs or not refs[-1].ready or len(antenna)<2:
        raise SystemExit("No active reference or antenna transforms")
    r = refs[-1]
    first,second = antenna["gnss_link"],antenna["gnss_secondary_link"]
    baseline = math.hypot(first.x-second.x, first.y-second.y,first.z-second.z)
    print("live TF baseline m",baseline)
    prefix = "/slicer_geographic_localization"
    p = rospy.get_param(prefix + "/geographic")
    mount = AntennaMount(rospy.get_param(prefix+"/base_to_laser/translation"),
                         p["antenna_center_above_laser_m"],p["heading_baseline_yaw_deg"])
    inp = Inputs(mount,baseline)
    s = inp._session
    s.frame = EnuFrame(GeoPoint(r.origin_latitude_deg, r.origin_longitude_deg, r.origin_ellipsoid_height_m))
    s.begin_preparation(rospy.Time.now().to_nsec())
    wheels = []
    def wheel(msg):
        if msg.child_frame_id == "base_link" and msg.header.frame_id == "odom":
            wheels.append(_pose(msg))
    def heading(h):
        kinds[(h.heading_type, h.usable)] += 1
        inp._heading(h)
    subs += [rospy.Subscriber(k,c,f,queue_size=40) for k,c,f in (
        ("/gnss/fix",NavSatFix,inp._fix),("/gnss/fix_quality",DiagnosticArray,inp._quality),
        ("/odometry/global",Odometry,inp._map_pose),("/lio/odom",Odometry,inp._lio_pose),
        ("/ugv/internal/wheel_odom",Odometry,wheel),
        ("/lio/base_attitude",QuaternionStamped,inp._attitude),("/gnss/heading",Heading,heading))]
    until = time.monotonic()+seconds
    while time.monotonic()<until and not rospy.is_shutdown():
        time.sleep(.1)
        with inp._lock:
            now = rospy.Time.now().to_nsec()
            for fix in inp._fix_adapter.poll(now):
                s.observe(fix,now)
            s.process_pending(now)
    for sub in subs:
        sub.unregister()
    print("heading",dict(kinds),"ready",sum(t.ready for t in refs),"/",len(refs))
    if any(t.version != r.version for t in refs) or not refs[-1].ready:
        raise SystemExit("Reference changed or became unavailable")
    compare(inp, r, read_points(folder), wheels)


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[2]))
