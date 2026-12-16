"""Subscriber-only shadow of the installed alignment. No state leaves this process."""
from collections import Counter
import math
from statistics import median
from threading import RLock
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import QuaternionStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from slicer_gnss.msg import Heading
from slicer_localization.alignment import interpolate_pose
from slicer_localization.antenna_geometry import AntennaMount
from slicer_localization.geographic_node import RosGeographicSession
from slicer_localization.geographic_session import GeographicSession
from slicer_localization.gnss_adapter import FixAdapter

# Independent of user-specific ROS services. Only reuse the input decoders.
class Inputs:
    _fix = RosGeographicSession._fix
    _quality = RosGeographicSession._quality
    _heading = RosGeographicSession._heading
    _attitude = RosGeographicSession._attitude
    _map_pose = RosGeographicSession._map_pose
    _lio_pose = RosGeographicSession._lio_pose
    _append_pose = RosGeographicSession._append_pose
    _map_frame = "map"
    _lio_frame = "odom"
    _lio_child_frame = "base_link"

    def __init__(self, mount, baseline):
        self._lock = RLock()
        self._mount = mount
        self._session = GeographicSession(None, antenna_mount=mount, baseline_m=baseline)
        self._fix_adapter = FixAdapter()
        self.counts = Counter()
        self.errors = []
        self.first = None
        self.span = 0.

    def tick(self, now):
        with self._lock:
            s = self._session
            corrected = []
            for fix in self._fix_adapter.poll(now):
                self.counts["fixes"] += 1
                self.counts["usable"] += int(fix.usable)
                self.counts["measured"] += int(fix.usable and fix.covariance_measured)
                corrected.extend(s.observe(fix, now))
                if not fix.usable:
                    corrected.clear()
            corrected.extend(s.process_pending(now))
            self.counts["max_pairs"] = max(self.counts["max_pairs"], len(s.pairs))
            if s.map_poses:
                p = s.map_poses[-1].xy
                if self.first is None:
                    self.first = p
                self.span = max(self.span, math.dist(p, self.first))
            # Never score an observation used to fit the transform.
            for obs in corrected:
                if obs.stamp_ns > s._committed_stamp:
                    pose = interpolate_pose(s.map_poses, obs.stamp_ns, s.max_pose_gap_ns)
                    self.errors.append(math.dist((obs.x,obs.y), pose.xy))
            s.initialize(now)

    def report(self, name):
        s = self._session
        print(name, dict(self.counts), 'max_displacement_m', round(self.span,3),
              'antenna_geometry', s.phase_centers is not None, 'aligned', bool(s.version), s.reason)
        if s.transform:
            print('  yaw_deg', round(math.degrees(s.transform.yaw),3),'fit_rmse',round(s.transform.rmse_m,4))
        if self.errors:
            print('  held_out', len(self.errors),'postfit_median/max_m',round(median(self.errors),3),round(max(self.errors),3))


def main(seconds):
    rospy.init_node('survey_pair_check', anonymous=True, disable_rosout=True)
    prefix = "/slicer_geographic_localization"
    params = rospy.get_param(prefix + "/geographic")
    mount = AntennaMount(rospy.get_param(prefix+"/base_to_laser/translation"),
                         params["antenna_center_above_laser_m"], params["heading_baseline_yaw_deg"])
    copies = [Inputs(mount, params.get("antenna_baseline_m")), Inputs(mount, .3242)]
    kinds = Counter()
    def dispatch(message, method):
        if method == "_heading":
            kinds[message.heading_type, message.usable] += 1
        for obj in copies:
            getattr(obj, method)(message)
    subs = [rospy.Subscriber(topic, msg, dispatch, cb, queue_size=40) for topic, msg, cb in (
        ("/gnss/fix", NavSatFix, "_fix"), ("/gnss/fix_quality", DiagnosticArray, "_quality"),
        ("/gnss/heading", Heading, "_heading"), ("/odometry/global", Odometry, "_map_pose"),
        ("/lio/odom", Odometry, "_lio_pose"), ("/lio/base_attitude", QuaternionStamped, "_attitude"))]
    until = time.monotonic()+seconds
    while time.monotonic() < until and not rospy.is_shutdown():
        time.sleep(.1)
        stamp = rospy.Time.now().to_nsec()
        for obj in copies:
            obj.tick(stamp)
    for sub in subs:
        sub.unregister()
    print("heading", dict(kinds))
    for obj, name in zip(copies, ("as_configured", "prior_0.3242")):
        obj.report(name)


if __name__ == "__main__":
    import sys
    main(int(sys.argv[1]))
