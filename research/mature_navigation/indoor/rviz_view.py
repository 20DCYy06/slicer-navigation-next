#!/usr/bin/env python3
"""Read-only RViz overlays and a latched position preview for the indoor point CLI."""
import math
from pathlib import Path
import subprocess
import threading

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Point, PoseStamped
from slicer_interfaces.msg import UgvStatus
from visualization_msgs.msg import Marker, MarkerArray


def guard_label(base, diag, now):
    def recent(stamp):
        return not stamp.is_zero() and 0 <= (now - stamp).to_sec() < .6

    alert = (.76, .08, .05)
    idle = (.10, .33, .58)
    if base is None or not recent(base.header.stamp):
        return 'Base status stale', alert
    if base.estop:
        return 'E-STOP', alert
    if not base.base_online:
        return 'Base offline', alert
    if base.manual_override:
        return 'Manual control', idle
    if diag is None or not recent(diag.header.stamp):
        return ('HOLD | ' if base.hold else '') + 'Guard status stale', alert
    entry = next((s for s in diag.status if s.name == 'slicer_guard'), None)
    if entry is None:
        return 'Guard status unavailable', alert
    if base.hold:
        return 'HOLD | Guard idle', idle
    if entry.message.startswith('HARD_STOP'):
        reason = 'sensor stale' if 'SENSOR_STALE' in entry.message else entry.message.rsplit(': ', 1)[-1].rstrip(')')
        return 'Guard STOP | ' + reason[:40], alert
    fields = {field.key: field.value for field in entry.values}
    if fields.get('phase') == 'evaluated' and entry.level == 0:
        return 'Guard pass', (.05, .42, .16)
    return 'Guard idle', idle


class View:
    def __init__(self):
        self.lock = threading.Lock()
        self.base = self.diag = None
        self.selected = None
        self.confirm_process = None
        self.dialog = rospy.get_param('~dialog', False)
        self.corners = rospy.get_param(rospy.get_param('~motion_ns', '/ugv/research/motion') + '/footprint')
        self.out = rospy.Publisher('/ugv/research/rviz_markers', MarkerArray, queue_size=1)
        self.target = rospy.Publisher('/ugv/research/rviz_target', PoseStamped, latch=True, queue_size=1)
        self.subs = [
            rospy.Subscriber('/ugv/research/rviz_pick', PoseStamped, self.pick, queue_size=1),
            rospy.Subscriber('/ugv/internal/base_status', UgvStatus, self.on_base, queue_size=1),
            rospy.Subscriber('/ugv/internal/guard_debug', DiagnosticArray, self.on_diag, queue_size=1),
        ]
        self.timer = rospy.Timer(rospy.Duration(.20), self.draw)

    def pick(self, msg):
        stamp = msg.header.stamp
        pose = msg.pose.position
        if (msg.header.frame_id != 'map' or stamp.is_zero() or
                not 0 <= (rospy.Time.now() - stamp).to_sec() < 2. or
                not all(map(math.isfinite, (pose.x, pose.y)))):
            rospy.logwarn('RViz selection requires a recent finite point in map')
            return
        target = PoseStamped()
        target.header = msg.header
        target.pose.position.x, target.pose.position.y = pose.x, pose.y
        target.pose.orientation.w = 1.
        with self.lock:
            if self.confirm_process is not None and self.confirm_process.poll() is None:
                rospy.logwarn('A field point confirmation or action is already open')
                return
            self.selected = target
            self.target.publish(target)
            if self.dialog:
                try:
                    self.confirm_process = subprocess.Popen([
                        'setpriv', '--pdeathsig', 'SIGINT', '--', str(Path(__file__).resolve().with_name('point')),
                        'confirm', '--dialog', '--stamp-ns', str(stamp.to_nsec())])
                except OSError as exc:
                    rospy.logerr('Cannot start confirmation dialog: %s. Use ./point confirm', exc)
        rospy.loginfo('RViz map target (%.3f, %.3f) selected. Confirm using ./point confirm', pose.x, pose.y)

    def on_base(self, msg):
        with self.lock:
            self.base = msg

    def on_diag(self, msg):
        with self.lock:
            self.diag = msg

    @staticmethod
    def marker(frame, namespace, kind, color):
        m = Marker(ns=namespace, id=0, type=kind, action=Marker.ADD, frame_locked=True)
        m.header.frame_id = frame
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.)
        return m

    def draw(self, _):
        with self.lock:
            caption, color = guard_label(self.base, self.diag, rospy.Time.now())
            selected = self.selected
        body = self.marker('base_link', 'body', Marker.LINE_STRIP, (.02, .22, .72))
        body.scale.x = .035
        body.points = [Point(x, y, .045) for x, y in self.corners + self.corners[:1]]
        guard = self.marker('base_link', 'guard', Marker.TEXT_VIEW_FACING, color)
        guard.pose.position.y = -.46
        guard.pose.position.z = .15
        guard.scale.z = .18
        guard.text = caption
        frames = [body, guard]
        if selected is not None:
            goal = self.marker('map', 'selected', Marker.SPHERE, (.82, .27, .02))
            goal.pose.position.x, goal.pose.position.y = selected.pose.position.x, selected.pose.position.y
            goal.pose.position.z = .06
            goal.scale.x, goal.scale.y, goal.scale.z = .15, .15, .04
            note = self.marker('map', 'confirm', Marker.TEXT_VIEW_FACING, (.55, .19, .01))
            note.pose.position.x, note.pose.position.y = goal.pose.position.x, goal.pose.position.y + .24
            note.pose.position.z, note.scale.z = .17, .15
            note.text = 'RViz pick'
            frames.extend((goal, note))
        self.out.publish(MarkerArray(markers=frames))


if __name__ == '__main__':
    rospy.init_node('slicer_indoor_view')
    View()
    rospy.spin()
