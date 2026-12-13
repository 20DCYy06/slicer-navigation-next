"""ROS diagnostics for the sweeps evaluated by the Guard."""

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point
import rospy
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from .motion_guard import GuardTrace


class GuardDebug:
    def __init__(self):
        self.diagnostics = rospy.Publisher("/ugv/internal/guard_debug", DiagnosticArray, queue_size=1)
        self.sweep = rospy.Publisher("/ugv/internal/guard_sweep", MarkerArray, queue_size=1)

    def new_trace(self):
        if self.diagnostics.get_num_connections() or self.sweep.get_num_connections():
            return GuardTrace()
        return None

    def publish(self, stamp, trace, source, requested, output, reason, footprint):
        if self.diagnostics.get_num_connections():
            values = dict(source=source, phase=trace.phase, elapsed_ms=trace.elapsed_ms,
                          requested_v_mps=requested[0], requested_w_radps=requested[1],
                          output_v_mps=output[0], output_w_radps=output[1])
            if trace.phase == "evaluated":
                values["trigger"] = trace.trigger
                if trace.grid_stamp is not None:
                    values["costmap_stamp_s"] = trace.grid_stamp.to_sec()
                if trace.collision_cell:
                    values["cell_x"], values["cell_y"], values["cell_value"] = trace.collision_cell
                    if trace.prior_free is not None:
                        values["history_reason"] = trace.prior_free["reason"]
                        values["history_frames"] = trace.prior_free["history_frames"]
                        values["costmap_seq"] = trace.prior_free["current_seq"]
                for name, sweep in trace.checks.items():
                    details = dict(motion_type=sweep.motion_type, collision=sweep.cause or "none",
                                   distance_m=sweep.distance_m, braking_distance_m=sweep.braking_distance_m,
                                   stop_time_s=sweep.stop_time_s, v_mps=sweep.twist[0],
                                   vy_mps=sweep.twist[1], w_radps=sweep.twist[2],
                                   swept_yaw_rad=sweep.pose_at(sweep.end)[2] - sweep.pose_at(0.)[2])
                    values.update((f"{name}_check_{key}", value) for key, value in details.items())
            level = DiagnosticStatus.OK
            if reason.startswith("HARD_STOP SENSOR_STALE"):
                level = DiagnosticStatus.STALE
            elif reason.startswith("HARD_STOP"):
                level = DiagnosticStatus.WARN
            status = DiagnosticStatus(name="slicer_guard", level=level, message=reason,
                                      values=[KeyValue(key, str(value)) for key, value in values.items()])
            self.diagnostics.publish(DiagnosticArray(header=Header(stamp=stamp, frame_id="base_link"),
                                                     status=[status]))
        if trace.phase == "evaluated" and trace.checks and self.sweep.get_num_connections():
            markers = [sweep_marker(stamp, trace.frame, name, sweep, footprint, name == trace.trigger)
                       for name, sweep in trace.checks.items()]
            self.sweep.publish(MarkerArray(markers=markers))


def sweep_marker(stamp, frame, name, sweep, footprint, triggered):
    color = {"observed": (.1, .8, 1.), "in_flight": (.9, .7, .15), "output": (.1, .95, .3),
             "transition": (.7, .35, .95)}
    marker = Marker(header=Header(stamp=stamp, frame_id=frame), ns=name,
                    type=Marker.LINE_LIST, action=Marker.ADD, lifetime=rospy.Duration(.2))
    marker.pose.orientation.w = 1.
    marker.scale.x = .006
    marker.color.r, marker.color.g, marker.color.b = (1., .17, .1) if triggered else color[name]
    marker.color.a = .85
    origin = None
    samples = 12 if sweep.end else 1
    for step in range(samples):
        t = sweep.end * step / max(1, samples - 1)
        x, y, yaw = sweep.pose_at(t)
        c, s = math.cos(yaw), math.sin(yaw)
        vertices = [Point(x + c * px - s * py, y + s * px + c * py, .03) for px, py in footprint]
        for index, point in enumerate(vertices):
            marker.points.extend((vertices[index - 1], point))
        center = Point(x, y, .03)
        if origin is not None and center != origin:
            marker.points.extend((origin, center))
        origin = center
    return marker
