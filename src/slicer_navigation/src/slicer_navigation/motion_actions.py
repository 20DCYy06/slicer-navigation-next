"""ROS contracts for motion controllers within the navigation action worker."""

import math

from slicer_interfaces.msg import (
    BaseGoAction, BaseGoFeedback, BaseGoResult,
    BaseTurnAction, BaseTurnFeedback, BaseTurnResult,
    NavigateDirectAction, NavigateDirectFeedback, NavigateDirectResult,
)

GO = "BaseGo"
TURN = "BaseTurn"
DIRECT = "NavigateDirect"
ACTIONS = {
    GO: ("/ugv/base/go", BaseGoAction),
    TURN: ("/ugv/base/turn", BaseTurnAction),
    DIRECT: ("/ugv/navigate_direct", NavigateDirectAction),
}


def validate_motion(kind, goal):
    if goal.timeout.to_sec() < 0:
        return "Timeout must be nonnegative"
    if kind == GO:
        if not math.isfinite(goal.distance_m):
            return "Distance must be finite"
        if not math.isfinite(goal.max_speed_mps) or goal.max_speed_mps <= 0:
            return "Maximum speed must be finite and positive"
    elif kind == TURN:
        if not math.isfinite(goal.angle_deg):
            return "Angle must be finite"
    else:
        if goal.mode != goal.LOCAL_POSE or goal.local_target.header.frame_id != "map":
            return "NavigateDirect requires LOCAL_POSE in map"
        pose = goal.local_target.pose
        p, q = pose.position, pose.orientation
        if p.z != 0 or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return "Direct navigation requires finite planar coordinates"
    return None


def motion_result(kind, code, reason, controller=None):
    remaining = controller.remaining if controller is not None else math.nan
    if kind == DIRECT:
        return NavigateDirectResult(code=code, reason=reason, position_error_m=remaining)
    progress = controller.progress if controller is not None else math.nan
    if kind == GO:
        return BaseGoResult(code=code, reason=reason, traveled_m=progress, error_m=remaining)
    return BaseTurnResult(code=code, reason=reason, turned_deg=progress, error_deg=remaining)


def motion_feedback(kind, phase, controller):
    remaining = controller.remaining if controller is not None else math.nan
    if kind == DIRECT:
        return NavigateDirectFeedback(phase=phase, remaining_distance_m=remaining)
    progress = controller.progress if controller is not None else math.nan
    speed = controller.speed if controller is not None else math.nan
    if kind == GO:
        return BaseGoFeedback(traveled_m=progress, remaining_m=remaining, speed_mps=speed)
    return BaseTurnFeedback(turned_deg=progress, remaining_deg=remaining, angular_speed_degps=speed)
