"""Pick a private observed destination for one public map position goal."""
from dataclasses import dataclass
from time import monotonic

import numpy as np
import rospy
from nav_msgs.msg import Path
from slicer_navigation.observed_space import grid_cell
from mission import FrontierTargets


@dataclass
class Choice:
    plan: Path
    observation: object = None


def observation_plan(plan, pose, start, goal, grid, visited):
    """Runs on NavigationServer's existing planning worker, without motion authority."""
    if grid is None:
        return Choice(Path())
    p, q = start.pose.position, goal.pose.position
    idx = grid_cell(grid, q.x, q.y)
    if idx is not None and grid.data[idx] >= 0:
        if grid.data[idx] >= 99:
            # A known occupied endpoint cannot be solved by touring the site.
            return Choice(Path())
        direct = plan(start, goal, 0.).plan
        if direct.poses:
            return Choice(direct)

    # Remove only the all-unknown outside margin from the scoring copy.
    # Keep soft inflation traversable; let the installed planner decide actual paths.
    meta = grid.info
    image = np.asarray(grid.data).reshape(meta.height, meta.width)
    known = image >= 0
    iy = np.flatnonzero(known.any(axis=1))
    ix = np.flatnonzero(known.any(axis=0))
    if not iy.size:
        return Choice(Path())
    image = image[iy[0]:iy[-1]+1, ix[0]:ix[-1]+1]
    seen = np.where(image < 0, -1, np.where(image >= 99, 100, 0)).astype(np.int8)
    r = meta.resolution
    origin = meta.origin.position
    search = FrontierTargets()
    for x,y in visited:
        search.exclude((x,y),float('inf'))
    now = monotonic()
    options = search.candidates(seen, r, origin.x + ix[0]*r, origin.y + iy[0]*r,
                                (p.x,p.y), (q.x,q.y), now, 'route')
    for x,y,bearing in options:
        waypoint = pose(x,y,bearing)
        path = plan(start, waypoint, 0.).plan
        if path.poses:
            rospy.loginfo("Observed approach %.3f %.3f for %.3f %.3f, %d choices, %.3f s",
                          x,y,q.x,q.y,len(options),monotonic()-now)
            return Choice(path, waypoint)
    rospy.loginfo("No observed departure for %.3f %.3f, %d choices",q.x,q.y,len(options))
    return Choice(Path())
