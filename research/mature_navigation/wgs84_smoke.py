"""Send a serialized WGS84 request through existing projection code to an isolated native planner."""
import argparse
from dataclasses import replace
import io
import json
import math
from pathlib import Path

from slicer_interfaces.msg import NavigateToPointGoal
from slicer_localization.geographic_session import GeographicSession, GeographicUnavailable
from slicer_localization.geographic_transform import GeoPoint, MapFromEnu

from online import evaluate
from worlds import WORLDS


def run(folder):
    goal = NavigateToPointGoal(mode=NavigateToPointGoal.WGS84,
                               latitude_deg=22.30002, longitude_deg=113.50006,
                               xy_tolerance_m=.14)
    wire = io.BytesIO()
    goal.serialize(wire)
    goal = NavigateToPointGoal().deserialize(wire.getvalue())
    # Stand in for a previously committed outdoor localization session.
    session = GeographicSession((.065, 0.), GeoPoint(22.3, 113.5, 30.), version_seed=7)
    session.transform = MapFromEnu(math.radians(30.), (3., 8.), .01, .01)
    projected = session.project(goal.latitude_deg, goal.longitude_deg)
    assert projected.yaw is None and projected.transform_version == 7
    world = WORLDS['open_far']
    x, y = projected.x, projected.y
    assert 7.1 < x < 7.4 and 12.8 < y < 13.2
    bearing = math.atan2(y-world.start[1], x-world.start[0])
    evaluate(replace(world, goal=(x,y,bearing), xy_tol=goal.xy_tolerance_m, yaw_tol=-1.),
             'lattice-rpp', folder, 90)
    summary = json.loads((folder/'summary.json').read_text())
    assert summary['status'] == 'reached_stopped' and summary['truth_rejections'] == 0
    session.invalidate('fixture localization session changed')
    try:
        session.project(goal.latitude_deg, goal.longitude_deg)
    except GeographicUnavailable:
        pass
    else:
        raise AssertionError('invalidated session still accepted a geographic goal')
    (folder/'projection.json').write_text(json.dumps(dict(
        latitude_deg=goal.latitude_deg, longitude_deg=goal.longitude_deg, map_xy=[x,y],
        transform_version=projected.transform_version, requires_yaw=False,
        post_invalidation_projection_refused=True, wire_bytes=len(wire.getvalue())), indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    run(parser.parse_args().out)
