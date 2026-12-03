#!/usr/bin/env python3
"""Check persistent marking and paired clearing in an isolated Noetic Costmap2DROS."""

import argparse
from collections import deque
import math
import os
import subprocess
import time
from urllib.parse import urlsplit

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import tf2_ros


LASER_X, LASER_Y, LASER_Z = 1.025, 1.025, .115
XYZ = ['x', 'y', 'z']
ORIGIN = ['origin_x', 'origin_y', 'origin_z']
LETHAL, FREE = 100, 0


def sensor_point(x, y, z=.20):
    # Invert the static sensor transform in this fixture: +90 degrees about Z.
    return y - LASER_Y, LASER_X - x, z - LASER_Z


def cloud(stamp, rows, names):
    fields = [PointField(name, 4 * i, PointField.FLOAT32, 1) for i, name in enumerate(names)]
    return point_cloud2.create_cloud(Header(stamp=stamp, frame_id='laser_link'), fields, rows)


def static_transform(parent, child, x=0., y=0., z=0., yaw=0.):
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = x
    transform.transform.translation.y = y
    transform.transform.translation.z = z
    transform.transform.rotation.z = math.sin(yaw / 2.)
    transform.transform.rotation.w = math.cos(yaw / 2.)
    return transform


def cell(grid, point):
    info = grid.info
    mx = math.floor((point[0] - info.origin.position.x) / info.resolution)
    my = math.floor((point[1] - info.origin.position.y) / info.resolution)
    assert 0 <= mx < info.width and 0 <= my < info.height, point
    return grid.data[my * info.width + mx]


def run_cases(marking, clearing, latest, run_costmap, stock):
    def stage(label, obstacles, rays, expected, hold=.35):
        started = time.monotonic()
        first_stamp = rospy.Time.now()
        last_map = None
        while time.monotonic() - started < 4.:
            if run_costmap.poll() is not None:
                raise RuntimeError(f'Costmap exited with status {run_costmap.returncode}')
            stamp = rospy.Time.now()
            marking.publish(cloud(stamp, [sensor_point(*point) for point in obstacles], XYZ))
            clearing.publish(cloud(stamp, [sensor_point(*end) + sensor_point(*origin)
                                           for end, origin in rays], XYZ + ORIGIN))
            time.sleep(.06)
            if latest and latest[-1].header.stamp >= first_stamp and time.monotonic() - started >= hold:
                last_map = latest[-1]
                observed = {point: cell(last_map, point) for point in expected}
                if observed == expected:
                    print(f'{label} {observed}', flush=True)
                    return
        raise AssertionError(f'{label}: expected {expected}, observed '
                             f'{None if last_map is None else {p: cell(last_map, p) for p in expected}}')

    stationary = (.575, 1.025)
    endpoint = (.125, 1.025)
    hidden = (-.225, 1.025)
    map_origin = (LASER_X, LASER_Y, LASER_Z)
    stage('stationary marking', [stationary, hidden], [], {stationary: LETHAL, hidden: LETHAL})
    stage('no return retains old obstacle', [], [], {stationary: LETHAL, hidden: LETHAL})
    stage('out-of-height returns retain old obstacle', [],
          [((*endpoint, .01), map_origin), ((*endpoint, .61), map_origin)],
          {stationary: LETHAL, hidden: LETHAL})
    stage('finite return clears old cell but retains observed endpoint and occluded cell', [endpoint],
          [(endpoint, map_origin)], {stationary: FREE, endpoint: LETHAL, hidden: LETHAL})

    early, late, synthetic = (.825, 1.125), (.825, 1.075), (.825, 1.025)
    end_early, end_late = (-.375, 1.105), (-.375, 1.080)
    stage('translation marking', [early, late, synthetic], [],
          {early: LETHAL, late: LETHAL, synthetic: LETHAL})
    stage('translation rays from both physical origins in one batch', [end_early, end_late],
          [(end_early, (1.025, 1.105, LASER_Z)), (end_late, (1.025, 1.080, LASER_Z))],
          {early: LETHAL if stock else FREE, late: LETHAL if stock else FREE,
           synthetic: FREE if stock else LETHAL, end_early: LETHAL, end_late: LETHAL})

    turning_old, turning_synthetic = (.975, 1.475), (1.025, 1.475)
    turning_end = (.965, 2.225)
    stage('rotation marking', [turning_old, turning_synthetic], [],
          {turning_old: LETHAL, turning_synthetic: LETHAL})
    stage('rotated transform applies to origin and endpoint', [turning_end],
          [(turning_end, (.965, .965, LASER_Z))],
          {turning_old: LETHAL if stock else FREE, turning_synthetic: FREE if stock else LETHAL,
           turning_end: LETHAL})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stock', action='store_true', help='verify the stock single-origin control')
    args = parser.parse_args()
    uri = urlsplit(os.environ.get('ROS_MASTER_URI', ''))
    if uri.hostname != '127.0.0.1' or uri.port in (None, 11311, 11391):
        raise SystemExit('Set ROS_MASTER_URI to a dedicated nonstandard loopback test Master')
    rospy.init_node('multi_origin_costmap_test', anonymous=True)
    costs = '/multi_origin_map/costmap'
    source = {'sensor_frame': 'laser_link', 'data_type': 'PointCloud2',
              'obstacle_range': 5., 'raytrace_range': 5.,
              'min_obstacle_height': .05, 'max_obstacle_height': .5,
              'observation_persistence': 0., 'expected_update_rate': 0.}
    layer_type = ('costmap_2d::ObstacleLayer' if args.stock
                  else 'slicer_navigation::MultiOriginObstacleLayer')
    print(layer_type, flush=True)
    rospy.set_param(costs, {
        'global_frame': 'map', 'robot_base_frame': 'base_link',
        'rolling_window': True, 'track_unknown_space': False,
        'width': 8., 'height': 8., 'resolution': .05,
        'update_frequency': 20., 'publish_frequency': 20., 'always_send_full_costmap': True,
        'footprint': [[-.165, -.160], [.115, -.160], [.115, .160], [-.165, .160]],
        'plugins': [{'name': 'obstacle_layer', 'type': layer_type}],
        'obstacle_layer': {
            'observation_sources': 'cloud clear', 'track_unknown_space': False, 'combination_method': 1,
            'cloud': dict(source, topic='/test_mark', marking=True, clearing=False),
            'clear': dict(source, topic='/test_clear', marking=False, clearing=True),
        },
    })
    marking = rospy.Publisher('/test_mark', PointCloud2, queue_size=2)
    clearing = rospy.Publisher('/test_clear', PointCloud2, queue_size=2)
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform([static_transform('map', 'base_link'),
                               static_transform('map', 'laser_link', LASER_X, LASER_Y, LASER_Z, math.pi / 2)])
    latest = deque(maxlen=1)
    subscriber = rospy.Subscriber(costs + '/costmap', OccupancyGrid, latest.append, queue_size=1)
    process = subprocess.Popen(['rosrun', 'costmap_2d', 'costmap_2d_node', '__name:=multi_origin_map'])
    try:
        run_cases(marking, clearing, latest, process, args.stock)
    finally:
        subscriber.unregister()
        process.terminate()
        process.wait(timeout=5)


if __name__ == '__main__':
    main()
