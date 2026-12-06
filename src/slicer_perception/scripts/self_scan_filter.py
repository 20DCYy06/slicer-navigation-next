#!/usr/bin/env python3
"""在base_link切片后的scan中屏蔽车身矩形内回波，保留车头近场障碍。"""
import math
import copy
import yaml
import rospy
from sensor_msgs.msg import LaserScan


MAX_OCCLUDED_BINS = 2
MAX_SURFACE_GAP_M = 0.10  # One cell in the competition global costmap.


def front_scan_ranges(scan, half_angle):
    """Mask the front-sector edges and short no-return gaps in a surface."""
    ranges = []
    for i, distance in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        angle = math.atan2(math.sin(angle), math.cos(angle))
        ranges.append(distance if abs(angle) <= half_angle else math.nan)

    last_hit = None
    for i, distance in enumerate(ranges):
        if scan.range_min <= distance < scan.range_max:
            if last_hit is not None:
                gap_count = i - last_hit - 1
                if 0 < gap_count <= MAX_OCCLUDED_BINS:
                    angle = (i - last_hit) * scan.angle_increment
                    separation = math.hypot(distance * math.cos(angle) - ranges[last_hit],
                                            distance * math.sin(angle))
                    if separation <= MAX_SURFACE_GAP_M:
                        ranges[last_hit + 1:i] = [math.nan] * gap_count
            last_hit = i
        elif distance != math.inf:
            last_hit = None
    return ranges


def main():
    rospy.init_node('slicer_scan_filter')
    c=yaml.safe_load(open(rospy.get_param('~config_file'),encoding='utf-8'))
    half_x=c['chassis']['body_length']/2+c['sensors']['self_filter_padding']
    half_y=c['chassis']['body_width']/2+c['sensors']['self_filter_padding']
    front_half_angle=math.radians(float(c['sensors']['front_fov_deg'])/2.0)
    if not 0 < front_half_angle <= math.pi:
        raise ValueError('front_fov_deg must be within (0, 360]')
    pub=rospy.Publisher('/scan',LaserScan,queue_size=2)
    front_pub=rospy.Publisher('/scan_front',LaserScan,queue_size=2)
    def callback(msg):
        if msg.header.frame_id!=c['frames']['base']:
            rospy.logerr_throttle(5,'Scan self-filter requires base_link scan; refusing wrong-frame cloud')
            return
        ranges=list(msg.ranges)
        for i,r in enumerate(ranges):
            theta=msg.angle_min+i*msg.angle_increment
            if math.isfinite(r) and abs(r*math.cos(theta))<=half_x and abs(r*math.sin(theta))<=half_y:
                # NaN: do not raytrace-clear through the self-occluded body.
                ranges[i]=float('nan')
        msg.ranges=ranges
        pub.publish(msg)
        front=copy.copy(msg)
        front.ranges = front_scan_ranges(msg, front_half_angle)
        front_pub.publish(front)
    rospy.Subscriber('/scan_raw',LaserScan,callback,queue_size=2);rospy.spin()


if __name__=='__main__':main()
