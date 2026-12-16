"""Short read-only field check. No Action clients, publishers, services or param writes."""
from collections import Counter
import argparse
import math
from pathlib import Path
from statistics import median
import time

import rosgraph
import rospy
from diagnostic_msgs.msg import DiagnosticArray
from slicer_interfaces.msg import UgvStatus
from slicer_gnss.msg import Heading
from slicer_gnss.upstream_nmea import parse_nmea
from slicer_localization.alignment import PlanarPose, interpolate_pose
from slicer_localization.geographic_client import REFERENCE_TOPIC, RosGeographicClient
from slicer_localization.msg import GeographicReference
from slicer_localization.geographic_session import GeographicUnavailable
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from survey_points import PRINTED, TARGETS, read_points


def age(stamp):
    return (rospy.Time.now() - stamp).to_sec() if stamp.to_nsec() else math.inf


def gsv_strengths(sentence):
    """Read the SNR in each complete GSV group. Discard identities and positions."""
    line = sentence.strip()
    if not line.startswith('$') or line[3:6] != 'GSV' or parse_nmea(line) is None:
        return []
    fields = line.split('*', 1)[0].split(',')
    return [int(fields[i + 3]) for i in range(4, len(fields) - 3, 4)
            if fields[i].isdigit() and fields[i + 3].isdigit()]


def reception_summary(quality, strengths):
    counts = [int(q["satellites"]) for q in quality if q.get("satellites", "").isdigit()]
    kinds = Counter(q.get("fix_type", "?") for q in quality)
    used = f"{min(counts)}/{median(counts):g}/{max(counts)}" if counts else "缺少 GGA"
    snr = f"{median(strengths):g}/{max(strengths)}" if strengths else "缺少 GSV"
    return f"接收机 {dict(kinds)}，参与卫星 最少/中位/最多 {used}，信号 中位/最高 {snr}"


def motor_summary(fields):
    """Report the C30D wheel flags without inferring a reason from base_online."""
    value = fields.get("wheel_flags", "")
    if fields.get("wheel_fresh") != "True" or not value.isdecimal() or int(value) > 255:
        return "未收到新鲜轮速状态，无法确认使能和动力电源"
    flags = int(value)
    motor = "Motor ON" if flags & 16 else "Motor OFF"
    power = "有电" if flags & 32 else "未检出"
    fault = "，故障锁存" if flags & 4 else ""
    return f"C30D 轮速状态 {flags}，{motor}，动力电源{power}{fault}"


def paired_positions(status, geo, ref):
    """Compare base_link with base_link at the GNSS epoch, in one map version."""
    b = status[-1]
    if not b.wgs84_valid or not 0 <= age(b.wgs84_stamp) <= ref.max_fix_age.to_sec():
        return None
    poses = {}
    for item in reversed(status):
        if item.transform_version != b.transform_version:
            break
        pose = item.pose
        if item.pose_valid and pose.header.frame_id == "map" and not pose.header.stamp.is_zero():
            pos = pose.pose.position
            t = pose.header.stamp.to_nsec()
            poses[t] = PlanarPose(t, pos.x, pos.y, 0.)
    try:
        synced = interpolate_pose([poses[t] for t in sorted(poses)], b.wgs84_stamp.to_nsec(), 500_000_000)
    except ValueError:
        return None
    projected = geo.project(b.wgs84_latitude_deg, b.wgs84_longitude_deg)
    if projected.transform_version != b.transform_version:
        return None
    return synced.xy, (projected.x, projected.y)


def check(points, seconds):
    if not rosgraph.is_master_online():
        print("ROS Master 不在线。本工具不启动服务。")
        return 1
    rospy.init_node("survey_observer", anonymous=True, disable_rosout=True)
    geo = RosGeographicClient()
    status, quality, heading, refs, static, mcu = [], [], [], [], {}, []
    strengths = []
    def frames(msg):
        for t in msg.transforms:
            if t.child_frame_id in ("gnss_link", "gnss_secondary_link"):
                static[t.child_frame_id] = t.transform.translation
    subs = [rospy.Subscriber(k, c, cb, queue_size=20) for k, c, cb in (
        ("/gnss/nmea", String, lambda m: strengths.extend(gsv_strengths(m.data))),
        ("/ugv/status", UgvStatus, status.append), ("/gnss/fix_quality", DiagnosticArray, quality.append),
        ("/ugv/internal/mcu_feedback", DiagnosticArray, mcu.append),
        ("/gnss/heading", Heading, heading.append), (REFERENCE_TOPIC, GeographicReference, refs.append),
        ("/tf_static", TFMessage, frames))]
    time.sleep(seconds)
    for s in subs:
        s.unregister()
    recent = mcu[-1] if mcu and 0 <= age(mcu[-1].header.stamp) <= .30 else None
    print(motor_summary({v.key:v.value for s in recent.status for v in s.values} if recent else {}))
    fields = [{v.key:v.value for s in m.status for v in s.values} for m in quality]
    if fields:
        fixed = sum(q.get("gga_quality") == "4" and q.get("fresh_rtk_usable") == "true" for q in fields)
        print(f"主天线 可用固定解 {fixed}/{len(fields)}，最新差分龄期 {fields[-1].get('differential_age_s','?')} s，"
              f"消息龄期 {age(quality[-1].header.stamp):.2f} s")
    else:
        print("未收到主天线质量")
    print(reception_summary(fields, strengths))
    if heading:
        h = heading[-1]
        solution = (f"报文基线 {h.baseline_m:.3f} m，航向标准差 {h.heading_std_deg:.2f}°"
                    if h.usable else "本帧未获得有效定向")
        print(f"双天线 可用 {sum(t.usable for t in heading)}/{len(heading)}，末帧 {h.solution_status}/{h.heading_type}，"
              f"{solution}，龄期 {age(h.header.stamp):.2f} s")
        print("定向类型",dict(Counter(t.heading_type for t in heading)))
        usable = [t.baseline_m for t in heading if t.usable]
        if usable:
            print(f"有效基线范围 {min(usable):.3f} 至 {max(usable):.3f} m")
    else:
        print("未收到双天线定向")
    if len(static) == 2:
        a, b = static["gnss_link"], static["gnss_secondary_link"]
        print(f"定位采用的天线间距 {math.hypot(a.x-b.x,a.y-b.y,a.z-b.z):.3f} m")
    else:
        print("未见双天线静态外参")
    if not status or not 0 <= age(status[-1].header.stamp) <= .5:
        print("未收到新鲜的 /ugv/status")
        return 1
    b = status[-1]
    print(f"控制源 {b.active_velocity_source}，底盘就绪 {b.base_online}，停稳已确认 {b.stop_valid and b.stopped}，"
          f"Hold {b.hold}，急停 {b.estop}，人工 {b.manual_override}，任务 {b.goal_id or b.nav_goal_id or '无'}")
    if not b.base_online:
        print("底盘状态原文", b.reason or "无")
    print(f"地理配准 {b.alignment_state}，车体 WGS84 {b.wgs84_valid}，ENU 航向 {b.yaw_enu_valid}，"
          f"参考版本 {b.transform_version}。状态原文 {b.geographic_reason or '无'}")
    if not (b.alignment_state == UgvStatus.ALIGNMENT_READY and b.wgs84_valid and b.pose_valid and
            b.gnss_valid and b.gnss_fix_type == UgvStatus.GNSS_FIXED and geo.ready and
            geo.version == b.transform_version and refs and refs[-1].version == b.transform_version):
        print("地理参考、位姿或固定解未就绪，跳过目标投影。")
        return 2
    r = refs[-1]
    print(f"最近可供到点复核的数据龄期 {age(r.verification_stamp):.2f} s，方差 {r.verification_variance_m2:.4g} m²")
    positions = paired_positions(status, geo, r)
    if positions is None:
        print("没有同一版本、同时刻的位置对照，无法核验距离。")
        return 2
    pose, fix = positions
    diff = math.dist(pose, fix)
    print(f"同期车体位置  EKF ({pose[0]:.2f},{pose[1]:.2f})  RTK ({fix[0]:.2f},{fix[1]:.2f})  相差 {diff:.2f} m")
    if diff > .50:
        print("注意，位置差已超出默认 WGS84 到点容差 0.50 m，请勿依赖地图发点。")
    print("红字  黄字      map X/Y (m)       EKF直距   RTK直距 (m)")
    for k in TARGETS:
        g = points[k]
        t = geo.project(g["latitude_deg"],g["longitude_deg"])
        if t.transform_version != b.transform_version:
            raise RuntimeError("参考已变，请重新查看")
        dest = t.x, t.y
        print(f" {k}     {PRINTED[k]}     {t.x:7.2f} {t.y:7.2f}      {math.dist(dest,pose):6.2f}    {math.dist(dest,fix):6.2f}")
    print("仅显示坐标，不代表路径、控制权或停车余量已确认。")
    return 3 if diff > .50 else 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--seconds", type=int, choices=range(1,61), default=3, metavar="1..60")
    args = parser.parse_args()
    try:
        raise SystemExit(check(read_points(args.folder), args.seconds))
    except (OSError, ValueError, RuntimeError, GeographicUnavailable) as exc:
        raise SystemExit(str(exc))
