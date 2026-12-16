"""Audit the operator's ten measured sites. Ground marks are not antenna goals."""
import csv
import math
from pathlib import Path
from statistics import mean
import yaml

from slicer_localization.geographic_transform import EnuFrame, GeoPoint, rotate_xy

TARGETS = "123456"
CORNERS = "ABCD"
LABELS = CORNERS + TARGETS
# Handwritten red -> printed yellow. A..D identify building corners only.
PRINTED = dict(zip(TARGETS, "564231"))


def point(p):
    return GeoPoint(float(p["latitude_deg"]), float(p["longitude_deg"]),
                    float(p["altitude_ellipsoid_m"]))


def read_points(directory):
    data = yaml.safe_load((directory / "points.yaml").read_text())
    if data.get("datum") != "WGS84" or data.get("antenna") != "ANT1":
        raise ValueError("需要 ANT1 的 WGS84 实测地标")
    points = data["points"]
    if set(points) != set(LABELS):
        raise ValueError("点号应为 A 至 D 和 1 至 6")
    return points


def field_xy(points):
    frame = EnuFrame(point(points["A"]))
    en = {k: frame.project(point(p))[:2] for k, p in points.items()}
    angle = math.atan2(en["B"][1], en["B"][0])
    return {k: rotate_xy(v, -angle) for k, v in en.items()}, angle


def audit(directory):
    points = read_points(directory)
    xy, angle = field_xy(points)
    with (directory / "points.csv").open() as f:
        rows = list(csv.DictReader(f))
    summary = {p.pop("id"): p for p in rows}
    assert len(rows) == len(points) and set(summary) == set(points)
    print(f"A 为参照原点，A→B 为图右。图上方 ENU 航向 {90 + math.degrees(angle):.2f}°")
    print("红字  黄字    右/m     上/m    Fixed  离散/mm    纬度           经度")
    sessions = set()
    total = 0
    for k in LABELS:
        p = points[k]
        assert p["kind"] == ("target" if k in TARGETS else "boundary")
        assert {name: str(v) for name, v in p.items()} == summary[k], k
        with (directory / p["raw_file"]).open() as f:
            samples = list(csv.DictReader(f))
        stamps = [int(s["stamp_ns"]) for s in samples]
        assert len(samples) == p["sample_count"] and len(samples) >= 2
        assert all(s["gga_quality"] == "4" for s in samples)
        assert all(i < j for i, j in zip(stamps, stamps[1:]))
        assert (stamps[-1] - stamps[0]) == p["duration_s"] * 1e9
        for key in ("latitude_deg", "longitude_deg", "altitude_ellipsoid_m"):
            assert abs(mean(float(s[key]) for s in samples) - p[key]) < 1e-10, (k, key)
        frame = EnuFrame(GeoPoint(p["latitude_deg"], p["longitude_deg"], 0.))
        rms = math.sqrt(mean(sum(z*z for z in frame.project(
            GeoPoint(float(r["latitude_deg"]), float(r["longitude_deg"])))[:2]) for r in samples))
        assert round(rms, 5) == p["horizontal_std_m"]
        total += len(samples)
        sessions.update(s["session"] for s in samples)
        x, y = xy[k]
        print(f" {k}     {PRINTED.get(k,'-')}   {x:7.2f}  {y:7.2f}    {len(samples):3d}   {1000*rms:6.2f}   "
              f"{p['latitude_deg']:.9f}   {p['longitude_deg']:.9f}")
    print(total, "帧，接收机会话", len(sessions), "个。离散度只反映采样期内的波动。")
    for a, b in zip(CORNERS, "BCDA"):
        print(f"{a}{b} {math.dist(xy[a], xy[b]):.2f} m", end="   ")
    print("\nA～D 是建筑或围挡角点。图上距离不表示可通行。")


if __name__ == "__main__":
    import sys
    audit(Path(sys.argv[1]))
