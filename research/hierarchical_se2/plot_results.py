#!/usr/bin/env python3
"""Plot the A/B/C frozen-scene comparison using the scenario's original cells."""

import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, PathPatch, Polygon
from matplotlib.path import Path as DrawPath
from matplotlib.ticker import MaxNLocator


FREE, OCCUPIED, UNKNOWN = "#fcfcfa", "#283744", "#cfd8df"
INK, MUTED = "#172630", "#51616e"
START, GOAL = "#147489", "#ba414e"
BASELINE, DWA = "#65739a", "#5e3a9b"
TWO_D, SE2, EXPLORE = "#a96319", "#126b61", "#6c4db4"
COARSE, ABLATION = "#657882", "#a6476b"


@dataclass
class Scene:
    cells: np.ndarray
    extent: tuple
    resolution: float
    footprint: np.ndarray
    start: tuple
    goal: tuple
    provenance: dict


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def read_scene(folder):
    with (folder / "scene.txt").open() as source:
        width, height, resolution, x, y = map(float, source.readline().split())
        xmin, xmax, ymin, ymax = map(float, source.readline().split())
        start = tuple(map(float, source.readline().split()))
        goal = tuple(map(float, source.readline().split()))
        rows = [row.strip() for row in source]
    if len(rows) != height or any(len(row) != width for row in rows):
        raise ValueError(f"Invalid grid dimensions in {folder}")
    encoding = str.maketrans({"." : "0", "#" : "1", "?" : "2"})
    cells = np.frombuffer("".join(rows).translate(encoding).encode("ascii"), dtype=np.uint8)
    cells = (cells - ord("0")).reshape((int(height), int(width)))
    extent = (x, x + width * resolution, y, y + height * resolution)
    footprint = np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]])
    return Scene(cells, extent, resolution, footprint, start, goal,
                 read_json(folder / "provenance.json"))


def read_path(path, with_motion=False):
    fields = ("x", "y", "yaw", "distance", "turn") if with_motion else ("x", "y", "yaw")
    if not path.is_file():
        return np.empty((0, len(fields)))
    with path.open(newline="") as stream:
        rows = [[float(row[field]) for field in fields] for row in csv.DictReader(stream)]
    return np.asarray(rows).reshape(-1, len(fields))


def sample_motion(rows, spacing, corner_radius):
    """Sample the signed constant-curvature motions including pure yaw segments."""
    if not len(rows):
        return np.empty((0, 3))
    samples = []
    for x, y, yaw, distance, turn in rows[:-1]:
        count = max(1, math.ceil((abs(distance) + corner_radius * abs(turn)) / spacing))
        fraction = np.arange(count) / count
        half_turn = fraction * turn / 2
        chord = fraction * distance * np.sinc(half_turn / np.pi)
        samples.append(np.column_stack((x + chord * np.cos(yaw + half_turn),
                                        y + chord * np.sin(yaw + half_turn),
                                        yaw + 2 * half_turn)))
    samples.append(rows[-1:, :3])
    return np.concatenate(samples)


def footprint_vertices(poses, body):
    c = np.cos(poses[:, 2, None])
    s = np.sin(poses[:, 2, None])
    x = poses[:, 0, None] + c * body[:, 0] - s * body[:, 1]
    y = poses[:, 1, None] + s * body[:, 0] + c * body[:, 1]
    return np.stack((x, y), axis=-1)


def draw_sampled_sweep(ax, poses, body, color):
    if not len(poses):
        return
    # One compound fill gives uniform alpha where footprint samples overlap.
    rectangles = footprint_vertices(poses, body)
    sweep = DrawPath.make_compound_path_from_polys(rectangles)
    ax.add_patch(PathPatch(sweep, facecolor=color, edgecolor="none", alpha=0.19, zorder=2))


def draw_route(ax, poses, color, linestyle="-", *, endpoint=False, width=1.7):
    if not len(poses):
        return
    ax.plot(poses[:, 0], poses[:, 1], color=color, lw=width, ls=linestyle, zorder=4)
    if endpoint:
        ax.plot(*poses[-1, :2], color=color, marker="s", ms=4, mec="white", mew=.6, zorder=5)


def start_goal(ax, scene):
    x, y, yaw = scene.start
    gx, gy, gyaw, tolerance, yaw_tolerance = scene.goal
    body = footprint_vertices(np.asarray([scene.start]), scene.footprint)[0]
    ax.add_patch(Polygon(body, closed=True, fill=False, edgecolor=START, lw=1.0, zorder=5))
    ax.plot(x, y, marker="o", color=START, ms=5, mec="white", mew=.7, zorder=6)
    ax.plot(gx, gy, marker="*", color=GOAL, ms=9, mec="white", mew=.7, zorder=6)
    if tolerance > 0:
        ax.add_patch(Circle((gx, gy), tolerance, fill=False, edgecolor=GOAL,
                            lw=.8, ls="--", alpha=.85, zorder=3))
    directions = [(x, y, yaw, START)]
    if yaw_tolerance >= 0:
        directions.append((gx, gy, gyaw, GOAL))
    for px, py, heading, color in directions:
        ax.annotate("", xy=(px + .28 * math.cos(heading), py + .28 * math.sin(heading)),
                    xytext=(px, py), arrowprops=dict(arrowstyle="-|>", color=color, lw=1.1,
                    shrinkA=0, shrinkB=0), zorder=5)


def setup_map_axes(ax, scene):
    ax.imshow(scene.cells, extent=scene.extent, origin="lower", interpolation="nearest",
              cmap=ListedColormap([FREE, OCCUPIED, UNKNOWN]), vmin=0, vmax=2, zorder=0)
    ax.set(xlim=scene.extent[:2], ylim=scene.extent[2:], aspect="equal", xlabel="x (m)")
    ax.xaxis.set_major_locator(MaxNLocator(6))
    ax.yaxis.set_major_locator(MaxNLocator(6))
    ax.tick_params(colors=MUTED, labelsize=9, length=3)
    ax.xaxis.label.set_color(MUTED)
    for spine in ax.spines.values():
        spine.set_color("#b5bfc7")


def label(status):
    special = {
        "exploratory_goal": "goal through unknown",
        "exploratory_exit": "exit through unknown",
        "reached_in_ideal_plant": "reached in ideal plant",
        "local_planner_patience_exceeded": "DWA patience exceeded",
        "no_translation_progress": "no translation progress",
        "no_global_plan": "no global route",
        "not_run": "not run",
    }
    return special.get(status, status.replace("_", " "))


def panel_title(ax, title, status):
    ax.set_title(f"{title}\n{status}", color=INK, fontsize=12.2, loc="left", pad=10)


def render(folder, results, output):
    scene = read_scene(folder)
    summary = read_json(results / "baseline.json")
    b_summary = read_json(results / "B.json")
    c_summary = read_json(results / "C.json")
    figure, (a, b, c) = plt.subplots(1, 3, sharex=True, sharey=True, figsize=(14.5, 6.4))
    figure.patch.set_facecolor("white")
    figure.subplots_adjust(left=.058, right=.98, top=.74, bottom=.22, wspace=.15)
    for ax in (a, b, c):
        setup_map_axes(ax, scene)
        start_goal(ax, scene)
    a.set_ylabel("y (m)", color=MUTED)

    guide = read_path(results / "A.csv")
    dwa = read_path(results / "A_dwa.csv")
    draw_route(a, guide, BASELINE, "--")
    draw_sampled_sweep(a, dwa, scene.footprint, DWA)
    draw_route(a, dwa, DWA, endpoint=True)
    if summary:
        global_status = label(summary["status"])
        tracking_status = label(summary.get("dwa", {}).get("status", "not_run"))
        a_status = f"{global_status}\nDWA · {tracking_status}"
    else:
        a_status = "baseline result unavailable"
    panel_title(a, "A   Existing planner", a_status)

    radius = np.linalg.norm(scene.footprint, axis=1).max()
    spacing = min(scene.resolution / 2, .015)
    has_exploration = False
    for ax, method, title, color, summary in (
            (b, "B", "Fine 2D search", TWO_D, b_summary),
            (c, "C", "Hierarchical SE(2)", SE2, c_summary)):
        route = sample_motion(read_path(results / f"{method}.csv", with_motion=True),
                              spacing, radius)
        draw_sampled_sweep(ax, route, scene.footprint, color)
        draw_route(ax, route, color, endpoint=True)
        status = label(summary.get("status", "result_unavailable"))
        exploratory = sample_motion(read_path(results / "explore" / f"{method}.csv", with_motion=True),
                                    spacing, radius)
        if len(exploratory):
            has_exploration = True
            explore_summary = read_json(results / "explore" / f"{method}.json")
            draw_sampled_sweep(ax, exploratory, scene.footprint, EXPLORE)
            draw_route(ax, exploratory, EXPLORE, "--", endpoint=True)
            status += f"\nExploration · {label(explore_summary.get('status', 'result_unavailable'))}"
        panel_title(ax, f"{method}   {title}", status)
    draw_route(c, read_path(results / "C_guide.csv"), COARSE, ":", width=1.1)
    ablation = sample_motion(read_path(results / "without_feedback" / "C.csv", with_motion=True),
                             spacing, radius)
    draw_route(c, ablation, ABLATION, "-.", width=1.1)

    source = {
        "frozen_costmap_fallback": "Recorded costmap geometry",
        "recorded_legacy_scan_rebuild": "Rebuilt from recorded /scan",
        "synthetic_geometry": "Synthetic geometry",
    }.get(scene.provenance.get("kind"), "Scenario geometry")
    frame = scene.provenance.get("frame", "scene")
    goal_semantics = "pose goal" if scene.goal[-1] >= 0 else "position-only goal"
    display_name = folder.name.replace("-", " ").title()
    figure.text(.058, .922, display_name, color=INK, fontsize=22, fontweight="bold")
    figure.text(.058, .875, f"{source}  ·  {scene.resolution * 100:g} cm cells  ·  "
                          f"{frame} frame  ·  {goal_semantics}", color=MUTED, fontsize=11)

    scene_keys = [
        Patch(facecolor=FREE, edgecolor="#b5bfc7", label="Known free"),
        Patch(facecolor=OCCUPIED, label="Occupied"),
        Patch(facecolor=UNKNOWN, label="Unknown"),
        Line2D([], [], color=START, marker="o", linestyle="", label="Start"),
        Line2D([], [], color=GOAL, marker="*", linestyle="", label="Goal and tolerance"),
        Patch(facecolor=SE2, alpha=.19, label="Sampled physical footprint"),
    ]
    route_keys = [
        Line2D([], [], color=BASELINE, ls="--", label="A global guide"),
        Line2D([], [], color=DWA, label="A DWA ideal-plant trace"),
        Line2D([], [], color=TWO_D, label="B trajectory"),
        Line2D([], [], color=SE2, label="C trajectory"),
        Line2D([], [], color=COARSE, ls=":", label="C coarse guide"),
    ]
    if has_exploration:
        route_keys.append(Line2D([], [], color=EXPLORE, ls="--", label="Exploration only"))
    if len(ablation):
        route_keys.append(Line2D([], [], color=ABLATION, ls="-.", label="C without coarse feedback"))
    figure.legend(handles=scene_keys, loc="lower center", bbox_to_anchor=(.5, .116),
                  frameon=False, ncol=len(scene_keys), fontsize=10, columnspacing=1.3)
    figure.legend(handles=route_keys, loc="lower center", bbox_to_anchor=(.5, .067),
                  frameon=False, ncol=len(route_keys), fontsize=10, columnspacing=1.3)
    caption = "The background is the study grid. A consumes its own frozen planner grids when recorded."
    if has_exploration:
        caption += " Exploration does not certify traversal through unknown cells."
    figure.text(.5, .031, caption, color=MUTED, fontsize=9, ha="center")
    figure.savefig(output, dpi=165, facecolor="white")
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenes", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    folders = sorted(folder for folder in args.scenes.iterdir() if (folder / "scene.txt").is_file())
    if not folders:
        parser.error(f"No scene.txt files under {args.scenes}")
    for folder in folders:
        output = args.out / f"{folder.name}.png"
        render(folder, args.results / folder.name, output)
        print(output)


if __name__ == "__main__":
    main()
