"""Behavior checks for the standalone executable."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile


def run_case(binary, root, name, start, goal, blocked=(), extra=(), size=(150, 150)):
    width, height = size
    rows = [["."] * width for _ in range(height)]
    for x, y in blocked:
        rows[y][x] = "#"
    root = root / name
    root.mkdir()
    scene = root / "scene.txt"
    scene.write_text(
        f"{width} {height} .02 0 0\n-.175 .105 -.18 .18\n"
        + " ".join(map(str, start)) + "\n"
        + " ".join(map(str, goal)) + "\n"
        + "\n".join(map("".join, rows)) + "\n"
    )
    subprocess.run([binary, str(scene), str(root), *extra], check=True)
    result = json.loads((root / "C.json").read_text())
    with (root / "C.csv").open() as file:
        return result, list(csv.DictReader(file))


def main():
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        binary = sys.argv[1]
        straight, _ = run_case(binary, root, "straight", (0.6, 1.5, 0), (2.4, 1.5, math.pi, .06, -1))
        assert straight["status"] == "success" and straight["turn_rad"] < .01, straight
        reverse, path = run_case(binary, root, "reverse", (2.1, 1.5, 0), (1.4, 1.5, 0, .06, .1))
        assert reverse["status"] == "success" and reverse["reverse_m"] > .60, reverse
        assert any(float(p["distance"]) < 0 for p in path)
        spin, _ = run_case(binary, root, "spin", (1.5, 1.5, 0), (1.5, 1.5, math.pi / 2, .05, .08))
        assert spin["status"] == "success" and spin["length_m"] == 0, spin
        yaw_goal = (1.5, 1.5, math.pi / 32, .05, .025)
        coarse, _ = run_case(binary, root, "coarse_yaw", (1.5, 1.5, 0), yaw_goal)
        finer, _ = run_case(binary, root, "finer_yaw", (1.5, 1.5, 0), yaw_goal, extra=("--headings", "64"))
        assert coarse["status"] == "goal_heading_discretization", coarse
        assert finer["status"] == "success" and finer["length_m"] == 0, finer
        wall = [(75, y) for y in range(150)]
        closed, _ = run_case(binary, root, "closed", (.6, 1.5, 0), (2.4, 1.5, 0, .06, -1), wall)
        assert closed["status"] == "map_disconnected", closed
        filled_goal = [(x, y) for x in range(110, 130) for y in range(65, 85)]
        target, _ = run_case(binary, root, "goal_region_occupied", (.6, 1.5, 0),
                             (2.4, 1.5, 0, .06, -1), filled_goal)
        assert target["status"] == "goal_region_occupied" and target["segments"] == 0, target
        # Both sides of the wall are observed. The only crossing initially
        # requires moving away from the goal, past a 6 m window's far edge.
        ramp = [(250, y) for y in range(270)]
        detour, _ = run_case(binary, root, "detour", (2, 2.1, 0), (8, 2.1, 0, .09, -1),
                             ramp, ("--steps", "12"), (500, 350))
        assert detour["status"] == "success" and detour["windows"] >= 2, detour
        assert detour["blocked_global_edges"] > 0 and detour["length_m"] > 8, detour


if __name__ == "__main__":
    main()
