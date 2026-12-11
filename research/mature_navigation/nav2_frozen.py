"""Compare the native Jazzy plugins on the same static grids, plant and sweep auditor."""
import argparse
import csv
from pathlib import Path
from nav2_runner import Session
from ros1_frozen import CASES, run
from baseline import read_scene


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--scenes", type=Path, required=True)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--auditor", type=Path, required=True)
    args = cli.parse_args()
    rows = []
    for case in CASES:
        scene = args.scenes / case
        resolution = read_scene(scene)[0]["resolution"]
        kinds = ["smac2d-rpp", "smac2d-mppi"]
        if abs(resolution - .05) < 1e-6:
            kinds.append("lattice-rpp")
        for kind in kinds:
            rows.append(run(scene, args.output / case / kind, kind, args.auditor, Session))
    with (args.output / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
