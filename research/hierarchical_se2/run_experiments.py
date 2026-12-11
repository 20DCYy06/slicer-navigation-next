"""Run the standalone comparison and summarize reproducible Jetson timings."""
import argparse
import csv
import json
import math
from pathlib import Path
import shutil
import statistics
import subprocess
import tempfile


def hse2(binary, case, output, *args):
    subprocess.run([binary, case / "scene.txt", output, "--steps", "12", *args], check=True)


def read_json(path):
    return json.loads(path.read_text()) if path.exists() else {}


def write_csv(path, rows):
    if not rows:
        return
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def compare(scenes, results):
    rows = []
    for case in scenes:
        folder = results / case.name
        baseline = read_json(folder / "baseline.json")
        staged = [
            ("A global", baseline, read_json(folder / "A_audit.json")),
            ("A DWA", baseline.get("dwa", {}), read_json(folder / "A_dwa_audit.json")),
            *[(m, read_json(folder / f"{m}.json"), read_json(folder / f"{m}.json")) for m in "BC"],
            *[(f"{m} explore", read_json(folder / "explore" / f"{m}.json"),
               read_json(folder / "explore" / f"{m}.json")) for m in "BC"],
        ]
        keys = ("elapsed_ms", "length_m", "turn_rad", "reverse_m", "goal_error_m", "goal_yaw_error_rad",
                "path_occupied_sweeps", "path_unknown_sweeps", "clearance_lower_bound_m",
                "observed_clearance_lower_bound_m", "windows", "expanded", "blocked_global_edges",
                "max_distance_to_goal_m")
        for method, plan, swept in staged:
            if not plan:
                continue
            metrics = {key: swept.get(key, "") for key in keys}
            metrics["elapsed_ms"] = plan.get("elapsed_ms", "")
            if method == "A global":
                metrics["length_m"] = plan.get("path_length_m", "")
                metrics["goal_error_m"] = plan.get("goal_gap_m", "")
            if method == "A DWA" and plan["status"] != "not_run":
                metrics["length_m"] = plan.get("distance_m", "")
                metrics["goal_error_m"] = plan.get("goal_gap_m", "")
            rows.append({"scene": case.name, "method": method, "status": plan["status"], **metrics})
    return rows


def benchmark(binary, scenes, results, repeats):
    chosen = {
        "aisle85-frozen": True,
        "metal-gate-frozen": True,
        "synthetic-narrow-straight": False,
        "synthetic-offset": False,
        "synthetic-long-wall": False,
        "synthetic-u-trap": False,
        "synthetic-final-heading": False,
    }
    samples, rollup = [], []
    with tempfile.TemporaryDirectory(dir=results) as directory:
        temp = Path(directory)
        for case in scenes:
            if case.name not in chosen:
                continue
            args = ["--only", "C"] + (["--explore-unknown"] if chosen[case.name] else [])
            runs, windows = [], []
            for run in range(repeats):
                hse2(binary, case, temp, *args)
                measured = read_json(temp / "C.json")
                with (temp / "C_windows.csv").open() as file:
                    traces = list(csv.DictReader(file))
                windows.extend(float(t["elapsed_ms"]) for t in traces)
                row = {"scene": case.name, "run": run + 1, "explore": chosen[case.name],
                       **{k: measured[k] for k in ("status", "elapsed_ms", "cpu_ms", "peak_rss_kib", "windows")},
                       "slowest_window_ms": max((float(t["elapsed_ms"]) for t in traces), default=0)}
                samples.append(row)
                runs.append(row)
            durations = sorted(r["elapsed_ms"] for r in runs)
            rank95 = lambda values: sorted(values)[math.ceil(len(values) * .95) - 1] if values else 0
            rollup.append({
                "scene": case.name, "explore": chosen[case.name], "runs": len(runs),
                "statuses": " ".join(sorted({r["status"] for r in runs})),
                "run_p50_ms": statistics.median(durations), "run_p95_ms": rank95(durations),
                "run_max_ms": durations[-1], "window_samples": len(windows), "window_p95_ms": rank95(windows),
                "cpu_p50_ms": statistics.median(r["cpu_ms"] for r in runs),
                "peak_rss_kib": max(r["peak_rss_kib"] for r in runs),
            })
    write_csv(results / "perf_samples.csv", samples)
    write_csv(results / "perf_summary.csv", rollup)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--scenes", type=Path, required=True)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--baseline-results", type=Path)
    parser.add_argument("--repeat", type=int, default=0, help="C timing runs per selected scenario")
    options = parser.parse_args()
    scenes = sorted(p.parent for p in options.scenes.glob("*/scene.txt"))
    if not scenes:
        parser.error("no scenario directories")
    options.results.mkdir(parents=True, exist_ok=True)
    for case in scenes:
        out = options.results / case.name
        hse2(options.binary.resolve(), case, out)
        if case.name.startswith(("aisle85-", "metal-gate-", "white-wall-")):
            hse2(options.binary.resolve(), case, out / "explore", "--explore-unknown")
        if case.name == "synthetic-coarse-gap":
            hse2(options.binary.resolve(), case, out / "without_feedback", "--only", "C", "--no-edge-feedback")
        if not options.baseline_results:
            continue
        baseline = options.baseline_results / case.name
        for name in ("baseline.json", "A.csv", "A_dwa.csv"):
            if (baseline / name).exists():
                shutil.copyfile(baseline / name, out / name)
        audits = [param for option, name in (("--audit", "A.csv"), ("--audit-dwa", "A_dwa.csv"))
                  if (out / name).exists() for param in (option, out / name)]
        if audits:
            hse2(options.binary.resolve(), case, out, "--only", "A", *audits)
    write_csv(options.results / "comparison.csv", compare(scenes, options.results))
    if options.repeat > 0:
        benchmark(options.binary.resolve(), scenes, options.results, options.repeat)


if __name__ == "__main__":
    main()
