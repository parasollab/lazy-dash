"""Compare smart_solve trials with the SMART paper (comparison.md): Fig. 6 and the swap of Fig. 7.

  python3 runner/compare_smart_paper.py results/smart/{smart,sequential,greedy}.jsonl --out results/smart

One file per strategy (smart_solve --guidance), named after it; runner/run_eval.sh smart writes them.
runner/data/smart_paper.csv was read off the figure. The paper used one core of a Xeon E5-1660 v3.
"""
from __future__ import annotations

import argparse
import csv
import json
import statistics
from collections import defaultdict
from pathlib import Path

from run_trials import ROOT, STEPS_PER_SECOND

PAPER = ROOT / "runner" / "data" / "smart_paper.csv"
# Named as in smart_paper.csv: label, our value, digits.
VALUES = {"first_solution": ("First solution (s)", lambda r: r["first_solution_time"], 2),
          "duration": ("Duration at the end (s)", lambda r: r["makespan"] / STEPS_PER_SECOND, 1),
          "steps": ("Steps", lambda r: r["steps"], 1)}


def load(paths: list[Path]) -> dict:
    """(benchmark, setup, strategy) -> trials."""
    groups = defaultdict(list)
    for path in paths:
        for line in path.read_text().splitlines():
            t = json.loads(line)
            benchmark, setup = ("swap", "3x2") if t["scene"] == "swap" else t["scene"].split("-")[:2]
            groups[benchmark, setup, path.stem].append(t)
    return groups


def summary(trials: list[dict]) -> dict:
    """value -> (mean, deviation)"""
    ok = [t for t in trials if t["success"]]
    out = {"success": (len(ok) / len(trials), None)}
    for value, (_, of, _) in VALUES.items():
        x = [of(t) for t in ok]
        if x:
            out[value] = statistics.mean(x), statistics.stdev(x) if len(x) > 1 else None
    return out


def cell(x, digits: int) -> str:
    if x is None:
        return "-"
    mean, deviation = x
    return f"{mean:.{digits}f}" + (f" ± {deviation:.{digits}f}" if deviation is not None else "")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trials", type=Path, nargs="+")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "smart")
    args = ap.parse_args()
    paper = defaultdict(dict)
    with PAPER.open(newline="") as f:
        for r in csv.DictReader(f):
            deviation = float(r["deviation"]) if r["deviation"] else None
            paper[r["benchmark"], r["setup"], r["strategy"]][r["metric"]] = float(r["mean"]), deviation
    trials = load(args.trials)
    lines = ["Each cell: here / in the paper.", "",
             "| Benchmark | Arms x cubes | Strategy | Solved | " + " | ".join(v[0] for v in VALUES.values()) + " |",
             "|" + "---|" * (4 + len(VALUES))]
    for key, theirs in paper.items():
        if key in trials:
            ours = summary(trials[key])
            cells = [f"{ours['success'][0]:.0%} / {theirs['success'][0]:.0%}"]
            cells += [f"{cell(ours.get(v), d)} / {cell(theirs.get(v), d)}" for v, (_, _, d) in VALUES.items()]
            lines.append("| " + " | ".join([*key, *cells]) + " |")
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "comparison.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
