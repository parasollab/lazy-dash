"""Repeat the experiments of the SMART paper (Fig. 6 and the swap of Fig. 7) and print the
results next to the paper's.

  PYTHONPATH=python python3 runner/compare_smart_paper.py --jobs 8 --out results/smart

20 scenes for each of 3 benchmarks and 4 setups, 3 strategies and 30 s of CPU time per trial:
6 hours of CPU time in all. Trials that are in OUT/trials.jsonl are not run again.

runner/data/smart_paper.csv was read off the paper's figure. The paper used one core of a
Xeon E5-1660 v3.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import csv
import json
import statistics
import subprocess
from collections import defaultdict
from pathlib import Path

from lazydash.scenarios.smart import BENCHMARKS, SETUPS, make_smart, make_swap

ROOT = Path(__file__).resolve().parents[1]
STRATEGIES = ("smart", "sequential", "greedy")
STEPS_PER_SECOND = 128


def run(solver: Path, scene: Path, seed: int, strategy: str, seconds: float) -> dict:
    cmd = [solver, scene, "--seed", seed, "--guidance", strategy, "--time-limit", seconds, "--improve"]
    proc = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    lines = [line for line in proc.stdout.splitlines() if line.startswith("{")]
    stats = json.loads(lines[-1]) if lines else {"success": False, "failure": proc.stderr[-300:].strip()}
    return {"scene": scene.stem, "seed": seed, "strategy": strategy, "time_limit": seconds, **stats}


def summary(rows: list[dict]) -> dict:
    """metric -> (mean, deviation), named as in smart_paper.csv"""
    ok = [r for r in rows if r["success"]]
    out = {"success": (len(ok) / len(rows), None)}
    for metric, value in (("first_solution", lambda r: r["first_solution_time"]),
                          ("duration", lambda r: r["makespan"] / STEPS_PER_SECOND),
                          ("steps", lambda r: r["steps"])):
        if ok:
            x = [value(r) for r in ok]
            out[metric] = (statistics.mean(x), statistics.stdev(x) if len(x) > 1 else None)
    return out


def table(trials: list[dict]) -> str:
    paper = defaultdict(dict)
    with (ROOT / "runner" / "data" / "smart_paper.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            deviation = float(r["deviation"]) if r["deviation"] else None
            paper[r["benchmark"], r["setup"], r["strategy"]][r["metric"]] = (float(r["mean"]), deviation)
    groups = defaultdict(list)
    for t in trials:
        benchmark, setup = ("swap", "3x2") if t["scene"] == "swap" else t["scene"].split("-")[:2]
        groups[benchmark, setup, t["strategy"]].append(t)

    def cell(x, digits):
        if x is None:
            return "-"
        mean, deviation = x
        return f"{mean:.{digits}f}" + (f" ± {deviation:.{digits}f}" if deviation is not None else "")

    lines = ["Each cell: here / in the paper.", "",
             "| Benchmark | Arms x cubes | Strategy | Solved | First solution (s) | Duration at the end (s) | Steps |",
             "|---|---|---|---|---|---|---|"]
    for key, expected in paper.items():
        if key not in groups:
            continue
        ours = summary(groups[key])
        cells = [f"{ours['success'][0]:.0%} / {expected['success'][0]:.0%}"]
        cells += [f"{cell(ours.get(m), d)} / {cell(expected.get(m), d)}"
                  for m, d in (("first_solution", 2), ("duration", 1), ("steps", 1))]
        lines.append(f"| {key[0]} | {key[1]} | {key[2]} | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--solver", type=Path, default=ROOT / "build" / "smart_solve")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--time-limit", type=float, default=30.0, help="s of CPU time per trial")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "smart")
    args = ap.parse_args()

    scenes = [make_smart(b, s, i) for b in BENCHMARKS for s in SETUPS for i in range(args.trials)]
    todo = [(args.out / "scenes" / f"{s.name}.json", i % args.trials + 1, strategy)
            for i, s in enumerate(scenes) for strategy in STRATEGIES]
    todo += [(args.out / "scenes" / "swap.json", i + 1, "smart") for i in range(args.trials)]
    for scene in [*scenes, make_swap()]:
        scene.write(args.out / "scenes" / f"{scene.name}.json")
    log = args.out / "trials.jsonl"
    trials = [json.loads(line) for line in log.read_text().splitlines()] if log.exists() else []
    done = {(t["scene"], t["seed"], t["strategy"]) for t in trials}
    todo = [t for t in todo if (t[0].stem, t[1], t[2]) not in done]
    print(f"{len(todo)} trials to run ({len(done)} done), {args.jobs} jobs")
    with cf.ThreadPoolExecutor(max_workers=args.jobs) as pool, log.open("a") as out:
        futures = [pool.submit(run, args.solver.resolve(), scene, seed, strategy, args.time_limit)
                   for scene, seed, strategy in todo]
        for i, future in enumerate(cf.as_completed(futures), 1):
            t = future.result()
            trials.append(t)
            out.write(json.dumps(t) + "\n")
            out.flush()
            print(f"[{i}/{len(todo)}] {t['scene']} {t['strategy']}: "
                  + (f"solved in {t['first_solution_time']:.2f} s" if t["success"] else t["failure"]), flush=True)
    text = table(trials)
    (args.out / "comparison.md").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
