"""Compare lazydash_solve trials with the Lazy-DaSH paper's runs (comparison.md and comparison.csv).

  python3 experiments/compare_lazydash_paper.py results/paper/trials.jsonl --out results/paper
"""
from __future__ import annotations

import argparse
import csv
import math
import statistics
from collections import defaultdict
from pathlib import Path

from families import FAMILIES, family_of
from run_trials import ROOT, STEPS_PER_SECOND, read_runs

PAPER_RUNS = ROOT / "experiments" / "data" / "paper_runs.csv"
OURS_PER_PAPER_STEP = STEPS_PER_SECOND * math.pi / 100  # ours at 1 rad/s; the paper's runs: 100/pi steps/rad


def mean_interval(values):
    """[mean, low, high]: the mean of these runs and its 95% confidence interval, which takes three runs or more.
    It reaches from mean / c to mean * c. For many runs that is close to mean +- 1.96 standard errors, as in the
    paper's Fig. 8; for a few, unlike there, one slow run cannot push it below zero."""
    values = [v for v in values if v is not None]
    if not values:
        return None
    mean, n = statistics.mean(values), len(values) - 1
    if n < 2 or mean <= 0:
        return [mean, None, None]
    t = 1.96 + 2.372 / n + 2.823 / n**2 + 2.556 / n**3 + 2.104 / n**4  # Student's t, to 0.1%
    c = math.exp(t * math.sqrt(math.log(1 + statistics.variance(values) / len(values) / mean**2)))
    return [mean, mean / c, mean * c]


def paper_rows():
    """The paper's runs, (family, objects) -> rows."""
    groups = defaultdict(list)
    with PAPER_RUNS.open(newline="") as f:
        for r in csv.DictReader(f):
            groups[(r["family"], int(r["objects"]))].append(r)
    return groups


def load_paper():
    """(family, objects) -> summary, with mean_interval() of the solved runs."""
    out = {}
    for key, rows in paper_rows().items():
        ok = [r for r in rows if r["success"] == "1"]
        num = lambda k: [float(r[k]) for r in ok if r[k]]
        out[key] = {"runs": len(rows), "success": len(ok) / len(rows), "time": mean_interval(num("planning_time")),
                    "makespan": mean_interval(num("makespan")), "ht": mean_interval(num("ht_vertices"))}
    return out


def load_ours(path: Path):
    """As load_paper(); makespan in the paper's timesteps."""
    groups = defaultdict(list)
    for r in read_runs(path):
        key = family_of(r["scene"])
        if key:
            groups[key].append(r)
    out = {}
    for key, rows in groups.items():
        ok = [r for r in rows if r.get("success")]
        out[key] = {
            "runs": len(rows),
            "success": len(ok) / len(rows),
            "time": mean_interval(r.get("planning_time") for r in ok),
            "makespan": mean_interval(r["makespan"] / OURS_PER_PAPER_STEP for r in ok if r.get("makespan")),
            "ht": mean_interval(r.get("ht_vertices") for r in ok),
        }
    return out


def fmt(x, digits=1):
    if isinstance(x, list):  # of mean_interval()
        x = x[0]
    if x is None:
        return "-"
    if isinstance(x, float) and x <= 1.0 and digits == 0:
        return f"{100 * x:.0f}%"
    return f"{x:.{digits}f}" if isinstance(x, float) else str(x)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trials", type=Path)
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "comparison")
    args = ap.parse_args()
    paper, ours = load_paper(), load_ours(args.trials)
    keys = sorted(ours, key=lambda k: (list(FAMILIES).index(k[0]), k[1]))
    args.out.mkdir(parents=True, exist_ok=True)
    header = ["scenario", "objects", "runs", "success", "paper success", "time s", "paper time s",
              "makespan", "paper makespan", "makespan / paper", "H_T V", "paper H_T V"]
    rows, ratios = [], []
    for k in keys:
        o, b = ours[k], paper.get(k, {})
        ratio = o["makespan"][0] / b["makespan"][0] if o["makespan"] and b.get("makespan") else None
        if ratio:
            ratios.append(ratio)
        rows.append([k[0], k[1], o["runs"], fmt(o["success"], 0), fmt(b.get("success"), 0),
                     fmt(o["time"]), fmt(b.get("time")), fmt(o["makespan"], 0), fmt(b.get("makespan"), 0),
                     fmt(ratio, 2), fmt(o["ht"], 0), fmt(b.get("ht"), 0)])
    with (args.out / "comparison.csv").open("w", newline="") as f:
        csv.writer(f).writerows([header] + rows)
    md = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    md += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    md += ["", "Times, makespans and sizes of H_T are means over the solved runs."]
    if ratios:
        md += [f"Makespan / paper (paper timesteps): median {statistics.median(ratios):.2f} over {len(ratios)} scenes "
               f"(min {min(ratios):.2f}, max {max(ratios):.2f})."]
    (args.out / "comparison.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
