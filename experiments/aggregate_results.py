"""Turn runs into the data of the plots in interface/viewer/results.html. run_eval.sh and
compare_methods.py do so themselves.

  python3 experiments/aggregate_results.py lazydash=results/trials.jsonl --out results/mine/results.json

Takes the scenes of the benchmarks (families.py), and scenes generated with the same names.
"""
from __future__ import annotations

import argparse
import json
import re
from collections import defaultdict
from pathlib import Path

from compare_lazydash_paper import OURS_PER_PAPER_STEP, mean_interval, paper_rows
from families import FAMILIES, family_of
from run_trials import ROOT, read_runs

FORMAT = "lazydash.results/3"  # as in results.js

# Metric -> summed keys, for the paper's runs (experiments/data/paper_runs.csv) and for ours. A planner
# without some of the keys has no curve for that metric.
PAPER_KEYS = {
    "total": ["planning_time"], "task": ["task_time"], "motion": ["motion_time"],
    "conflict": ["conflict_resolution_time"], "htv": ["ht_vertices"], "hte": ["ht_hyperarcs"],
    "hmv": ["hm_vertices"], "hme": ["hm_hyperarcs"], "makespan": ["makespan"],
}
OUR_KEYS = {
    "total": ["planning_time"], "task": ["task_construction_time", "task_query_time"],
    "motion": ["motion_construction_time", "motion_query_time"], "task_conflict": ["task_conflict_time"],
    "conflict": ["conflict_resolution_time"], "htv": ["ht_vertices"], "hte": ["ht_hyperarcs"],
    "hmv": ["hm_vertices"], "hme": ["hm_hyperarcs"], "makespan": ["makespan"],
}
# DaSH plans every motion first, and then tasks and motions in one search.
DASH_KEYS = {**OUR_KEYS, "task": ["query_time"], "motion": ["construction_time", "expansion_time"]}


def total(row, keys):
    vals = [row.get(k) for k in keys]
    if any(v in (None, "") for v in vals):
        return None
    return sum(float(v) for v in vals)


def summary(vals):
    """[mean, low, high, n]: mean_interval() of the n runs that have this value, or None."""
    vals = [v for v in vals if v is not None]
    return [*(x and rnd(x) for x in mean_interval(vals)), len(vals)] if vals else None


def rnd(x):
    return float(f"{x:.5g}")


def point(objects, rows, ok, keys, scale=None):
    p = {"objects": objects, "runs": len(rows), "solved": len(ok), "success": rnd(len(ok) / len(rows))}
    for metric, ks in keys.items():
        vals = [total(r, ks) for r in ok]
        if scale and metric in scale:
            vals = [v / scale[metric] if v is not None else None for v in vals]
        s = summary(vals)
        if s:
            p[metric] = s
    return p


def load_trials(path: Path):
    """(family, objects) -> runs."""
    out, older = defaultdict(list), 0
    for r in read_runs(path):
        if "motion_query_time" in r and "scene_check_time" not in r:  # has collision checks in the motion query
            r = {k: v for k, v in r.items() if k == "planning_time" or not k.endswith("_time")}
            older += 1
        key = (r["family"], r["objects"]) if "family" in r else family_of(r["scene"])
        if key:
            out[key].append(r)
    if older:
        print(f"{path}: {older} runs are from an older lazydash_solve, whose stages differ: no curves by stage for them")
    return out


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-") or "series"


def aggregate(trials, out: Path) -> None:
    """`trials`: label and file of each series."""
    series, points = [], defaultdict(dict)  # points[family][series id] -> [point]
    for label, path in trials:
        fams = load_trials(path)
        if not fams:
            print(f"{path} has no scenes of the benchmarks: see its table with experiments/summarize.py")
        sid = slug(label)
        while any(s["id"] == sid for s in series):
            sid += "-2"
        runs = sum(len(r) for r in fams.values())
        series.append({"id": sid, "label": label, "source": path.as_posix(), "runs": runs})
        for (fam, n), rows in fams.items():
            ok = [r for r in rows if r.get("success")]
            keys = DASH_KEYS if any(r.get("planner", "").endswith("mm-dash") for r in rows) else OUR_KEYS
            points[fam].setdefault(sid, []).append(point(n, rows, ok, keys, {"makespan": OURS_PER_PAPER_STEP}))

    wanted = set(points) or set(FAMILIES)
    paper = {"id": "paper", "label": "Lazy-DaSH (paper)", "source": "experiments/data/paper_runs.csv",
             "reference": True, "runs": 0}
    for (fam, n), rows in paper_rows().items():
        if fam not in wanted:
            continue
        ok = [r for r in rows if r["success"] == "1"]
        points[fam].setdefault("paper", []).append(point(n, rows, ok, PAPER_KEYS))
        paper["runs"] += len(rows)

    families = []
    for fam in sorted(points, key=list(FAMILIES).index):
        pts = {sid: sorted(ps, key=lambda p: p["objects"]) for sid, ps in points[fam].items()}
        families.append({"id": fam, "label": FAMILIES[fam][0], "points": pts})
    doc = {"format": FORMAT, "paper_step": rnd(OURS_PER_PAPER_STEP), "series": [paper] + series, "families": families}
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", encoding="utf-8", newline="\n") as f:
        json.dump(doc, f, separators=(",", ":"))
        f.write("\n")
    print(f"wrote {out}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trials", nargs="*", metavar="[LABEL=]FILE", help="files of run_trials.py, a curve for each")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "paper" / "results.json",
                    help="(results/paper/results.json)")
    a = ap.parse_args()
    named = [arg.rpartition("=")[::2] if "=" in arg else ("", arg) for arg in a.trials]
    aggregate([(label or Path(path).stem, Path(path)) for label, path in named], a.out)


if __name__ == "__main__":
    main()
