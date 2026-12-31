r"""Aggregate trials for the results browser (viewer/results.html).

  python3 runner/aggregate_results.py lazydash=results/trials.jsonl \
      [--out results/paper/results.json]
"""
from __future__ import annotations

import argparse
import json
import re
import statistics
from collections import defaultdict
from pathlib import Path

from compare_lazydash_paper import FAMILIES, OURS_PER_PAPER_STEP, family, paper_rows
from run_trials import ROOT

FORMAT = "lazydash.results/1"

# Metric -> summed keys, for the paper's runs (runner/data/paper_runs.csv) and for ours. A planner
# without some of the keys has no curve for that metric.
PAPER_KEYS = {
    "total": ["planning_time"], "task": ["task_time"], "motion": ["motion_time"],
    "conflict": ["conflict_resolution_time"], "htv": ["ht_vertices"], "hte": ["ht_hyperarcs"],
    "hmv": ["hm_vertices"], "hme": ["hm_hyperarcs"], "makespan": ["makespan"],
}
OUR_KEYS = {
    "total": ["planning_time"], "task": ["task_query_time", "task_conflict_time"], "motion": ["motion_query_time"],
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
    """[median, q1, q3, n] of the positive values, or None."""
    vals = [v for v in vals if v is not None and v > 0]
    if not vals:
        return None
    q = statistics.quantiles(vals, n=4) if len(vals) > 1 else [vals[0]] * 3
    return [rnd(statistics.median(vals)), rnd(q[0]), rnd(q[2]), len(vals)]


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
    """Family key -> rows."""
    out = defaultdict(list)
    with path.open(encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue
            r = json.loads(line)
            key = (r["family"], r["objects"]) if "family" in r else family(r["scene"])
            if key:
                out[key].append(r)
    return out


def slug(s: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", s.lower()).strip("-") or "series"


def aggregate(trials, out: Path, labels=None) -> None:
    """`trials`: label and file of each series. `labels`: family id -> label, in order; the paper's if not given."""
    series, points = [], defaultdict(dict)  # points[family][series id] -> [point]
    for label, path in trials:
        fams = load_trials(path)
        sid = slug(label)
        while any(s["id"] == sid for s in series):
            sid += "-2"
        series.append({"id": sid, "label": label, "source": path.as_posix(), "runs": sum(len(r) for r in fams.values())})
        for (fam, n), rows in fams.items():
            ok = [r for r in rows if r.get("success")]
            keys = DASH_KEYS if any(r.get("planner", "").endswith("mm-dash") for r in rows) else OUR_KEYS
            points[fam].setdefault(sid, []).append(point(n, rows, ok, keys, {"makespan": OURS_PER_PAPER_STEP}))

    labels = labels or dict(FAMILIES)
    wanted = set(points) or set(labels)
    paper = {"id": "paper", "label": "Lazy-DaSH (paper)", "source": "runner/data/paper_runs.csv",
             "reference": True, "runs": 0}
    for (fam, n), rows in paper_rows().items():
        if fam not in wanted:
            continue
        ok = [r for r in rows if r["success"] == "1"]
        points[fam].setdefault("paper", []).append(point(n, rows, ok, PAPER_KEYS))
        paper["runs"] += len(rows)

    order = {f: i for i, f in enumerate(labels)}
    families = []
    for fam in sorted(points, key=lambda f: (order.get(f, len(order)), f)):
        pts = {sid: sorted(ps, key=lambda p: p["objects"]) for sid, ps in points[fam].items()}
        families.append({"id": fam, "label": labels.get(fam, fam), "points": pts})
    doc = {"format": FORMAT, "paper_step": rnd(OURS_PER_PAPER_STEP), "series": [paper] + series, "families": families}
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", encoding="utf-8", newline="\n") as f:
        json.dump(doc, f, separators=(",", ":"))
        f.write("\n")
    print(f"wrote {out}: {len(families)} families, {len(series)} series + paper")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("trials", nargs="*", help="LABEL=PATH or PATH (JSONL)")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "paper" / "results.json")
    a = ap.parse_args()
    named = [arg.rpartition("=")[::2] if "=" in arg else ("", arg) for arg in a.trials]
    aggregate([(label or Path(path).stem, Path(path)) for label, path in named], a.out)


if __name__ == "__main__":
    main()
