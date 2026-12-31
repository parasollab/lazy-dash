"""A table of the runs in a file of run_trials.py: one line per scene.

  python3 experiments/summarize.py results/extra/trials.jsonl
"""
from __future__ import annotations

import argparse
import re
import statistics
from collections import defaultdict
from pathlib import Path

from run_trials import STEPS_PER_SECOND, read_runs


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trials", type=Path)
    a = ap.parse_args()
    rows = defaultdict(list)
    for r in read_runs(a.trials):
        rows[r["scene"]].append(r)
    print("| scene | solved | planning s (median / max) | makespan s | task constraints |")
    print("|---|---|---|---|---|")
    total = solved = 0
    for scene in sorted(rows, key=lambda name: [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", name)]):
        rs = rows[scene]
        ok = [r for r in rs if r.get("success")]
        total, solved = total + len(rs), solved + len(ok)
        if ok:
            t = [r["planning_time"] for r in ok]
            constraints = [r["task_constraints"] for r in ok if "task_constraints" in r]  # SMART has none
            cells = [f"{statistics.median(t):.1f} / {max(t):.1f}",
                     f"{statistics.median(r['makespan'] for r in ok) / STEPS_PER_SECOND:.0f}",
                     f"{statistics.median(constraints):.0f}" if constraints else "-"]
        else:
            cells = ["-", "-", "-"]
        print(f"| {scene} | {len(ok)}/{len(rs)} | " + " | ".join(cells) + " |")
    print(f"\nSolved {solved} of {total}.")


if __name__ == "__main__":
    main()
