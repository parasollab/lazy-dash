"""Compare dash_solve trials with the DaSH paper (comparison.md and comparison.csv): with its
Table I and, for Shelving, with the search times read off Fig. 13b.

  python3 runner/compare_dash_paper.py results/dash/*.jsonl --out results/dash
  python3 runner/compare_dash_paper.py results/dash/*.jsonl --figure comparison.png   # needs matplotlib

Mean and standard deviation over the solved instances of a row. Construction is the time until
the representation contains a solution, search is task planning and conflict resolution (for
MM-DaSH until the plan is proven optimal for the representation). The paper does not say where
it counts the growth of the representation in between, so that has a column of its own. Costs
compare only if dash_solve ran with --paper-durations.
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import statistics
from collections import defaultdict
from pathlib import Path

from compare_paper import OURS_PER_PAPER_STEP

ROOT = Path(__file__).resolve().parents[1]
PAPER = ROOT / "runner" / "data" / "dash_paper.csv"
METHODS = {"mm-dash": "MM-DaSH", "greedy-mm-dash": "Greedy-MM-DaSH"}
VALUES = ("construction", "expansion", "search", "cost")  # the paper has all but the expansion


def load(paths: list[Path]) -> dict:
    """(method, scenario, objects) -> trials."""
    rows = defaultdict(list)
    for path in paths:
        for line in path.read_text().splitlines():
            r = json.loads(line)
            m = re.fullmatch(r"(.+)-(\d+)objects-s\d+", r["scene"])
            if m and r.get("planner") in METHODS:
                rows[r["planner"], m[1], int(m[2])].append(r)
    return rows


def summary(trials: list[dict]) -> dict:
    ok = [t for t in trials if t.get("success")]
    values = {
        "construction": [t["construction_time"] for t in ok],
        "expansion": [t["expansion_time"] for t in ok],
        "search": [t["query_time"] + t["conflict_resolution_time"] for t in ok],
        "cost": [t["makespan"] / OURS_PER_PAPER_STEP for t in ok],
    }
    out = {"solved": f"{len(ok)}/{len(trials)}"}
    for k, v in values.items():
        out[k] = statistics.mean(v) if v else None
        out[k + "_std"] = statistics.stdev(v) if len(v) > 1 else 0.0
    return out


def cell(row: dict | None, key: str) -> str:
    if not row or row.get(key) in (None, ""):
        return "-"
    digits = 0 if key == "cost" else 2
    return f"{float(row[key]):.{digits}f} ± {float(row[key + '_std']):.{digits}f}"


def draw(records: list[dict], path: Path) -> None:
    """Our means next to those of Table I: a column per scenario, a row per value."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    ink, faint, grid = "#191919", "#666666", "#e7e7e7"
    greedy, optimal = ("greedy-mm-dash", "#257de0"), ("mm-dash", "#f47230")
    columns = [(f"sorting-{r}robots-{kind}", f"{r} robots, {label}")
               for r in (2, 4) for kind, label in (("cross", "Cross"), ("rand", "Random"))]
    # Both methods search the same representation, so its construction is drawn once.
    rows = [("construction", "Construction (s)", [("greedy-mm-dash", faint)]),
            ("search", "Search (s)", [greedy, optimal]), ("cost", "Cost (steps)", [greedy, optimal])]
    plt.rcParams.update({"font.family": "sans-serif", "font.size": 9, "text.color": ink,
                         "axes.labelcolor": ink, "xtick.color": faint, "ytick.color": faint})
    fig, axes = plt.subplots(3, 4, figsize=(10, 7), sharex="col", sharey="row")
    for i, (value, label, methods) in enumerate(rows):
        for j, (scenario, title) in enumerate(columns):
            ax = axes[i][j]
            for method, color in methods:
                points = sorted((r for r in records if r["method"] == method and r["scenario"] == scenario
                                 and r[value] is not None and r.get("paper_" + value)), key=lambda r: r["objects"])
                x = [r["objects"] for r in points]
                for source, fill, style in (("paper_", "white", (0, (4, 2))), ("", color, "-")):
                    y = [float(r[source + value]) for r in points]
                    if value == "cost":
                        ax.errorbar(x, y, [float(r[f"{source}{value}_std"]) for r in points], fmt="none",
                                    ecolor=color, elinewidth=0.8, alpha=0.5)
                    ax.plot(x, y, color=color, linestyle=style, linewidth=1.5 if fill == color else 1.0,
                            marker="o", markersize=6, markerfacecolor=fill, markeredgecolor=color, markeredgewidth=1.2)
            if value == "cost":
                ax.yaxis.set_major_formatter(lambda v, _: f"{v:,.0f}")
                ax.set_xlabel("objects")
            else:
                ax.set_yscale("log")
            if i == 0:
                ax.set_title(title, fontsize=10)
            if j == 0:
                ax.set_ylabel(label)
            ax.set_xticks(sorted({r["objects"] for r in records if r["scenario"] == scenario}))
            ax.grid(True, axis="y", color=grid, linewidth=0.8)
            ax.set_axisbelow(True)
            ax.minorticks_off()
            ax.tick_params(length=0)
            for side, spine in ax.spines.items():
                spine.set_visible(side == "bottom")
                spine.set_color(grid)
    axes[2][0].set_ylim(bottom=0)  # last: it ends the scaling to the data of the whole row
    marker = {"color": faint, "marker": "o", "markersize": 6, "markeredgewidth": 1.2}
    fig.legend(handles=[
        Line2D([], [], linewidth=1.5, label="this implementation", **marker),
        Line2D([], [], linewidth=1.0, linestyle=(0, (4, 2)), markerfacecolor="white", label="paper, Table I", **marker),
        Line2D([], [], color=greedy[1], linewidth=4, label="Greedy-MM-DaSH"),
        Line2D([], [], color=optimal[1], linewidth=4, label="MM-DaSH")],
        loc="upper center", ncol=4, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=200, facecolor="white")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trials", type=Path, nargs="+")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "dash")
    ap.add_argument("--figure", type=Path, help="draw the comparison into this image file")
    args = ap.parse_args()
    with PAPER.open(newline="") as f:
        paper = {(r["method"], r["scenario"], int(r["objects"])): r for r in csv.DictReader(f)}

    rows = load(args.trials)

    header = ["method", "scenario", "objects", "solved"]
    for k in VALUES:
        unit = "steps" if k == "cost" else "s"
        header += [f"{k} ({unit})"] + ["paper"] * (k != "expansion")
    header += ["cost / paper"]
    table, records = [], []
    for key, trials in sorted(rows.items()):
        ours, theirs = summary(trials), paper.get(key)
        ratio = ours["cost"] / float(theirs["cost"]) if theirs and theirs["cost"] and ours["cost"] else None
        line = [METHODS[key[0]], key[1], str(key[2]), ours["solved"]]
        for k in VALUES:
            line += [cell(ours, k)] + [cell(theirs, k)] * (k != "expansion")
        table.append(line + [f"{ratio:.2f}" if ratio else "-"])
        records.append({"method": key[0], "scenario": key[1], "objects": key[2], **ours,
                        **{"paper_" + k: theirs[k] for k in theirs or {} if k not in ("method", "scenario", "objects")}})

    args.out.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(k for r in records for k in r))
    with (args.out / "comparison.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fields)
        writer.writeheader()
        writer.writerows(records)
    lines = ["| " + " | ".join(r) + " |" for r in [header, ["---"] * len(header), *table]]
    other = sum(not t.get("paper_durations") for trials in rows.values() for t in trials)
    if other:
        lines += ["", f"{other} trials ran without --paper-durations: their costs do not count how far blocks move."]
    (args.out / "comparison.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    if args.figure:
        draw(records, args.figure)


if __name__ == "__main__":
    main()
