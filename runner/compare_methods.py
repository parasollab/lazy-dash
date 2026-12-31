"""Compare Lazy-DaSH with its baselines DaSH and SMART: the same feasible scenes, seeds, time and memory
limits and clearance, one core per run, and the same check of every plan (check_plan.py). Runs only on Linux.

  python3 runner/compare_methods.py --cpus 0,2,4,6
  python3 runner/compare_methods.py --cpus 0,2,4,6 --methods lazydash,smart --families lab,ring --seeds 1-10
  python3 runner/compare_methods.py     # no runs, only the tables

A method goes up each family from the smallest scene, and leaves it after a size where its first three
seeds all fail. MM-DaSH returns a plan once that is proven optimal, so it has to do that in time, too. A
comparison that was stopped goes on where it was. For timings, give it cores that nothing else uses
(`lscpu -e`), and not more than the memory is enough for.

Writes to --out: <method>.jsonl with every run, comparison.md, results.json for viewer/results.html, and
the first plan for each scene for viewer/result.html, plans/<method>/<scene>.json.
"""
from __future__ import annotations

import argparse
import asyncio
import hashlib
import json
import statistics
from collections import Counter
from pathlib import Path

from aggregate_results import aggregate
from check_plan import problems
from run_trials import ROOT, STEPS_PER_SECOND, check_limits, parse_seeds, run_one

# Id: label, solver, its options. --margin keeps DaSH's bodies as far apart as the other two keep theirs.
# DaSH has a memory limit of its own; here --memory is the limit, as for the others.
DASH = ["--margin", "--query-memory", "1000"]
METHODS = {
    "lazydash": ("Lazy-DaSH", "lazydash_solve", []),
    "dash-greedy": ("Greedy-MM-DaSH", "dash_solve", ["--greedy", *DASH]),
    "dash-mm": ("MM-DaSH", "dash_solve", DASH),
    "smart": ("SMART", "smart_solve", []),
}

# Id: label, scene files, sizes, and whether objects can be in each other's way, which SMART's paper
# rules out (its Condition 3).
FAMILIES = {
    "sorting-2robots": ("Sorting: 2 robots", "sorting-2robots-{}objects", (2, 4, 6, 8, 10, 12, 14, 16), False),
    "sorting-4robots": ("Sorting: 4 robots", "sorting-4robots-{}objects*",
                        (4, 6, 8, 10, 12, 14, 16, 20, 24, 32, 40, 80), False),
    "sorting-9robots": ("Sorting: 9 robots", "sorting-9robots-{}objects",
                        (4, 8, 16, 20, 24, 32, 40, 60, 80, 120), False),
    "sorting-16robots": ("Sorting: 16 robots", "sorting-16robots-{}objects",
                         (4, 8, 12, 16, 20, 24, 32, 40, 60, 80, 120), False),
    "wall-5robots-1wall": ("Wall: 5 robots / 1 wall", "wall-5robots-1wall-{}objects*", (4, 6, 8, 10), False),
    "wall-5robots-3walls": ("Wall: 5 robots / 3 walls", "wall-5robots-3walls-{}objects*", (4, 6, 8, 10), False),
    "wall-2walls": ("Wall: 8 robots / 2 walls", "wall-2walls-{}objects", (4, 8, 12, 16, 20, 24, 32, 40), False),
    "wall-4walls": ("Wall: 8 robots / 4 walls", "wall-4walls-{}objects", (4, 8, 12, 16, 20, 24, 32, 40), False),
    "wall-6walls": ("Wall: 8 robots / 6 walls", "wall-6walls-{}objects", (4, 8, 12, 16, 20, 24, 32, 40), False),
    "shelf-wall-2robots": ("Shelf-wall: 2 robots / 2 shelves", "shelf-wall-2robots-{}objects",
                           (4, 8, 12, 16, 20, 24, 28, 32), True),
    "shelf-wall-4robots": ("Shelf-wall: 4 robots / 4 shelves", "shelf-wall-4robots-{}objects",
                           (4, 8, 12, 16, 20, 24, 28, 32), True),
    "stocking-2layers": ("Stocking: 2 robots / 2 layers", "stocking-2layers-{}objects",
                         (4, 8, 12, 16, 20, 24, 28), True),
    "stocking-3layers": ("Stocking: 2 robots / 3 layers", "stocking-3layers-{}objects", (3, 6, 9, 12, 15, 18), True),
    "lab": ("Lab inspection: 2 gantries (containers)", "lab-inspection-{}containers", (2, 4, 6, 8, 12, 16, 24, 32, 44), True),
    # Not in the paper.
    "ring": ("Ring: 6 robots", "ring-6-{}-s0", (6, 12, 18, 24), False),
    "ring-bays": ("Ring: 6 robots / walls", "ring-6-{}-bays-s0", (6, 12, 18, 24), False),
    "ring-stack2": ("Ring: 6 robots / towers of 2", "ring-6-{}-stack2-s0", (2, 4, 6, 12, 24), True),
    "ring-stack3": ("Ring: 6 robots / towers of 3", "ring-6-{}-stack3-s0", (3, 6, 9, 18), True),
    "packing": ("Packing: 2 robots", "packing-{}-s0", (2, 4, 6, 8), True),
    "depalletize": ("Depalletize: 3 robots", "depalletize-{}-s0", (3, 6, 9, 12), True),
    "assembly": ("Assembly: 4 robots (stacks of 3)", "assembly-{}-s0", (1, 2, 3), True),
}


def suits(method: str, family: str) -> bool:
    """SMART refuses Lab inspection: it has no way to say that an object has to come back to where it is."""
    return (method, family) != ("smart", "lab")


def scene_file(family: str, size: int) -> Path:
    name = FAMILIES[family][1].format(size) + ".json"
    found = [p for folder in ("paper", "extra") for p in (ROOT / "resources" / "scenes" / folder).rglob(name)]
    if len(found) != 1:
        raise SystemExit(f"{len(found)} files {name} in resources/scenes/paper and extra")
    return found[0]


def solve(command: list, scene: Path, seed: int, time_limit: float, memory: float, cpu: str, plan: Path) -> dict:
    """One run, with its plan checked. The plan stays if there is none for the scene yet."""
    new = plan.with_name(f"{plan.name}.{seed}")
    run = run_one([*command, "--stride", "4", "--out", new], scene, seed, time_limit, cpu, memory)
    if run["success"] and run["planning_time"] > time_limit:  # the solvers do not look at the clock all the time
        unproven = run.get("planner") == "mm-dash" and run["first_solution_time"] <= time_limit
        run |= {"success": False, "failure": "time limit" + ": plan not proven optimal" * unproven}
    if run["success"]:
        try:
            wrong = problems(json.loads(scene.read_text()), json.loads(new.read_text()))
        except (OSError, ValueError, LookupError) as e:  # no plan, or not a whole one
            wrong = [repr(e)]
        if wrong:
            run |= {"success": False, "failure": "wrong plan: " + "; ".join(wrong)}
    if run["success"] and not plan.exists():
        new.rename(plan)
    new.unlink(missing_ok=True)
    return run


async def compare(solvers: dict, scenes: dict, seeds: list, time_limit: float, memory: float, cpus: list,
                  folder: Path, runs: dict) -> None:
    """`solvers`: method -> its command and build. `scenes`: family -> size -> file. Adds to `runs`."""
    free = asyncio.Queue()
    for cpu in cpus:
        free.put_nowait(cpu)

    async def trial(method, family, size, seed) -> bool:
        (command, build), scene = solvers[method], scenes[family][size]
        run = next((r for r in runs[method] if (r["scene"], r["seed"]) == (scene.stem, seed)), None)
        if run is None:
            cpu = await free.get()
            try:
                run = await asyncio.to_thread(solve, command, scene, seed, time_limit, memory, cpu,
                                              folder / "plans" / method / f"{scene.stem}.json")
            finally:
                free.put_nowait(cpu)
            run |= {"family": family, "objects": size, "memory_limit": memory, "build": build}
            runs[method].append(run)
            with (folder / f"{method}.jsonl").open("a") as f:
                f.write(json.dumps(run) + "\n")
            print(f"{METHODS[method][0]:15} {scene.stem} seed {seed}: "
                  f"{'solved' if run['success'] else run['failure']} in {run['wall']:.1f} s", flush=True)
        return run["success"]

    async def climb(method, family):
        for size in scenes[family]:
            if not any(await asyncio.gather(*(trial(method, family, size, seed) for seed in seeds[:3]))):
                return
            await asyncio.gather(*(trial(method, family, size, seed) for seed in seeds[3:]))

    await asyncio.gather(*(climb(m, f) for f in scenes for m in solvers if suits(m, f)))


def report(runs: dict) -> str:
    """Markdown: the largest scene that each method solves, and the numbers for every scene."""
    methods = [m for m in METHODS if runs.get(m)]
    of = {}  # (method, family, size) -> runs
    for m in methods:
        for r in runs[m]:
            of.setdefault((m, r["family"], r["objects"]), []).append(r)
    families = [f for f in FAMILIES if any(key[1] == f for key in of)]

    def table(head, rows):
        return ["| " + " | ".join(map(str, row)) + " |" for row in (head, ["---"] * len(head), *rows)] + [""]

    def solved(m, f, size):
        rs = of.get((m, f, size))
        return f"{sum(r['success'] for r in rs)}/{len(rs)}" if rs else "-"

    def median(m, f, size, value):
        values = [value(r) for r in of.get((m, f, size), ()) if r["success"]]
        middle = statistics.median(values) if values else 0
        return f"{middle:.3g}" if 0 < middle < 1000 else f"{middle:.0f}" if values else "-"

    def largest(m, f):
        tried = {size: of[m, f, size] for size in FAMILIES[f][2] if (m, f, size) in of}
        solved = [size for size, rs in tried.items() if 2 * sum(r["success"] for r in rs) >= len(rs)]
        return max(solved, default="none") if tried else "not run"

    labels = [METHODS[m][0] for m in methods]
    text = ["Objects in the largest scene of which a method solves at least half of the runs:", ""]
    text += table(["Scenario", *labels, "Largest scene"],
                  [[FAMILIES[f][0] + " \\*" * FAMILIES[f][3], *(largest(m, f) for m in methods), FAMILIES[f][2][-1]]
                   for f in families])
    text += ["\\* Objects can be in each other's way, which SMART's paper rules out (its Condition 3).", ""]
    text += ["Solved runs, and medians over them of the planning time (s) and of the length of the plan (s):", ""]
    text += table(["Scenario", "Objects", *(f"{what}: {x}" for what in ("Solved", "Time", "Length") for x in labels)],
                  [[FAMILIES[f][0], size, *(solved(m, f, size) for m in methods),
                    *(median(m, f, size, lambda r: r["planning_time"]) for m in methods),
                    *(median(m, f, size, lambda r: r["makespan"] / STEPS_PER_SECOND) for m in methods)]
                   for f in families for size in FAMILIES[f][2] if any((m, f, size) in of for m in methods)])
    everything = [r for m in methods for r in runs[m]]
    disturbed = sum(r["cpu"] < 0.9 * r["wall"] for r in everything if r["wall"] > 1)
    limits = "{time_limit:g} s and {memory_limit:g} GB".format(**everything[0])
    text += [f"{len(everything)} runs of at most {limits}. {disturbed} of them did not have their core to themselves, "
             "which makes them slower. Runs without a solution:", ""]
    for m in methods:
        why = Counter(r["failure"].split(":")[0] for r in runs[m] if not r["success"])
        text += [f"- {METHODS[m][0]}: " + (", ".join(f"{n} {reason}" for reason, n in why.most_common()) or "none")]
    return "\n".join(text) + "\n"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cpus", type=lambda s: s.split(","), default=[], help="one run at a time on each, e.g. 0,2,4,6")
    ap.add_argument("--methods", type=lambda s: s.split(","), default=list(METHODS), help=", ".join(METHODS))
    ap.add_argument("--families", type=lambda s: s.split(","), default=list(FAMILIES), help=", ".join(FAMILIES))
    ap.add_argument("--seeds", type=parse_seeds, default=parse_seeds("1-3"), help="default 1-3")
    ap.add_argument("--time-limit", type=float, default=300.0, help="s per run (300)")
    ap.add_argument("--memory", type=float, default=8.0, help="GB per run (8)")
    ap.add_argument("--build", type=Path, nargs="+", default=[ROOT / "build"], help="folders with the solvers (build)")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "compare", help="default results/compare")
    a = ap.parse_args()
    for unknown in (*(set(a.methods) - set(METHODS)), *(set(a.families) - set(FAMILIES))):
        ap.error(f"no method or family {unknown}")
    files = {m: a.out / f"{m}.jsonl" for m in METHODS}
    runs = {m: [json.loads(line) for line in f.open()] if f.exists() else [] for m, f in files.items()}
    if a.cpus:
        if any((r["time_limit"], r["memory_limit"]) != (a.time_limit, a.memory) for rs in runs.values() for r in rs):
            ap.error(f"{a.out} has runs with other limits: choose another --out")
        check_limits(a.cpus, a.memory)
        solvers = {}
        for m in a.methods:
            _, name, options = METHODS[m]
            path = next((folder / name for folder in a.build if (folder / name).exists()), None)
            if not path:
                ap.error(f"no {name}: name its folder with --build, or leave {m} out of --methods")
            build = hashlib.sha256(path.read_bytes()).hexdigest()[:12]
            if any(r["build"] != build for r in runs[m]):
                ap.error(f"{files[m]} has runs of another build of {name}: move it away, or choose another --out")
            solvers[m] = [path.resolve(), *options], build
            (a.out / "plans" / m).mkdir(parents=True, exist_ok=True)
        scenes = {f: {size: scene_file(f, size) for size in FAMILIES[f][2]} for f in a.families}
        asyncio.run(compare(solvers, scenes, a.seeds, a.time_limit, a.memory, a.cpus, a.out, runs))
    if not any(runs.values()):
        ap.error(f"no runs in {a.out} yet: give --cpus")
    (a.out / "comparison.md").write_text(report(runs), encoding="utf-8")
    aggregate([(METHODS[m][0], files[m]) for m in METHODS if runs[m]], a.out / "results.json",
              {f: label for f, (label, *_) in FAMILIES.items()})
    print(f"wrote {a.out / 'comparison.md'}")


if __name__ == "__main__":
    main()
