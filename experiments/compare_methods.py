"""Compare Lazy-DaSH with its baselines DaSH and SMART: the same feasible scenes, seeds, time and memory
limits and clearance, one core per run, and the same check of every plan (check_plan.py). Runs only on Linux.

  python3 experiments/compare_methods.py                       # everything: 40 hours, divided by the runs at a time
  python3 experiments/compare_methods.py --methods lazydash,dash-greedy --families lab,ring --seeds 1-10
  python3 experiments/compare_methods.py --smallest --seeds 1  # the smallest scene of each family: 2.5 hours
  python3 experiments/compare_methods.py --time-limit 900 --memory 16 --earlier results/compare --out results/long
  python3 experiments/compare_methods.py --tables              # no runs, only the tables

A method goes up each family from the smallest scene, and leaves it after a size where its first three
seeds all fail. MM-DaSH returns a plan once that is proven optimal, so it has to do that in time, too. A
comparison that was stopped goes on where it was. For timings, nothing else should use the CPUs.

A run starts when there is room for as much memory as similar runs took, in this comparison or an --earlier one.
Without such runs, it waits until there is room for all of --memory, its limit. So does a run that took so much
more that the computer's memory ran low: it is stopped, and starts again.

Writes to --out: <method>.jsonl with every run, comparison.md, results.json for interface/viewer/results.html,
and the first plan for each scene for interface/viewer/result.html, plans/<method>/<scene>.json.
"""
from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import os
import signal
import statistics
from collections import Counter
from pathlib import Path

from aggregate_results import aggregate
from check_plan import problems
from families import FAMILIES, scene_file
from run_trials import (ROOT, STEPS_PER_SECOND, PeakMemory, build_id, check_limits, free_memory, outcome, parse_seeds,
                        read_runs, run_one, stop_at_ctrl_c)

# Id: label, solver, its options. --margin keeps DaSH's bodies as far apart as the other two keep theirs.
# DaSH has a memory limit of its own; here --memory is the limit, as for the others.
DASH = ["--margin", "--query-memory", "1000"]
METHODS = {
    "lazydash": ("Lazy-DaSH", "lazydash_solve", []),
    "dash-greedy": ("Greedy-MM-DaSH", "dash_solve", ["--greedy", *DASH]),
    "dash-mm": ("MM-DaSH", "dash_solve", DASH),
    "smart": ("SMART", "smart_solve", []),
}
LOW_MEMORY = 3.0  # GB: with less than this available, the computer could soon end programs, also those of others


def suits(method: str, family: str) -> bool:
    """SMART refuses the lab scenes: it has no way to say that a lid has to come back to where it is."""
    return method != "smart" or not family.startswith("lab")


def fast_cpus(most: int | None) -> list[str]:
    """A CPU of every core, the fastest first. Leaves out slow cores next to fast ones, on which times would differ."""
    def read(cpu: int, file: str, otherwise) -> str:
        path = Path(f"/sys/devices/system/cpu/cpu{cpu}/{file}")
        return path.read_text().strip() if path.exists() else str(otherwise)
    cores = {}
    for cpu in sorted(os.sched_getaffinity(0)):
        cores.setdefault(read(cpu, "topology/thread_siblings_list", cpu), cpu)
    speed = {cpu: int(read(cpu, "cpufreq/cpuinfo_max_freq", 0)) for cpu in cores.values()}
    fast = [cpu for cpu in sorted(speed, key=lambda cpu: -speed[cpu]) if speed[cpu] >= 0.85 * max(speed.values())]
    return [str(cpu) for cpu in fast[:most]]


class Room:
    """The CPUs and the memory (GB) that are free. A run waits until there is enough of both for it. First come the
    seeds that decide whether a method goes on to the next size, and of these, the runs that take the most memory.
    What a run takes beyond what was set aside for it is not free either."""

    def __init__(self, cpus: list, memory: float):
        self.cpus, self.memory, self.waiting = list(cpus), memory, []
        self.running: dict[PeakMemory, float] = {}  # with what was set aside for each
        self.beyond = 0.0

    async def take(self, memory: float, decides: bool) -> str:
        turn = asyncio.get_running_loop().create_future()
        self.waiting.append((not decides, -memory, turn))
        self.serve()
        return await turn

    def give(self, cpu: str, memory: float) -> None:
        self.cpus.append(cpu)
        self.memory += memory
        self.serve()

    def serve(self) -> None:
        for run in sorted(self.waiting, key=lambda run: run[:2]):
            _, memory, turn = run
            if self.cpus and -memory <= self.memory - self.beyond:
                self.waiting.remove(run)
                self.memory += memory
                turn.set_result(self.cpus.pop(0))

    async def watch(self) -> None:
        """When the computer's memory runs low, stops the run that is the furthest beyond what was set aside for it."""
        while True:
            await asyncio.sleep(1)
            for run in [run for run in list(self.running) if run.ended.is_set()]:
                del self.running[run]
            over = {run: run.peak - memory for run, memory in list(self.running.items())}
            self.beyond = sum(more for more in over.values() if more > 0)
            if self.beyond and free_memory() < LOW_MEMORY:
                with contextlib.suppress(ProcessLookupError):  # it has just ended by itself
                    os.kill(max(over, key=over.get).pid, signal.SIGKILL)
                await asyncio.sleep(3)  # until its memory is free
            self.serve()


def alike(family: str, runs: list) -> list:
    """The runs in this family; if there are none, those of the same scenario, such as with another number of robots."""
    return ([r for r in runs if r["family"] == family]
            or [r for r in runs if r["family"].split("-")[0] == family.split("-")[0]])


def share(size: int, time_limit: float, memory: float, known: list) -> float:
    """The memory (GB) to set aside for a run with `size` objects, by what the `known` runs of the same method in
    scenes like this one took: those with the same size, or else the next one. Memory grows with time, so where these
    were not solved, or are smaller, it is what they would have taken in the whole time limit."""
    sizes = {r["objects"] for r in known}
    like = min((n for n in sizes if n >= size), default=max(sizes, default=0))
    took = [r["memory"] * (1 if r["success"] and like >= size else max(1, time_limit / r["wall"]))
            for r in known if r["objects"] == like]
    return min(memory, 1.3 * max(took) + 0.3) if took else memory


def solve(command: list, scene: Path, seed: int, time_limit: float, memory: float, cpu: str, plan: Path,
          started) -> dict:
    """One run, with its plan checked. The plan stays if there is none for the scene yet."""
    new = plan.with_name(f"{plan.name}.{seed}")
    run = run_one([*command, "--stride", "4", "--out", new], scene, seed, time_limit, cpu, memory, started)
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


async def compare(solvers: dict, scenes: dict, seeds: list, time_limit: float, memory: float, room: Room,
                  folder: Path, runs: dict, earlier: dict) -> None:
    """`solvers`: method -> its command and build. `scenes`: family -> size -> file. Adds to `runs`. `earlier`: runs of
    another comparison, which tell how much memory these will take."""
    async def trial(method, family, size, seed) -> bool:
        (command, build), scene = solvers[method], scenes[family][size]
        run = next((r for r in runs[method] if (r["scene"], r["seed"]) == (scene.stem, seed)), None)
        if run is None:
            part = share(size, time_limit, memory, alike(family, runs[method] + earlier[method]))
            for again in True, False:
                cpu = await room.take(part, seed in seeds[:3])
                try:
                    run = await asyncio.to_thread(solve, command, scene, seed, time_limit, memory, cpu,
                                                  folder / "plans" / method / f"{scene.stem}.json",
                                                  lambda process: room.running.__setitem__(process, part))
                finally:
                    room.give(cpu, part)
                if run["failure"] != "killed" or not again:
                    break
                print(f"{METHODS[method][0]:15} {scene.stem} seed {seed}: stopped after {run['wall']:.0f} s with "
                      f"{run['memory']:.1f} GB, as memory ran low. Again when {memory:g} GB are free", flush=True)
                part = memory
            run |= {"family": family, "objects": size, "memory_limit": memory, "build": build}
            runs[method].append(run)
            with (folder / f"{method}.jsonl").open("a") as f:
                f.write(json.dumps(run) + "\n")
            print(f"{METHODS[method][0]:15} {scene.stem} seed {seed}: {outcome(run)}", flush=True)
        return run["success"]

    async def climb(method, family):
        more = []
        for size in scenes[family]:
            if not any(await asyncio.gather(*(trial(method, family, size, seed) for seed in seeds[:3]))):
                break
            more += [asyncio.create_task(trial(method, family, size, seed)) for seed in seeds[3:]]
        await asyncio.gather(*more)

    watch = asyncio.create_task(room.watch())
    await asyncio.gather(*(climb(m, f) for f in scenes for m in solvers if suits(m, f)))
    watch.cancel()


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

    def mean(m, f, size, value):
        values = [value(r) for r in of.get((m, f, size), ()) if r["success"]]
        average = statistics.mean(values) if values else 0
        return f"{average:.3g}" if 0 < average < 1000 else f"{average:.0f}" if values else "-"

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
    text += ["Solved runs, and means over them of the planning time (s) and of the length of the plan (s):", ""]
    text += table(["Scenario", "Objects", *(f"{what}: {x}" for what in ("Solved", "Time", "Length") for x in labels)],
                  [[FAMILIES[f][0], size, *(solved(m, f, size) for m in methods),
                    *(mean(m, f, size, lambda r: r["planning_time"]) for m in methods),
                    *(mean(m, f, size, lambda r: r["makespan"] / STEPS_PER_SECOND) for m in methods)]
                   for f in families for size in FAMILIES[f][2] if any((m, f, size) in of for m in methods)])
    everything = [r for m in methods for r in runs[m]]
    disturbed = sum(r["cpu"] < 0.9 * (r.get("planning_time") or r["wall"]) for r in everything if r["wall"] > 1)
    limits = "{time_limit:g} s and {memory_limit:g} GB".format(**everything[0])
    text += [f"{len(everything)} runs of at most {limits}. {disturbed} of them did not have their core to themselves, "
             "which makes them slower. Runs without a solution:", ""]
    for m in methods:
        why = Counter(r["failure"].split(":")[0] for r in runs[m] if not r["success"])
        text += [f"- {METHODS[m][0]}: " + (", ".join(f"{n} {reason}" for reason, n in why.most_common()) or "none")]
    return "\n".join(text) + "\n"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--methods", type=lambda s: s.split(","), default=list(METHODS), help=", ".join(METHODS))
    ap.add_argument("--families", type=lambda s: s.split(","), default=list(FAMILIES), help=", ".join(FAMILIES))
    ap.add_argument("--smallest", action="store_true", help="only the smallest scene of each family")
    ap.add_argument("--seeds", type=parse_seeds, default=parse_seeds("1-3"), help="default 1-3")
    ap.add_argument("--time-limit", type=float, default=300.0, help="s per run (300)")
    ap.add_argument("--memory", type=float, default=8.0, help="GB per run (8)")
    ap.add_argument("--total-memory", type=float, help="GB for all runs at a time (nine tenths of what is free)")
    ap.add_argument("--earlier", type=Path, help="folder of an earlier comparison: sets aside as much memory for a run "
                    "as it took there, instead of --memory, so that more runs fit in at a time")
    ap.add_argument("--jobs", type=int, help="runs at a time, if there is memory for them (one per fast core)")
    ap.add_argument("--cpus", type=lambda s: s.split(","), help="one run at a time on each of these, e.g. 0,2,4,6")
    ap.add_argument("--build", type=Path, nargs="+", default=[ROOT / "build"], help="folders with the solvers (build)")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "compare", help="(results/compare)")
    ap.add_argument("--tables", action="store_true", help="no runs, only the tables and the plots' data")
    a = ap.parse_args()
    for unknown in (*(set(a.methods) - set(METHODS)), *(set(a.families) - set(FAMILIES))):
        ap.error(f"no method or family {unknown}")
    files = {m: a.out / f"{m}.jsonl" for m in METHODS}
    runs = {m: read_runs(f) if f.exists() else [] for m, f in files.items()}
    if not a.tables:
        if any((r["time_limit"], r["memory_limit"]) != (a.time_limit, a.memory) for rs in runs.values() for r in rs):
            ap.error(f"{a.out} has runs with other limits: choose another --out")
        cpus = a.cpus or fast_cpus(a.jobs)
        check_limits(cpus, a.memory)
        total = max(a.memory, a.total_memory or 0.9 * free_memory())
        earlier = {m: read_runs(a.earlier / f"{m}.jsonl") if a.earlier else [] for m in a.methods}
        solvers = {}
        for m in a.methods:
            _, name, options = METHODS[m]
            path = next((folder / name for folder in a.build if (folder / name).exists()), None)
            if not path:
                ap.error(f"no {name}: build it first (see the README), or name its folder with --build")
            build = build_id(path)
            if any(r["build"] != build for r in runs[m]):
                ap.error(f"{files[m]} has runs of another build of {name}: move it away, or choose another --out")
            solvers[m] = [path.resolve(), *options], build
            (a.out / "plans" / m).mkdir(parents=True, exist_ok=True)
        scenes = {f: {size: scene_file(f, size) for size in FAMILIES[f][2][:1 if a.smallest else None]}
                  for f in a.families}
        print(f"up to {len(cpus)} runs at a time, on CPU {', '.join(cpus)}, with {total:.0f} GB for all", flush=True)
        stop_at_ctrl_c()
        asyncio.run(compare(solvers, scenes, a.seeds, a.time_limit, a.memory, Room(cpus, total), a.out, runs, earlier))
    if not any(runs.values()):
        ap.error(f"no runs in {a.out}")
    text = report(runs)
    (a.out / "comparison.md").write_text(text, encoding="utf-8")
    print(f"\n{text}\nwrote {a.out / 'comparison.md'}")
    aggregate([(METHODS[m][0], files[m]) for m in METHODS if runs[m]], a.out / "results.json")


if __name__ == "__main__":
    main()
