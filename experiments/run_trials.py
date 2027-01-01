r"""Run a solver over scenes x seeds, several runs at a time. Runs only on Linux.

  python3 experiments/run_trials.py --scenes scenes/paper/sorting-4robots-*.json \
      --seeds 1-50 --time-limit 1800 --out results/trials.jsonl
  python3 experiments/summarize.py results/trials.jsonl

Adds a line to --out for every run. If it is stopped, the same command goes on where it was; with more
seeds or scenes, it runs those that are missing.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import glob
import hashlib
import json
import os
import queue
import re
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STEPS_PER_SECOND = 128  # of every planner's paths


def parse_seeds(text: str) -> list[int]:
    seeds: list[int] = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            seeds += list(range(int(a), int(b) + 1))
        else:
            seeds.append(int(part))
    return seeds


def read_runs(path: Path) -> list[dict]:
    """The runs in a file that this script or compare_methods.py wrote."""
    if not path.exists():
        raise SystemExit(f"no file {path}")
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def build_id(solver: Path) -> str:
    """Tells builds of a solver apart, so that their runs do not get into one file."""
    if not solver.is_file():
        raise SystemExit(f"no solver {solver}: build it first, see the README")
    return hashlib.sha256(solver.read_bytes()).hexdigest()[:12]


def free_memory() -> float:
    """The memory (GB) that is available now."""
    return int(re.search(r"MemAvailable:\s+(\d+)", Path("/proc/meminfo").read_text())[1]) / 2**20


def room_for(memory: float) -> int:
    """How many runs of `memory` GB there is memory for now."""
    return max(1, int(free_memory() / memory))


def stop_at_ctrl_c() -> None:
    """End with ctrl-c, and the runs with this script, instead of going on with those that wait."""
    def stop(*_):
        print("\nStopped. The same command goes on from here.", flush=True)
        os._exit(130)
    signal.signal(signal.SIGINT, stop)


def limited(command: list, cpu: str | None, memory: float | None) -> list:
    """`command` on this CPU and with this much memory (GB); it ends when this script does."""
    limits = ["setpriv", "--pdeathsig", "KILL"]
    if memory:
        limits += ["prlimit", f"--as={memory * 2**30:.0f}"]
    if cpu is not None:
        limits += ["taskset", "-c", cpu]
    return [*limits, *command]


def check_limits(cpus, memory: float | None = None) -> None:
    """Stop here if runs cannot have these limits, which would look like failures of the solver."""
    for cpu in cpus:
        test = subprocess.run(limited(["true"], cpu, memory), stderr=subprocess.PIPE, text=True)
        if test.returncode:
            raise SystemExit(f"cannot start runs: {test.stderr.strip()}")


class PeakMemory(threading.Thread):
    """The most memory (GB) that a process takes, read while it runs. That can leave out the last 0.2 s, in which a
    solver writes its plan. What the system tells afterwards (ru_maxrss) also counts the script that started it."""

    def __init__(self, pid: int):
        super().__init__(daemon=True)
        self.pid, self.status, self.ended, self.peak = pid, Path(f"/proc/{pid}/status"), threading.Event(), 0.0
        self.start()

    def run(self) -> None:
        pause = 0.01
        while not self.ended.wait(pause):
            try:
                self.peak = int(re.search(r"VmHWM:\s+(\d+)", self.status.read_text())[1]) / 2**20
            except (OSError, TypeError):
                return
            pause = min(0.2, 1.1 * pause)

    def stop(self) -> float:
        self.ended.set()
        self.join()
        return self.peak


def run_one(command: list, scene: Path, seed: int, time_limit: float, cpu: str | None = None,
            memory: float | None = None, started=None) -> dict:
    """Run `command` (a solver and its options) once: the statistics that it prints, its wall time and CPU time
    (s) and its memory (GB). `cpu`: run it on this one. `memory`: the most that it may take. A solver stops by
    itself at the time limit, and may then need long to check its plan: only one that hangs is killed.
    `started`: called with its PeakMemory as soon as it runs."""
    patience = 5 * time_limit + 600
    command = limited([*command, scene, "--seed", str(seed), "--time-limit", str(time_limit)], cpu, memory)
    with tempfile.TemporaryFile("w+") as out, tempfile.TemporaryFile("w+") as err:
        start = time.time()
        process = subprocess.Popen(command, stdout=out, stderr=err)
        overtime = threading.Timer(patience, os.kill, (process.pid, signal.SIGKILL))
        overtime.start()
        memory_used = PeakMemory(process.pid)
        if started:
            started(memory_used)
        os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOWAIT)  # until wait4, no other process gets its number
        peak = memory_used.stop()
        _, status, used = os.wait4(process.pid, 0)  # unlike process.wait(), this tells what the run took
        overtime.cancel()
        wall = time.time() - start
        process.returncode = os.waitstatus_to_exitcode(status)
        for f in (out, err):
            f.seek(0)
        stats, message = [line for line in out if line.startswith("{")], err.read()[-200:].strip()
    record = {"scene": scene.stem, "seed": seed, "time_limit": time_limit, "returncode": process.returncode,
              "success": False, "failure": f"exit code {process.returncode}: {message}"}
    if stats:
        record |= json.loads(stats[-1])
    if "bad_alloc" in message:  # maybe after the statistics, while it wrote the plan
        record |= {"success": False, "failure": "memory limit"}
    elif wall > patience:
        if not stats:
            record["failure"] = "time limit"
    elif process.returncode == -signal.SIGKILL:  # by another program, or the system when it runs out of memory
        record |= {"success": False, "failure": "killed"}
    return record | {"wall": wall, "cpu": used.ru_utime + used.ru_stime,
                     "memory": peak or used.ru_maxrss / 2**20}


def outcome(run: dict) -> str:
    return ("solved" if run["success"] else f"not solved ({run['failure']})") + f" in {run['wall']:.1f} s"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenes", nargs="+", required=True, help="scene files or globs")
    ap.add_argument("--seeds", type=parse_seeds, default=parse_seeds("1-10"), help="such as 1-10 or 1,4,7 (1-10)")
    ap.add_argument("--jobs", type=int, help="runs at a time (one per CPU, or as many as there is --memory for)")
    ap.add_argument("--cpus", type=lambda s: s.split(","), help="for timings: one run at a time on each, e.g. 2,4,6")
    ap.add_argument("--time-limit", type=float, default=300.0, help="s per run (300)")
    ap.add_argument("--memory", type=float, help="GB per run (no limit)")
    ap.add_argument("--solver", type=Path, default=ROOT / "build" / "lazydash_solve", help="(build/lazydash_solve)")
    ap.add_argument("--solver-args", type=str.split, default=[], help="more options for it, as one string")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "trials.jsonl", help="(results/trials.jsonl)")
    args = ap.parse_args()

    scenes = set()
    for pattern in args.scenes:
        found = glob.glob(pattern)
        if not found:
            ap.error(f"no scene {pattern}")
        scenes.update(map(Path, found))
    settings = {"build": build_id(args.solver), "options": args.solver_args, "time_limit": args.time_limit,
                "memory_limit": args.memory}
    old = read_runs(args.out) if args.out.exists() else []
    if any({k: r.get(k) for k in settings} != settings for r in old):
        ap.error(f"{args.out} has runs of another build or with other options: move it away, or choose another --out")
    done = {(r["scene"], r["seed"]) for r in old}
    todo = [(s, seed) for s in sorted(scenes) for seed in args.seeds if (s.stem, seed) not in done]
    most = len(os.sched_getaffinity(0))
    cpus = args.cpus or [None] * (args.jobs or min(most, room_for(args.memory) if args.memory else most))
    check_limits(set(cpus), args.memory)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    free = queue.Queue()
    for cpu in cpus:
        free.put(cpu)

    def trial(scene: Path, seed: int) -> dict:
        cpu = free.get()
        try:
            return run_one([args.solver.resolve(), *args.solver_args], scene, seed, args.time_limit, cpu, args.memory)
        finally:
            free.put(cpu)

    if not todo:
        return print(f"nothing to run: {args.out} has all of these runs")
    print(f"{len(todo)} runs, {len(cpus)} at a time" + f"; {args.out} has {len(done)} already" * bool(done), flush=True)
    stop_at_ctrl_c()
    start, solved = time.time(), 0
    with cf.ThreadPoolExecutor(max_workers=len(cpus)) as pool, args.out.open("a", encoding="utf-8") as out:
        futures = [pool.submit(trial, s, seed) for s, seed in todo]
        for i, future in enumerate(cf.as_completed(futures), 1):
            r = future.result() | settings
            solved += r["success"]
            out.write(json.dumps(r) + "\n")
            out.flush()
            left = (time.time() - start) / i * (len(todo) - i)
            print(f"[{i}/{len(todo)}] {r['scene']} seed {r['seed']}: {outcome(r)}"
                  + f"; about {left / 60:.0f} min left" * (left > 60), flush=True)
    print(f"{solved} of {len(todo)} solved, see {args.out}")


if __name__ == "__main__":
    main()
