r"""Run a solver over scenes x seeds, in parallel, resumable. Runs only on Linux.

  python3 runner/run_trials.py --scenes resources/scenes/paper/sorting-4robots-*.json \
      --seeds 1-50 --jobs 24 --time-limit 1800 --out results/trials.jsonl
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import glob
import json
import os
import queue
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


def run_one(command: list, scene: Path, seed: int, time_limit: float, cpu: str | None = None,
            memory: float | None = None) -> dict:
    """Run `command` (a solver and its options) once: the statistics that it prints, its wall time and CPU time
    (s) and its memory (GB). `cpu`: run it on this one. `memory`: the most that it may take. A solver stops by
    itself at the time limit, and may then need long to check its plan: only one that hangs is killed."""
    patience = 5 * time_limit + 600
    command = limited([*command, scene, "--seed", str(seed), "--time-limit", str(time_limit)], cpu, memory)
    with tempfile.TemporaryFile("w+") as out, tempfile.TemporaryFile("w+") as err:
        start = time.time()
        process = subprocess.Popen(command, stdout=out, stderr=err)
        overtime = threading.Timer(patience, os.kill, (process.pid, signal.SIGKILL))
        overtime.start()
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
    elif not stats and wall > patience:
        record["failure"] = "time limit"
    return record | {"wall": wall, "cpu": used.ru_utime + used.ru_stime, "memory": used.ru_maxrss / 2**20}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenes", nargs="+", required=True, help="scene files or globs")
    ap.add_argument("--seeds", default="1-10")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--cpus", type=lambda s: s.split(","), help="for timings: one job per CPU of this list, e.g. 2,4,6")
    ap.add_argument("--time-limit", type=float, default=300.0)
    ap.add_argument("--solver", type=Path, default=ROOT / "build" / "lazydash_solve")
    ap.add_argument("--solver-args", type=str.split, default=[], help="more options for it, as one string")
    ap.add_argument("--out", type=Path, default=ROOT / "results" / "trials.jsonl")
    args = ap.parse_args()

    scenes = sorted({Path(p) for pattern in args.scenes for p in glob.glob(pattern)})
    seeds = parse_seeds(args.seeds)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    done = set()
    if args.out.exists():
        for line in args.out.read_text().splitlines():
            r = json.loads(line)
            done.add((r["scene"], r["seed"]))
    todo = [(s, seed) for s in scenes for seed in seeds if (s.stem, seed) not in done]
    cpus = args.cpus or [None] * args.jobs
    check_limits(set(cpus))
    free = queue.Queue()
    for cpu in cpus:
        free.put(cpu)

    def trial(scene: Path, seed: int) -> dict:
        cpu = free.get()
        try:
            return run_one([args.solver.resolve(), *args.solver_args], scene, seed, args.time_limit, cpu)
        finally:
            free.put(cpu)

    jobs = free.qsize()
    print(f"{len(todo)} trials to run ({len(done)} done), {jobs} jobs")
    with cf.ThreadPoolExecutor(max_workers=jobs) as pool, args.out.open("a") as out:
        futures = [pool.submit(trial, s, seed) for s, seed in todo]
        for i, fut in enumerate(cf.as_completed(futures), 1):
            r = fut.result()
            out.write(json.dumps(r) + "\n")
            out.flush()
            print(f"[{i}/{len(todo)}] {r['scene']} seed {r['seed']}: success {r.get('success')} "
                  f"in {r['wall']:.1f} s ({r.get('failure', '')})", flush=True)


if __name__ == "__main__":
    main()
