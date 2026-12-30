#!/usr/bin/env bash
# The experiments of the DaSH paper (Motes et al., T-RO 2023, Table I and Fig. 13) with
# dash_solve, 10 instances per row, and the comparison with the paper. Build first.
# Costs are comparable because moves take as long as in the paper (--paper-durations).
#
#   runner/run_dash_eval.sh [OUT]            # OUT defaults to results/dash
#   CPUS=2,4,6 runner/run_dash_eval.sh       # one solve at a time on each of these CPUs
set -eu
cd "$(dirname "$0")/.."
OUT=${1:-results/dash}
BUILD=${BUILD:-build}
SCENES=$OUT/scenes
PYTHONPATH=python python3 -m lazydash.scenarios dash "$SCENES"
run() { # NAME SOLVER_ARGS SCENES...: the paper counts more than 10^4 s as a failure
  python3 runner/run_trials.py --solver "$BUILD/dash_solve" --solver-args="--paper-durations $2" \
    --seeds 1 --time-limit 10000 --cpus "${CPUS:-0}" --out "$OUT/$1.jsonl" --scenes "${@:3}"
}
run mm "" "$SCENES"/shelving-*-[24]objects-*.json "$SCENES"/sorting-2robots-*-[246]objects-*.json \
  "$SCENES"/sorting-4robots-*-4objects-*.json # the sizes for which the paper reports MM-DaSH
run greedy --greedy "$SCENES"/*.json
python3 runner/compare_dash_paper.py "$OUT/mm.jsonl" "$OUT/greedy.jsonl" --out "$OUT"
