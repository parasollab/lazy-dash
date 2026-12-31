#!/usr/bin/env bash
# Run a benchmark, or repeat the experiments of a paper and compare with its results. Linux only.
#
#   experiments/run_eval.sh smoke     a first try of all methods in about 2 minutes: every run should be solved
#   experiments/run_eval.sh paper     Lazy-DaSH (T-RO 2026): Sorting, Wall, Shelf-wall and Stocking
#   experiments/run_eval.sh extra     Lazy-DaSH on scenes/extra
#   experiments/run_eval.sh lab       Lazy-DaSH on only the lab scenes of these
#   experiments/run_eval.sh compare   Lazy-DaSH, DaSH and SMART on all of these (compare_methods.py has options)
#   experiments/run_eval.sh dash      DaSH (Motes et al., T-RO 2023): Table I and Fig. 13, 10 instances per row
#   experiments/run_eval.sh smart     SMART (Shome and Bekris, WAFR 2020): Fig. 6 and the swap of Fig. 7
#
# Builds and tests first, and writes to results/<name>, or to a folder that you add. If it is stopped, the same
# command goes on where it was. Set variables for less or more, as in SEEDS=1-3 experiments/run_eval.sh paper:
#   SEEDS   the seeds of paper, extra, lab and compare
#   JOBS    solves at a time (one per CPU, or as many as there is memory for)
#   CPUS    for timings: one solve at a time on each of these CPUs, such as 2,4,6, which nothing else should use
#   BUILD   the folder with the build (build)
set -euo pipefail
cd "$(dirname "$0")/.."
SUITE=${1:-}
case "$SUITE" in
smoke|paper|extra|lab|compare|dash|smart) ;;
*)
  sed -n '2,/^set/{/^set/d;s/^# \{0,1\}//;p}' experiments/run_eval.sh
  case "$SUITE" in -h|--help) exit ;; esac
  echo "Which of these? ${SUITE:+There is no $SUITE.}" >&2
  exit 2
  ;;
esac
OUT=${2:-results/$SUITE}
BUILD=${BUILD:-build}

[ -f "$BUILD/CMakeCache.txt" ] || cmake -S . -B "$BUILD" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD" -j"$(nproc)"
ctest --test-dir "$BUILD" -j"$(nproc)" --output-on-failure

run() { # TRIALS SOLVER OPTIONS TIME_LIMIT SEEDS SCENES...
  python3 experiments/run_trials.py --out "$OUT/$1.jsonl" --solver "$BUILD/$2" --solver-args="$3" \
    --time-limit "$4" --seeds "$5" --scenes "${@:6}" \
    ${CPUS:+--cpus "$CPUS"} ${JOBS:+--jobs "$JOBS"} ${MEMORY:+--memory "$MEMORY"}
}
compare() {
  python3 experiments/compare_methods.py --out "$OUT" --build "$BUILD" \
    ${CPUS:+--cpus "$CPUS"} ${JOBS:+--jobs "$JOBS"} "$@"
}
lazydash() { # SEEDS SCENES...
  run trials lazydash_solve "" 1800 "${SEEDS:-$1}" "${@:2}"
}
case "$SUITE" in
smoke)
  for m in lazydash dash-greedy dash-mm smart; do rm -f "$OUT/$m.jsonl" "$OUT/plans/$m"/*.json; done # start anew
  compare --smallest --seeds 1 --methods lazydash | sed '/^$/,$d' # without the table, which comes with the next
  compare --smallest --seeds 1 --methods dash-greedy,dash-mm,smart --families sorting-2robots,packing,lab
  if grep -q '"success": false' "$OUT"/*.jsonl; then echo "Some of these runs are not solved." >&2; exit 1; fi
  echo "Every run is solved."
  ;;
paper)
  P=scenes/paper
  lazydash 1-10 $P/shelf-wall-*.json $P/stocking-*.json
  lazydash 1-50 $P/sorting-{4,9,16}robots-{4,16,40}objects.json $P/wall-{2,4,6}walls-{4,16,40}objects.json
  python3 experiments/compare_lazydash_paper.py "$OUT/trials.jsonl" --out "$OUT"
  ;;
extra|lab)
  E=scenes/extra
  if [ "$SUITE" = lab ]; then lazydash 1-10 $E/lab/*.json; else lazydash 1-10 $E/*/*.json; fi
  python3 experiments/summarize.py "$OUT/trials.jsonl" | tee "$OUT/summary.md"
  ;;
compare)
  compare --seeds "${SEEDS:-1-3}"
  ;;
dash) # with the paper's durations, so that costs compare; more than 10^4 s counts as a failure there
  S=$OUT/scenes
  MEMORY=8
  PYTHONPATH=interface/python python3 -m lazydash.scenarios dash "$S"
  run mm dash_solve --paper-durations 10000 1 "$S"/shelving-*-[24]objects-*.json \
    "$S"/sorting-2robots-*-[246]objects-*.json "$S"/sorting-4robots-*-4objects-*.json # sizes with MM-DaSH in the paper
  run greedy dash_solve "--paper-durations --greedy" 10000 1 "$S"/*.json
  python3 experiments/compare_dash_paper.py "$OUT/mm.jsonl" "$OUT/greedy.jsonl" --out "$OUT"
  ;;
smart) # improving each solution for 30 s, as in the paper
  S=$OUT/scenes
  PYTHONPATH=interface/python python3 -m lazydash.scenarios smart "$S"
  for guidance in smart sequential greedy; do
    run $guidance smart_solve "--improve --guidance $guidance" 30 1 "$S"/*-*.json
  done
  run smart smart_solve "--improve --guidance smart" 30 1-20 "$S/swap.json"
  python3 experiments/compare_smart_paper.py "$OUT"/{smart,sequential,greedy}.jsonl --out "$OUT"
  ;;
esac

case "$SUITE" in
paper|extra|lab)
  python3 experiments/aggregate_results.py Lazy-DaSH="$OUT/trials.jsonl" --out "$OUT/results.json"
  ;;
esac
echo
echo "Table: $(ls "$OUT"/*.md)"
if [ -f "$OUT/results.json" ]; then
  echo "Plots: python3 interface/viewer/serve.py, then http://127.0.0.1:8765/interface/viewer/results.html?file=$OUT/results.json"
fi
