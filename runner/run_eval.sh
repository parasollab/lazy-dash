#!/usr/bin/env bash
# Repeat the experiments of a paper and compare with its results, or solve the extra benchmark.
# Builds and tests first. Linux only. If it is stopped, it goes on where it was.
#
#   runner/run_eval.sh paper [OUT]   # Lazy-DaSH (T-RO 2026): Sorting, Wall, Shelf-wall and Stocking
#   runner/run_eval.sh extra [OUT]   # Lazy-DaSH on resources/scenes/extra
#   runner/run_eval.sh dash [OUT]    # DaSH (Motes et al., T-RO 2023): Table I and Fig. 13, 10 instances per row
#   runner/run_eval.sh smart [OUT]   # SMART (Shome and Bekris, WAFR 2020): Fig. 6 and the swap of Fig. 7
#
# OUT defaults to results/<suite>. It runs JOBS solves at a time (one per core). For timings:
# CPUS=2,4,6 for one at a time on each of these cores, which nothing else should use.
set -eu
cd "$(dirname "$0")/.."
SUITE=${1:-}
case "$SUITE" in paper|extra|dash|smart) ;; *) echo "usage: runner/run_eval.sh paper|extra|dash|smart [OUT]" >&2; exit 2 ;; esac
OUT=${2:-results/$SUITE}
BUILD=${BUILD:-build}
if [ -n "${CPUS:-}" ]; then WHERE=(--cpus "$CPUS"); else WHERE=(--jobs "${JOBS:-$(nproc)}"); fi

cmake --build "$BUILD" -j"$(nproc)"
ctest --test-dir "$BUILD" -j"$(nproc)" --output-on-failure

run() { # TRIALS SOLVER OPTIONS TIME_LIMIT SEEDS SCENES...
  python3 runner/run_trials.py --out "$OUT/$1.jsonl" --solver "$BUILD/$2" --solver-args="$3" --time-limit "$4" \
    --seeds "$5" --scenes "${@:6}" "${WHERE[@]}"
}
case "$SUITE" in
paper)
  P=resources/scenes/paper
  run trials lazydash_solve "" 1800 1-10 $P/shelf-wall-*.json $P/stocking-*.json
  run trials lazydash_solve "" 1800 1-50 $P/sorting-{4,9,16}robots-{4,16,40}objects.json $P/wall-{2,4,6}walls-{4,16,40}objects.json
  python3 runner/compare_lazydash_paper.py "$OUT/trials.jsonl" --out "$OUT"
  python3 runner/aggregate_results.py lazydash="$OUT/trials.jsonl" --out "$OUT/results.json"
  ;;
extra)
  run trials lazydash_solve "" 1800 1-10 resources/scenes/extra/*/*.json
  python3 runner/summarize.py "$OUT/trials.jsonl" | tee "$OUT/summary.md"
  ;;
dash) # with the paper's durations, so that costs compare; more than 10^4 s counts as a failure there
  S=$OUT/scenes
  PYTHONPATH=python python3 -m lazydash.scenarios dash "$S"
  run mm dash_solve --paper-durations 10000 1 "$S"/shelving-*-[24]objects-*.json \
    "$S"/sorting-2robots-*-[246]objects-*.json "$S"/sorting-4robots-*-4objects-*.json # sizes with MM-DaSH in the paper
  run greedy dash_solve "--paper-durations --greedy" 10000 1 "$S"/*.json
  python3 runner/compare_dash_paper.py "$OUT/mm.jsonl" "$OUT/greedy.jsonl" --out "$OUT"
  ;;
smart) # improving each solution for 30 s, as in the paper
  S=$OUT/scenes
  PYTHONPATH=python python3 -m lazydash.scenarios smart "$S"
  for guidance in smart sequential greedy; do
    run $guidance smart_solve "--improve --guidance $guidance" 30 1 "$S"/*-*.json
  done
  run smart smart_solve --improve 30 1-20 "$S/swap.json"
  python3 runner/compare_smart_paper.py "$OUT"/{smart,sequential,greedy}.jsonl --out "$OUT"
  ;;
esac
