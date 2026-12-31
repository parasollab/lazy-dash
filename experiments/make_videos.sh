#!/usr/bin/env bash
# Solve one representative scene of each of the paper's scenarios (seed 1) and render its video.
#
#   experiments/make_videos.sh [OUT]     about 10 minutes; OUT is results/videos if you give none
#   python3 experiments/make_report.py   puts them on a page with the results of experiments/run_eval.sh paper
#
# For a video of any other result, see interface/viewer/render_video.py. RENDER_PYTHON: a Python with the
# packages that it needs.
set -u
cd "$(dirname "$0")/.."
case "${1:-}" in -*) sed -n '2,/^set/{/^set/d;s/^# \{0,1\}//;p}' experiments/make_videos.sh; exit ;; esac
D=${1:-results/videos}
BUILD=${BUILD:-build}
PY=${RENDER_PYTHON:-python3}
export PYOPENGL_PLATFORM=egl
"$PY" interface/viewer/render_video.py --help > /dev/null || exit 1 # says which package is missing
[ -x "$BUILD/lazydash_solve" ] || { echo "no solver $BUILD/lazydash_solve: build it first, see the README" >&2; exit 1; }
mkdir -p "$D"

solve() { # scene
    "$BUILD"/lazydash_solve "scenes/paper/$1.json" --seed 1 --time-limit 1800 --stride 4 \
        --out "$D/$1.json" > "$D/$1.stats.json" 2> "$D/$1.err" || echo "$1 is not solved, see $D/$1.err"
}
render() { # scene, video, title, more options
    "$PY" interface/viewer/render_video.py "scenes/paper/$1.json" "$D/$1.json" --out "$D/$2.mp4" --title "$3" \
        "${@:4}" > "$D/$2.log" 2>&1 || echo "$2.mp4 is not rendered, see $D/$2.log"
}

for s in sorting-4robots-16objects sorting-9robots-16objects sorting-16robots-16objects \
         wall-2walls-16objects wall-4walls-16objects wall-6walls-16objects \
         shelf-wall-2robots-16objects shelf-wall-4robots-16objects \
         stocking-2layers-12objects stocking-3layers-9objects; do
    solve $s &
done
wait
render sorting-4robots-16objects sorting-4robots "Sorting: 4 robots" &
render sorting-9robots-16objects sorting-9robots "Sorting: 9 robots" &
render sorting-16robots-16objects sorting-16robots "Sorting: 16 robots" &
render wall-2walls-16objects wall-2walls "Wall: 8 robots / 2 walls" &
render wall-4walls-16objects wall-4walls "Wall: 8 robots / 4 walls" &
wait
render wall-6walls-16objects wall-6walls "Wall: 8 robots / 6 walls" &
render shelf-wall-2robots-16objects shelf-wall-2robots "Shelf-wall: 2 robots / 2 shelves" --view=1.1,-1.0,0.8 --zoom 1.7 &
render shelf-wall-4robots-16objects shelf-wall-4robots "Shelf-wall: 4 robots / 4 shelves" --view=1.1,-1.0,0.8 --zoom 1.4 &
render stocking-2layers-12objects stocking-2layers "Stocking: 2 robots / 2 layers" --view=-1.3,-0.45,0.75 --zoom 2.0 &
render stocking-3layers-9objects stocking-3layers "Stocking: 2 robots / 3 layers" --view=-1.3,-0.45,0.75 --zoom 2.0 &
wait
echo "The videos are in $D."
