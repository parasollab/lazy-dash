# Experiments

`experiments/run_eval.sh` builds, tests, runs one of these suites and makes its table and plots. Linux only.

| Suite | Runs | Hours on one core | GB per run |
|---|---|---|---|
| `smoke` | every method once on small scenes, to see that all works | 0.1 | 1 |
| `paper` | Lazy-DaSH on the paper's Sorting, Wall, Shelf-wall and Stocking | 4 | 0.2 |
| `extra` | Lazy-DaSH on `scenes/extra` | 1 | 0.2 |
| `lab` | only Lab inspection and Lab exchange of these | 0.3 | 0.1 |
| `compare` | Lazy-DaSH, both versions of DaSH, and SMART on all of these scenes, 3 seeds of up to 300 s | 40 | up to 8 |
| `dash` | the experiments of the DaSH paper | 4 | up to 7 |
| `smart` | the experiments of the SMART paper | 7 | 1.5 |

The hours are divided by the number of runs at a time: one per CPU, or as many as there is memory for. If a
suite is stopped, the same command goes on where it was; only `smoke` starts anew.
`SEEDS=1 experiments/run_eval.sh paper` takes only minutes; without a suite, `experiments/run_eval.sh` lists
this and the other variables: runs at a time, and fixed CPUs for timings.

The baselines run out of time on most scenes but the small ones, and SMART refuses the lab scenes. That is how
these methods work, not an error. Lazy-DaSH solves all scenes, but about 1 in 300 runs on Lab exchange ends with
`iteration budget`; another seed solves it. `smart` stops each run after 30 s, as its paper does, so give each one
a fast core of its own, as in `CPUS=0,2,4 experiments/run_eval.sh smart`. On shared cores it solves only about
half of the scenes with nine arms.

## Results

`results/<suite>/` gets every run (`*.jsonl`), a table (`*.md`), the data of the plots (`results.json`) and, from
`smoke` and `compare`, a plan for each scene that a method solved (`plans/`). Tables and plots have means over
the solved runs; from three seeds on, the plots also show their 95% confidence intervals.
`python3 interface/viewer/serve.py` shows the plots and plays back the plans. If they are on another machine,
start it there with `--no-browser`, and forward the port: `ssh -L 8765:127.0.0.1:8765 <machine>`.

For videos of ten of the paper's scenes, on a page with the results of `paper`:

```bash
experiments/make_videos.sh           # says which packages it needs
python3 experiments/make_report.py
```

## Other scenes or options

```bash
python3 experiments/run_trials.py --scenes scenes/mine/*.json --seeds 1-10 --out results/mine/trials.jsonl
python3 experiments/summarize.py results/mine/trials.jsonl
```

Add `--solver build/dash_solve --solver-args="--greedy"` for a baseline. `experiments/compare_methods.py`
takes some of the methods, scenarios and seeds; both scripts have `--help`.
