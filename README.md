# Lazy-DaSH on CoMotion (v1)

<p align="center">
  <a href="https://parasollab.github.io/research-pages/lazy-dash/">
    <img src="docs/scenarios.gif" width="100%" alt="Lazy-DaSH plans for six scenarios: Sorting with 16 robots, Wall, Shelf-wall, Stocking, Ring and Packing">
  </a>
</p>

A C++20 implementation of **Lazy-DaSH**, lazy hypergraph-based multi-robot
task and motion planning, built on [CoMotion](https://github.com/parasollab/comotion).
Several UR5e arms with Robotiq Hand-e grippers move blocks from start to goal
poses by picks, places and handovers.

[Project page](https://parasollab.github.io/research-pages/lazy-dash/) ·
[Paper (T-RO 2026)](https://doi.org/10.1109/TRO.2026.3714647) ·
[arXiv](https://arxiv.org/abs/2504.05552)

## Build

Linux (tested on Ubuntu 24.04, gcc 14):

```bash
sudo apt install build-essential cmake git pkg-config libeigen3-dev libfcl-dev \
    libboost-serialization-dev libboost-program-options-dev nlohmann-json3-dev python3
external/bootstrap_comotion.sh       # clones CoMotion at the pinned commit and applies this repo's patches
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/tests/lazydash_tests
```

## Solve a scene

```bash
./build/lazydash_solve resources/scenes/paper/sorting-4robots-16objects.json \
    --seed 1 --time-limit 300 --out results/result.json
python3 viewer/serve.py              # result viewer: http://127.0.0.1:8765/viewer/result.html, pick result.json
```

The solver prints one line of JSON statistics (`success`, `makespan`,
`planning_time`, time per layer, hypergraph sizes) and exits 0 on success. `--out`
writes the plan; `--verbose` prints progress.

From Python (after the build, with `python/` on the path):

```python
import lazydash
scene = lazydash.Scene.load("resources/scenes/paper/sorting-4robots-16objects.json")
result = lazydash.solve(scene)
print(result.success, lazydash.stats(result)["makespan"])
```

## Benchmarks

- `resources/scenes/paper/`: the paper's scenarios (Sorting, Wall, Shelf-wall,
  Stocking) with the paper's start and goal placements.
- `resources/scenes/extra/`: scenarios the paper does not have (Ring,
  Packing, Depalletize, Assembly).

Run a suite on a multi-core Linux host (1800 s per solve; `JOBS` sets the
number of parallel solves, default all cores):

```bash
runner/run_eval.sh paper             # -> results/paper/, with a comparison against the paper's runs
runner/run_eval.sh extra             # -> results/extra/
```

`viewer/serve.py` then plots a paper run against the paper's results at
`http://127.0.0.1:8765/viewer/results.html`.

## Your own scenes

Generate a scene (needs `numpy`; here through [uv](https://docs.astral.sh/uv/)),
solve it, and look at both in the viewers:

```bash
cd python
uv run --no-project --with numpy python -m lazydash.scenarios ring --arms 6 --blocks 12 -o ../resources/scenes/mine/my-ring.json
cd ..
./build/lazydash_solve resources/scenes/mine/my-ring.json --out results/my-ring.json
python3 viewer/serve.py              # scene.html: mine/my-ring.json (flags unreachable objects); result.html: my-ring.json
```

Generators: `sorting`, `wall`, `ring` and `workcell {packing,depalletize,assembly}`;
add `--help` for their options.

## Citation

```bibtex
@article{lee2026lazydash,
  title={Lazy-DaSH: A Lazy Approach for Hypergraph-Based Multirobot Task and Motion Planning},
  author={Lee, Seongwon and Motes, James D. and Ngui, Isaac and Morales, Marco and Amato, Nancy M.},
  journal={IEEE Transactions on Robotics},
  volume={42},
  pages={3198--3214},
  year={2026},
  doi={10.1109/TRO.2026.3714647}
}
```

Please also cite CoMotion as its README asks.
