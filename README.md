# Lazy-DaSH on CoMotion (v1)

<p align="center">
  <a href="https://parasollab.github.io/research-pages/lazy-dash/">
    <img src="docs/scenarios.gif" width="100%" alt="Lazy-DaSH plans for six scenarios: Sorting with 16 robots, Wall, Shelf-wall, Stocking, Ring and Packing">
  </a>
</p>

A C++20 implementation of **Lazy-DaSH**, lazy hypergraph-based multi-robot
task and motion planning, built on [CoMotion](https://github.com/parasollab/comotion).
Several UR5e arms with Robotiq Hand-e grippers move blocks from start to goal
poses by picks, places and handovers. The [Lab scenario](#lab-scenario) uses two
3-axis gantries with the same gripper.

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
  Packing, Depalletize, Assembly), and small scenes of its
  [Lab scenario](#lab-scenario).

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

Generators: `sorting`, `wall`, `ring`, `workcell {packing,depalletize,assembly}`
and `lab`; add `--help` for their options.

## Lab scenario

<p align="center">
  <img src="docs/lab.gif" width="55%" alt="Two gantries take the lids off 44 containers, inspect the specimens and put the lids back">
  <img src="docs/lab-closeup.gif" width="43%" alt="Close-up: each gantry parks a lid, lifts the specimen with its tool and puts the lid back">
</p>

Two 3-axis gantries inspect specimens in lidded containers (left: 4x speed,
right: 1/3 speed). A gantry parks the lid in the sanitization zone, lifts the
specimen out with its tool, puts it back, and returns the lid. The paper gives no
dimensions, so the setup is ours:

- **Robots**: `resources/gantry_hande/` (`"type": "gantry_hande"` in a scene file), a
  gantry with the Hand-e gripper and an inspection tool 8 cm behind it. Its joint
  values are the gripper's position from its base: x 0.1 to 0.67 m, y ±0.5 m,
  z 0 to 0.3 m. The two face each other on the same rails and cannot pass each other.
- **Containers**: up to 26 per gantry, on its own side of a 1.2 m x 1.2 m deck.
- **Sanitization zone**: 52 parking spots in the middle, shared by both gantries.
  The planner gives every lid a spot of its own, so a scene needs at least as many
  spots as containers.

Lids and specimens end where they start. To the planner, parking a lid is a
move-out, and an inspection is a pick and place with the tool's own grasp.

Scenes with 2, 4 and 6 containers are in `resources/scenes/extra/lab/`. The scene on
the left has 44 and takes about two minutes to plan:

```bash
cd python
uv run --no-project --with numpy python -m lazydash.scenarios lab --containers 44 -o ../resources/scenes/mine/lab-44containers.json
cd ..
./build/lazydash_solve resources/scenes/mine/lab-44containers.json --time-limit 1800 --out results/lab-44containers.json
```

`--modules` repeats the cell in a grid. These are 2 x 2 modules with 8 containers each
(8 gantries, real speed), planned as one problem in about 20 s:

<p align="center">
  <img src="docs/lab-modules.gif" width="70%" alt="Four modules in a 2 x 2 grid: eight gantries inspect the specimens of 32 containers">
</p>

```bash
cd python
uv run --no-project --with numpy python -m lazydash.scenarios lab --modules 2x2 --containers 8 -o ../resources/scenes/mine/lab-2x2modules-32containers.json
cd ..
./build/lazydash_solve resources/scenes/mine/lab-2x2modules-32containers.json --out results/lab-2x2modules.json
```

Modules share no containers and no parking spots. Beyond about four of them, one plan
for all gets slow, because the task search backtracks across modules. For more, plan
each module on its own.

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
