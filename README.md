# Lazy-DaSH on CoMotion (v1)

<p align="center">
  <a href="https://parasollab.github.io/research-pages/lazy-dash/">
    <img src="docs/scenarios.gif" width="100%" alt="Lazy-DaSH plans for six scenarios: Sorting with 16 robots, Wall, Shelf-wall, Stocking, Ring and Packing">
  </a>
</p>

A C++20 implementation of **Lazy-DaSH**, lazy hypergraph-based multi-robot task and
motion planning for UR5e arms and gantries, built on
[CoMotion](https://github.com/parasollab/comotion).

[Project page](https://parasollab.github.io/research-pages/lazy-dash/) ·
[Paper (T-RO 2026)](https://doi.org/10.1109/TRO.2026.3714647) ·
[arXiv](https://arxiv.org/abs/2504.05552)

## Build

Linux (tested on Ubuntu 24.04, gcc 14):

```bash
sudo apt install build-essential cmake git pkg-config libeigen3-dev libfcl-dev \
    libboost-serialization-dev libboost-program-options-dev nlohmann-json3-dev python3-dev
external/bootstrap_comotion.sh       # clones and patches CoMotion
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
./build/tests/lazydash_tests
```

## Solve a scene

```bash
./build/lazydash_solve resources/scenes/paper/sorting-4robots-16objects.json \
    --seed 1 --time-limit 300 --out results/result.json
python3 viewer/serve.py              # opens the viewers at http://127.0.0.1:8765/viewer/
```

Or from Python, with `python/` on the path:

```python
import lazydash
scene = lazydash.Scene.load("resources/scenes/paper/sorting-4robots-16objects.json")
result = lazydash.solve(scene)
print(result.success, lazydash.stats(result)["makespan"])
```

## Benchmarks

- `resources/scenes/paper/`: the paper's Sorting, Wall, Shelf-wall and Stocking
- `resources/scenes/extra/`: Ring, Packing, Depalletize, Assembly and [Lab](#lab-scenario)

```bash
runner/run_eval.sh paper             # up to 1800 s per solve, on all cores (JOBS=N for fewer)
runner/run_eval.sh extra
```

## Baseline: SMART

[SMART](https://arxiv.org/abs/2005.09127) (Shome and Bekris, WAFR 2020) is for tabletops where
no object blocks another. [`Smart.h`](src/lazydash/smart/Smart.h) lists the differences from the
paper. The second command repeats the paper's experiments (6 hours of CPU time):

```bash
./build/smart_solve resources/scenes/smart/swap.json --out results/swap.json
PYTHONPATH=python python3 runner/compare_smart_paper.py --jobs 8
```

## Your own scenes

```bash
PYTHONPATH=python python3 -m lazydash.scenarios ring --arms 6 --blocks 12 -o resources/scenes/mine/my-ring.json
./build/lazydash_solve resources/scenes/mine/my-ring.json --out results/my-ring.json
```

Generators: `sorting`, `wall`, `ring`, `workcell` and `lab`, each with `--help`. To write a scene
from scratch, start from [`examples/two_arms.py`](examples/two_arms.py).
`./build/check_scene <scene.json>` shows which blocks each arm can reach and grasp.

## Lab scenario

The paper's Lab scenario, with our own dimensions: two gantries open each container,
inspect its specimen and put the lid back. It is inspired by
[Mind in Vitro](https://mindinvitro.org/), an NSF-funded project on computing with
living neurons.

<p align="center">
  <img src="docs/lab.gif" width="55%" alt="Two gantries take the lids off 44 containers, inspect the specimens and put the lids back">
  <img src="docs/lab-closeup.gif" width="43%" alt="Close-up: each gantry parks a lid, lifts the specimen with its tool and puts the lid back">
  <img src="docs/lab-modules.gif" width="70%" alt="Four modules in a 2 x 2 grid: eight gantries inspect the specimens of 32 containers">
</p>

Shown at 4x (left), 1/3 (right) and real speed (bottom). To generate the scenes:

```bash
PYTHONPATH=python python3 -m lazydash.scenarios lab --containers 44 -o resources/scenes/mine/lab-44containers.json
PYTHONPATH=python python3 -m lazydash.scenarios lab --modules 2x2 --containers 8 -o resources/scenes/mine/lab-2x2modules-32containers.json
```

Beyond about four modules, plan each one separately.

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

## License

[BSD 3-Clause](LICENSE). The robot models use files from [other projects](THIRD_PARTY_NOTICES.md).
