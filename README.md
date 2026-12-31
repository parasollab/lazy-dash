# Lazy-DaSH on CoMotion (v1)

<p align="center">
  <a href="https://parasollab.github.io/research-pages/lazy-dash/">
    <img src="docs/scenarios.gif" width="100%" alt="Lazy-DaSH plans for eight scenarios: Sorting with 16 robots, Wall, Shelf-wall, Lab inspection, Stocking, Ring, Packing and Lab exchange">
  </a>
</p>

A C++20 implementation of **Lazy-DaSH**, lazy hypergraph-based multi-robot task and
motion planning for UR5e and iiwa arms and gantries, built on
[CoMotion](https://github.com/parasollab/comotion).

[Project page](https://parasollab.github.io/research-pages/lazy-dash/) ·
[Paper (T-RO 2026)](https://doi.org/10.1109/TRO.2026.3714647) ·
[arXiv](https://arxiv.org/abs/2504.05552)

## Build

Linux (tested on Ubuntu 24.04, gcc 14):

```bash
sudo apt install build-essential cmake git pkg-config libeigen3-dev libfcl-dev \
    libboost-serialization-dev libboost-program-options-dev nlohmann-json3-dev python3-dev python3-numpy
external/bootstrap_comotion.sh       # clones and patches CoMotion
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build -j"$(nproc)"   # unit tests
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
- `resources/scenes/extra/`: Ring, Packing, Depalletize, Assembly, both [lab scenarios](#lab-scenarios), and
  small Wall and Sorting scenes for comparing with DaSH
- `resources/scenes/smart/`: from the SMART paper, for `smart_solve` only (grasps without an approach)

```bash
runner/run_eval.sh smoke             # all methods on a few small scenes, about 5 minutes with the build
runner/run_eval.sh paper             # or extra, or lab
```

[`runner/README.md`](runner/README.md) lists all experiments, how long they take, and how to see their
tables, plots and videos.

## Baselines

[DaSH](https://arxiv.org/abs/2210.04333), the method that Lazy-DaSH extends, and
[SMART](https://arxiv.org/abs/2005.09127), for tabletops where no object blocks another. Both follow
their papers; [`Dash.h`](src/lazydash/dash/Dash.h) and [`Smart.h`](src/lazydash/smart/Smart.h) list
the differences. `cmake -DLAZYDASH_BUILD_BASELINES=OFF` leaves them out.

```bash
./build/dash_solve resources/scenes/paper/sorting-4robots-4objects.json --greedy   # without --greedy: MM-DaSH
./build/smart_solve resources/scenes/smart/swap.json
runner/run_eval.sh compare           # all methods on the benchmarks, 3 seeds of up to 300 s
runner/run_eval.sh dash              # repeats the DaSH paper's experiments; smart: those of the SMART paper
```

## Your own scenes

Build one in the browser: `python3 viewer/serve.py` opens the viewers, with a scene
builder that has a few examples to start from.

<p align="center">
  <img src="docs/scene-builder.gif" width="90%" alt="The scene builder: an example scene opens, a block is added and dragged into place, the wall is moved, and the plan for the saved scene plays">
</p>

Or generate one:

```bash
PYTHONPATH=python python3 -m lazydash.scenarios ring --arms 6 --blocks 12 -o resources/scenes/mine/my-ring.json
./build/lazydash_solve resources/scenes/mine/my-ring.json --out results/my-ring.json
```

Generators: `sorting`, `wall`, `ring`, `workcell`, `lab-inspection` and `lab-exchange`, each with `--help`.
To write a scene from scratch, start from [`examples/two_arms.py`](examples/two_arms.py)
(`PYTHONPATH=python python3 examples/two_arms.py`).
`./build/check_scene <scene.json>` shows which blocks each arm can reach and grasp.

## Lab scenarios

Both are inspired by [Mind in Vitro](https://mindinvitro.org/), an NSF-funded project on
computing with living neurons.

- **Lab inspection**, the paper's Lab scenario with our own dimensions: gantries open each container,
  inspect its specimen and put the lid back.
- **Lab exchange**: two gantries and two arms replace the cultures in the containers.

<p align="center">
  <img src="docs/lab-inspection.gif" width="49%" alt="Lab inspection: eight gantries in a 2 x 2 grid of modules inspect the specimens of 32 containers">
  <img src="docs/lab-exchange.gif" width="49%" alt="Lab exchange: two gantries and two arms take old cultures out of four containers and put new ones in">
</p>

Shown at real speed (left) and 4x (right). To generate the scenes:

```bash
PYTHONPATH=python python3 -m lazydash.scenarios lab-inspection --modules 2x2 --containers 8 -o resources/scenes/mine/lab-inspection-2x2modules-32containers.json
PYTHONPATH=python python3 -m lazydash.scenarios lab-exchange --containers 4 --transfers 1 --deep-racks -o resources/scenes/mine/lab-exchange-4containers-1transfer-deep.json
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
