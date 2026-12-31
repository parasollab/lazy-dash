"""The benchmarks of the SMART paper (Shome and Bekris, WAFR 2020): iiwa 14 arms with
suction tools move cubes from table to table, and a swap of two cubes by three arms.
Their grasps have no approach motions, which Lazy-DaSH would need.

Bases, tables and supports are measured from the paper's figures. With four arms its cubes
stand in fixed places, which are used here (3 cm further apart in y, since the planners take
a cube as a sphere); otherwise places are drawn at random from what the arms reach.
"""
from __future__ import annotations

import math
import random
from pathlib import Path

from lazydash.scene import Arm, Block, Pose, Scene, r, suction_grasps, top_faces

BASE_Z = 0.846          # the top of a pedestal
TABLE_Z = 0.713
CUBE = 0.06
RADIUS = 0.052          # circumscribes the cube (0.03 * sqrt(3))
PADDING = 0.01
CUBE_Z = TABLE_Z + CUBE / 2
# An arm and what it holds are checked as spheres, which reach below the cube: the tables of
# the collision model are lower, so that a cube can stand on them.
TABLE_CHECKED_Z = CUBE_Z - RADIUS - PADDING - 0.0025
PEDESTAL_CHECKED_Z = BASE_Z - 0.032  # likewise, below the spheres of the arm's base

COLUMN, ROW = 1.1, 1.0  # between the bases
SETUPS = {"2x2": (1, 2, 2), "4x4": (2, 2, 4), "6x4": (3, 2, 4), "9x4": (3, 3, 4)}  # columns, rows, cubes
BENCHMARKS = ("switch", "side", "random")
SLOTS = {"2x2": [(-0.2, 0.08), (-0.2, 0.21)],  # (x, distance from the table's near edge)
         "4x4": [(-0.2, 0.08), (-0.2, 0.21), (0.2, 0.08), (0.2, 0.21)]}
REACH = (0.35, 0.74)    # of a tool that points down, from the axis of the base
TRIALS = 20             # scenes for a benchmark and setup
SPACING = 0.2           # between two places: closer than 0.19 m, two arms cannot pick at the same time

PARAMS = {
    "planning_padding": PADDING,
    # Not given in the paper. With this reach, MAPF needs as many steps as there: with four arms,
    # each cube can be reached by one arm of its table. (Stretched out, an iiwa gets to 0.78 m.)
    "robot_range": 0.7,
    "handover_max_base_distance": 1.6,  # across one square of the grid, also diagonally
    "handover_region": {"xy_half_width": 0.15, "z_above_base": [0.15, 0.75], "attempts": 1000},
}


def cell(name: str, bases, tables, starts, goals) -> Scene:
    """`tables`: (label, (xmin, ymin), (xmax, ymax), margin of the cubes' places)."""
    xs, ys = zip(*bases)
    scene = Scene(name, [min(xs) - 1.5, min(ys) - 1.5, 0.0], [max(xs) + 1.5, max(ys) + 1.5, 2.6],
                  params=PARAMS, grasps=suction_grasps(CUBE))
    for i, (x, y) in enumerate(bases):
        scene.arms.append(Arm(f"arm_{i}", [x, y, BASE_Z], math.pi if x > 0 and len(set(xs)) > 1 else 0.0,
                              [0.0] * 7, "iiwa14", "iiwa14_suction"))
        scene.add_box(f"pedestal_{i}", (x - 0.15, y - 0.15), (x + 0.15, y + 0.15), PEDESTAL_CHECKED_Z, 0.15)
    for label, lo, hi, margin in tables:
        scene.add_box(label, lo, hi, TABLE_CHECKED_Z, 0.2)
        scene.placement_regions.append({"min": [r(lo[0] + margin), r(lo[1] + margin), r(CUBE_Z)],
                                        "max": [r(hi[0] - margin), r(hi[1] - margin), r(CUBE_Z)], "yaw": [0.0, 0.0]})
    for i, (start, goal) in enumerate(zip(starts, goals)):
        scene.blocks.append(Block(f"cube_{i}", Pose([*start, CUBE_Z]), top_faces([*goal, CUBE_Z]), RADIUS, [CUBE] * 3))
    return scene


def make_smart(benchmark: str, setup: str, seed: int = 0) -> Scene:
    """One trial. switch: half of the cubes start on each table; side: all on one table;
    random: each on either. All go to the other table."""
    columns, rows, count = SETUPS[setup]
    rng = random.Random(f"{benchmark} {setup} {seed}")
    right = (columns - 1) / 2 * COLUMN if columns > 1 else COLUMN / 2
    xs = [-right + i * COLUMN for i in range(columns)]
    back = (rows - 1) / 2 * ROW
    bases = [(x, -back + j * ROW) for j in range(rows) for x in xs]
    half = 1.0 if columns == 3 else 0.5
    tables = [("table_front", (-half, -back - 0.4), (half, -back), CUBE / 2),
              ("table_back", (-half, back), (half, back + 0.4), CUBE / 2)]

    free = {side: [(x, side * (back + d)) for x, d in SLOTS.get(setup, [])] for side in (-1, 1)}
    for side in free:
        rng.shuffle(free[side])

    def reached(x, y):
        d = [math.hypot(x - bx, y - by) for bx, by in bases]
        return REACH[0] <= min(d) <= REACH[1]

    def place(side):
        """A place on a table that no other cube starts from or goes to."""
        if setup in SLOTS:
            return free[side].pop()
        while True:
            p = (r(rng.uniform(-half + CUBE / 2, half - CUBE / 2)), r(side * (back + rng.uniform(CUBE / 2, 0.4 - CUBE / 2))))
            if reached(*p) and all(math.dist(p, q) >= SPACING for q in free[side]):
                free[side].append(p)
                return p

    first = rng.choice((-1, 1))
    side = {"switch": [first if i < count // 2 else -first for i in range(count)], "side": [first] * count,
            "random": [rng.choice((-1, 1)) for _ in range(count)]}[benchmark]
    starts, goals = [place(s) for s in side], [place(-s) for s in side]
    scene = cell(f"{benchmark}-{setup}-{seed:02d}", bases, tables, starts, goals)
    scene.source = {"scenario": "smart", "benchmark": benchmark, "setup": setup, "seed": seed}
    return scene


def make_swap() -> Scene:
    """The non-monotone demonstration: two cubes trade places. Each support holds one cube
    and is reached by one arm, so that one cube has to wait on the support in the middle."""
    supports = [(-1.25, -0.4), (0.0, -0.4), (1.25, -0.4)]
    tables = [(f"support_{i}", (x - 0.05, y - 0.05), (x + 0.05, y + 0.05), 0.05) for i, (x, y) in enumerate(supports)]
    scene = cell("swap", [(-1.0, 0.0), (0.0, 0.0), (1.0, 0.0)], tables, [supports[0], supports[2]],
                 [supports[2], supports[0]])
    scene.source = {"scenario": "smart", "benchmark": "swap"}
    return scene


def write_all(out: Path) -> int:
    scenes = [make_smart(b, s, i) for b in BENCHMARKS for s in SETUPS for i in range(TRIALS)] + [make_swap()]
    for scene in scenes:
        scene.write(out / f"{scene.name}.json")
    return len(scenes)
