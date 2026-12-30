"""The scenarios of the DaSH paper (Motes et al., T-RO 2023, Sec. VIII), 10 instances each.

Sorting, with 2 robots on a table and 4 robots around a bin, in the layouts Cross (every
block needs a handoff) and Random. Regions, spacing, bases and starts are those of the
paper's experiment inputs for PPL. A goal's roll is the parity of the handoffs its block
needs, since each handoff turns the grasp over. PPL's UR5e faces the other way at the same
joint values, so a base yaw here is PPL's plus pi.

Shelving is re-created from the paper's text (Sec. VIII-D): PPL's robot files for it are
missing. Two arms stock a shelf in two rows; a front block is in the way of the one behind
it, so the back row has to go first. No handoffs, as in PPL.

Blocks are planned as spheres around 3.8 cm cubes. Such a sphere would sink into what the
block rests on, so support surfaces are lowered by 26 mm; block poses are the paper's.
"""
from __future__ import annotations

import math
import random
from pathlib import Path

from lazydash.scene import BLOCK_SIZE, Arm, Block, Pose, Scene, r

SINK = 0.026  # 33 mm sphere + 10 mm planning padding + 2 mm - 19 mm half cube
SEEDS = range(10)

PARAMS = {
    "planning_padding": 0.01,
    "robot_range": 1.5,
    "handover_max_base_distance": 1.6,  # two arms with PPL's 0.8 m reach
    "handover_region": {"xy_half_width": 0.1, "z_above_base": [0.5, 0.8], "attempts": 1000},
}

# Draws in which no arm can pick a block at its start or place it at its goal: drawn again.
REDRAWN = {("sorting-2robots", "cross", 20, 1): 1, ("sorting-4robots", "rand", 16, 6): 1,
           ("sorting-4robots", "rand", 16, 7): 1}

# ---------------------------------------------------------------- regions: (x, y), z is fixed

_LEFT = [((-0.4, -0.25), (-0.35, 0.35)), ((-1.05, -0.45), (0.35, 0.6)), ((-1.05, -0.45), (-0.6, -0.35))]
_RIGHT = [((0.25, 0.4), (-0.35, 0.35)), ((0.45, 1.05), (0.35, 0.6)), ((0.45, 1.05), (-0.6, -0.35))]
_TABLE_GOALS = {"blue": ((1.05, 1.3), (-0.3, 0.3)), "orange": ((-1.3, -1.05), (-0.3, 0.3))}
TABLE = {
    "cross": ({"blue": _LEFT, "orange": _RIGHT}, _TABLE_GOALS),
    "rand": ({"blue": _LEFT + _RIGHT, "orange": _LEFT + _RIGHT}, _TABLE_GOALS),
}

_BIN_SIDES = {"blue": ((-0.15, 0.15), (-0.55, -0.45)), "orange": ((-0.15, 0.15), (0.45, 0.55)),
              "purple": ((-0.55, -0.45), (-0.15, 0.15)), "green": ((0.45, 0.55), (-0.15, 0.15))}
_WIDE_GOALS = {"blue": ((-0.15, 0.15), (1.475, 1.575)), "orange": ((-0.15, 0.15), (-1.575, -1.475)),
               "purple": ((1.475, 1.575), (-0.15, 0.15)), "green": ((-1.575, -1.475), (-0.15, 0.15))}
_NARROW_GOALS = {"blue": ((-0.125, 0.125), (1.5, 1.55)), "orange": ((-0.125, 0.125), (-1.55, -1.5)),
                 "purple": ((1.5, 1.55), (-0.125, 0.125)), "green": ((-1.55, -1.5), (-0.125, 0.125))}
BIN = {
    "cross": ({k: [v] for k, v in _BIN_SIDES.items()}, _WIDE_GOALS),
    "rand": ({k: list(_BIN_SIDES.values()) for k in _BIN_SIDES}, _NARROW_GOALS),
}


def table_handoffs(goal, start) -> int:
    """One per axis along which the goal region lies on the other side of the start."""
    n = 0
    for (lo, hi), s in zip(goal, start):
        n += (lo > 0 and s < 0) or (hi < 0 and s > 0)
    return n


def bin_handoffs(goal, start) -> int:
    """Two from the bin side opposite the goal bin or facing it, else one."""
    axis = next(i for i, (lo, hi) in enumerate(goal) if lo > 1 or hi < -1)
    return 2 if -0.1501 < start[1 - axis] < 0.1501 else 1


def _draw(rng, regions, taken, distance):
    """A point in a random region, at least `distance` from those taken, and a yaw."""
    for _ in range(100000):
        region = rng.choice(regions)
        p = (rng.uniform(*region[0]), rng.uniform(*region[1]))
        z, roll, pitch = (rng.uniform(0, 0) for _ in range(3))  # PPL's draws, all degenerate
        yaw = rng.uniform(-1, 1)
        if all(math.dist(p, q) >= distance for q in taken):
            taken.append(p)
            return p, yaw
    return None


def _blocks(rng, layout, per_color, z, start_distance, handoffs, goal_yaw):
    """Start and goal of every block: colour by colour, first all starts, then all goals."""
    starts, goals = layout

    def draw_all(regions_of, distance):
        drawn, taken = {}, []
        for color, regions in regions_of.items():
            for i in range(per_color):
                point = _draw(rng, regions, taken, distance)
                if point is None:
                    return None
                drawn[f"{color}_{i}"] = point
        return drawn

    while True:
        drawn = draw_all(starts, start_distance)
        placed = drawn and draw_all({c: [region] for c, region in goals.items()}, 0.075)
        if not placed:
            continue
        blocks = []
        for name, (p, yaw) in drawn.items():
            g, turn = placed[name]
            roll = math.pi * (handoffs(goals[name.split("_")[0]], p) % 2)
            blocks.append(Block(name, Pose([*p, z], [0.0, 0.0, yaw * math.pi]),
                                [Pose([*g, z], [roll, 0.0, turn * math.pi if goal_yaw else 0.0])]))
        return blocks


def _rng(name: str, seed: int, kind: str = "", layout: str = "", n: int = 0) -> random.Random:
    attempt = REDRAWN.get((kind, layout, n, seed), 0)
    return random.Random(f"{name}-{seed}" + (f"-{attempt}" if attempt else ""))


def sorting_table(layout: str, n: int, seed: int) -> Scene:
    """Two robots across a table."""
    kind = "sorting-2robots"
    scene = Scene(name=f"{kind}-{layout}-{n}objects-s{seed}", workspace_min=[-2.0, -2.0, 0.0],
                  workspace_max=[2.0, 2.0, 2.5], params=dict(PARAMS),
                  source={"paper": "DaSH", "scenario": f"Sorting, 2 robots, {layout}", "seed": seed})
    start = [0.0, -math.pi / 2, math.pi / 2, math.pi / 2, math.pi / 2, 0.0]
    scene.arms = [Arm("ur5e_0", [0.752934, 0.0, 0.741], math.pi, start),
                  Arm("ur5e_1", [-0.752934, 0.0, 0.741], 0.0, start)]
    scene.add_slab("table", (-2.0, -2.0), (2.0, 2.0), top=0.5 - SINK)
    scene.blocks = _blocks(_rng(f"small-{layout}-{n}", seed, kind, layout, n), TABLE[layout], n // 2, 0.52, 0.15,
                           table_handoffs, True)
    return scene


def sorting_bin(layout: str, n: int, seed: int) -> Scene:
    """Four robots around a bin, one goal bin behind each."""
    kind = "sorting-4robots"
    scene = Scene(name=f"{kind}-{layout}-{n}objects-s{seed}", workspace_min=[-2.2, -2.2, 0.0],
                  workspace_max=[2.2, 2.2, 2.5], params=dict(PARAMS),
                  source={"paper": "DaSH", "scenario": f"Sorting, 4 robots, {layout}", "seed": seed})
    start = [0.0, -math.pi / 2, -math.pi / 2, -math.pi / 2, math.pi / 2, 0.0]
    for i, (x, y, yaw) in enumerate([(0.9, 0.0, 0.0), (-0.9, 0.0, 1.0), (0.0, 0.9, 0.5), (0.0, -0.9, -0.5)]):
        scene.arms.append(Arm(f"ur5e_{i}", [x, y, 0.2], yaw * math.pi, start))
    for label, x, y, half in [("bin", 0.0, 0.0, 0.8), ("bin_east", 1.5, 0.0, 0.5), ("bin_west", -1.5, 0.0, 0.5),
                              ("bin_north", 0.0, 1.5, 0.5), ("bin_south", 0.0, -1.5, 0.5)]:
        scene.add_slab(label, (x - half, y - half), (x + half, y + half), top=0.15)
    starts, goals = BIN[layout]
    if n > 12:  # three blocks at most fit into a narrow goal region of Random
        goals = _WIDE_GOALS
    scene.blocks = _blocks(_rng(f"big-{layout}-{n}", seed, kind, layout, n), (starts, goals), n // 4, 0.2, 0.1,
                           bin_handoffs, False)
    return scene


def shelving(n: int, seed: int) -> Scene:
    """Two arms stock a shelf in two rows. A block starts lying on a table, is picked from
    above and goes upright onto the shelf, slid in from the front."""
    kind = "shelving-2robots"
    scene = Scene(name=f"{kind}-{n}objects-s{seed}", workspace_min=[-2.3, -1.0, 0.0],
                  workspace_max=[2.3, 1.4, 2.0], params={**PARAMS, "handover_max_base_distance": 0.0},
                  source={"paper": "DaSH", "scenario": "Shelving, 2 robots (re-created)", "seed": seed})
    start = [0.0, -math.pi / 2, math.pi / 2, math.pi / 2, math.pi / 2, 0.0]
    scene.arms = [Arm("ur5e_0", [-0.5, 0.0, 0.512], math.pi / 2, start),
                  Arm("ur5e_1", [0.5, 0.0, 0.512], math.pi / 2, start)]
    table_top, board_top, front = 0.3, 0.568, 0.53
    scene.add_slab("table_left", (-1.0, -1.0), (0.0, -0.15), top=table_top - SINK)
    scene.add_slab("table_right", (0.0, -1.0), (1.0, -0.15), top=table_top - SINK)
    scene.add_board("shelf_middle", [-1.6, front, board_top - 0.036 - SINK], [1.6, front + 0.84, board_top - SINK])
    scene.add_board("shelf_top", [-1.6, front, 1.554], [1.6, front + 0.84, 1.63])
    long_side = 0.16
    rng = _rng(f"shelving-{n}", seed)
    columns = []  # x of each back and front pair, on alternating sides
    while len(columns) < n // 2:
        x = (-1 if len(columns) % 2 == 0 else 1) * rng.uniform(0.3, 0.7)
        if all(abs(x - c) >= 0.1 for c in columns):
            columns.append(x)
    taken = []
    for i, x in enumerate(columns):
        for row, y in [("back", front + 0.17), ("front", front + 0.07)]:
            side = math.copysign(1.0, x)
            while True:
                p = (side * rng.uniform(0.3, 0.7), rng.uniform(-0.5, -0.25))
                if all(math.dist(p, q) >= 0.16 for q in taken):
                    break
            taken.append(p)
            yaw = rng.uniform(-math.pi, math.pi)
            scene.blocks.append(Block(f"{row}_{i}", Pose([*p, table_top + 0.02], [0.0, 0.0, yaw]),
                                      [Pose([x, y, board_top - SINK + long_side / 2], [math.pi / 2, 0.0, 0.0])],
                                      size=[BLOCK_SIZE, long_side, BLOCK_SIZE]))
    return scene


def write_all(out: Path) -> int:
    scenes = [sorting_table(layout, n, s) for layout in ("cross", "rand") for n in (2, 4, 6, 8, 10, 12, 16, 20)
              for s in SEEDS]
    scenes += [sorting_bin(layout, n, s) for layout in ("cross", "rand") for n in (4, 8, 12, 16) for s in SEEDS]
    scenes += [shelving(n, s) for n in (2, 4, 6) for s in SEEDS]
    for scene in scenes:
        scene.write(out / f"{scene.name}.json")
    return len(scenes)
