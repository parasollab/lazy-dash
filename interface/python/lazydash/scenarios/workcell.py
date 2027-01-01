"""Workcell scenes modelled on industrial tasks: `packing`, `depalletize` and `assembly`. Each comes in sizes and
with different numbers of arms. Containers grow when there is more to hold.

Blocks may rest on each other, so they use a sphere inside the cube and 2 mm padding.
"""
from __future__ import annotations

import math
import random

from lazydash.scene import BLOCK_SIZE, TABLE_TOP, Arm, Block, Pose, Scene, r, upright_or_rolled
from lazydash.scenarios.grid import round_robin

BASE_Z = 0.705
BASE_YAW = math.pi
BLOCK_Z = 0.75
YAW = math.pi
STEP = 0.095                  # block grid, as the sorting scenes
SPACING = 1.2                 # between neighbouring arms
RADIUS = 0.016                # inside the cube: blocks may rest on each other
WIDE_RADIUS = 0.0176          # the largest for that: two centres stay 37 mm apart, 38 mm when stacked
PARAMS = {
    "planning_padding": 0.002,
    "robot_range": 1.5,
    "handover_max_base_distance": 1.6,
    "handover_region": {"xy_half_width": 0.05, "z_above_base": [0.65, 0.9], "attempts": 1000},
}
WALL_T = 0.01                 # bin, box and rail walls


def _grid(cx, cy, nx, ny):
    """nx x ny grid points centred on (cx, cy), STEP apart."""
    return [(cx + (i - (nx - 1) / 2) * STEP, cy + (j - (ny - 1) / 2) * STEP) for i in range(nx) for j in range(ny)]


def _container(scene: Scene, label: str, cx, cy, sx, sy, height):
    """An open-top box (tote, shipping box): four thin walls from the table up."""
    lo, hi = TABLE_TOP, TABLE_TOP + height
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    scene.add_board(f"{label}_xlo", (x0 - WALL_T, y0, lo), (x0, y1, hi))
    scene.add_board(f"{label}_xhi", (x1, y0, lo), (x1 + WALL_T, y1, hi))
    scene.add_board(f"{label}_ylo", (x0, y0 - WALL_T, lo), (x1, y0, hi))
    scene.add_board(f"{label}_yhi", (x0, y1, lo), (x1, y1 + WALL_T, hi))


def _parking(scene: Scene, x, y):
    """A free spot on the table for move-out poses."""
    scene.placement_regions.append({"min": [r(x - 0.04), r(y - 0.04), BLOCK_Z],
                                    "max": [r(x + 0.04), r(y + 0.04), BLOCK_Z], "yaw": [YAW, YAW]})


def _scene(name, lo, hi, source) -> Scene:
    scene = Scene(name=name, workspace_min=[lo[0], lo[1], 0.0], workspace_max=[hi[0], hi[1], 2.5],
                  params=dict(PARAMS), source={"generator": "lazydash.scenarios.workcell", **source})
    scene.add_slab("table", lo, hi, top=TABLE_TOP, bottom=-0.01)
    return scene


def _block(scene: Scene, start, goal, radius=RADIUS):
    k = len(scene.blocks)
    scene.blocks.append(Block(f"block_{k}", Pose(list(start), [0.0, 0.0, YAW]),
                              upright_or_rolled(list(goal), YAW), radius))


def _arms_in_name(num_arms: int, usual: int) -> str:
    return "" if num_arms == usual else f"{num_arms}robots-"


def make_packing(num_items: int = 8, seed: int = 0, num_arms: int = 2) -> Scene:
    """Tote (3 x 3 slots) -> picker -> over the partition -> packer -> box (2 x 2, two layers). With 4 or 6 arms
    there are 2 or 3 such lines next to each other, and an item may belong in the box of another line. A line with
    more than 8 items has a tote of 4 x 4 and a box of 2 x 4."""
    lines = num_arms // 2
    if num_arms not in (2, 4, 6):
        raise ValueError("packing needs 2, 4 or 6 arms")
    if not 1 <= num_items <= 16 * lines:
        raise ValueError(f"{'the box holds' if lines == 1 else 'the boxes hold'} {16 * lines} items")
    rng = random.Random(seed)
    per_line = round_robin(num_items, lines)
    slots, rows = (3, 2) if per_line[0] <= 8 else (4, 4)  # of a tote, a side; of a box, across
    half = 0.8 + (lines - 1) * SPACING / 2
    scene = _scene(f"packing-{_arms_in_name(num_arms, 2)}{num_items}-s{seed}", (-1.0, -half), (2.2, half),
                   {"kind": "packing", "items": num_items, "seed": seed, **({"arms": num_arms} if lines > 1 else {})})
    at = [(k - (lines - 1) / 2) * SPACING for k in range(lines)]
    label = [f"_{k}" if lines > 1 else "" for k in range(lines)]
    for x, name in ((0.0, "picker"), (SPACING, "packer")):
        scene.arms += [Arm(name + label[k], [x, y, BASE_Z], BASE_YAW) for k, y in enumerate(at)]
    starts, goals = [], []
    for k, y in enumerate(at):
        side, across = slots * STEP + 0.075, rows * STEP + 0.11
        _container(scene, "tote" + label[k], -0.45, y, side, side, 0.12)
        _container(scene, "box" + label[k], 1.65, y, 0.30, across, 0.13)
        starts += rng.sample(_grid(-0.45, y, slots, slots), per_line[k])
        columns = _grid(1.65, y, 2, rows)
        goals += [(cx, cy, BLOCK_Z + level * BLOCK_SIZE) for level in (0, 1) for cx, cy in columns][:per_line[k]]
    scene.add_plate("partition", (SPACING / 2, 0.0, TABLE_TOP + 0.225), (0.02, SPACING * lines, 0.45))
    rng.shuffle(goals)
    for (sx, sy), g in zip(starts, goals):
        _block(scene, (sx, sy, BLOCK_Z), g)
    for x in (0.0, SPACING):
        for y in at:
            _parking(scene, x, y + 0.45)
    return scene


def make_depalletize(num_boxes: int = 12, seed: int = 0, num_arms: int = 3) -> Scene:
    """Pallet (2 x 2 towers of 3) -> 2 to 4 arms in a line -> conveyor (2 rows of 6). For more than 12 boxes the
    pallet has 2 x 3 towers and the conveyor 3 rows."""
    if not 2 <= num_arms <= 4:
        raise ValueError("depalletizing needs 2 to 4 arms")
    if not 1 <= num_boxes <= 18:
        raise ValueError("the pallet holds 18 boxes")
    rng = random.Random(seed)
    large = num_boxes > 12
    last = SPACING * (num_arms - 1)
    belt, half = last + 0.55, 0.16 + large * STEP / 2
    scene = _scene(f"depalletize-{_arms_in_name(num_arms, 3)}{num_boxes}-s{seed}", (-1.0, -0.8), (last + 1.1, 0.8),
                   {"kind": "depalletize", "boxes": num_boxes, "seed": seed, **({"arms": num_arms} if num_arms != 3 else {})})
    for i in range(num_arms):
        scene.arms.append(Arm(f"ur5e_{i}", [SPACING * i, 0.0, BASE_Z], BASE_YAW))
    # Pallet edge guards (low) and conveyor side rails.
    _container(scene, "pallet", -0.45, 0.0, 0.34, 0.34 + large * STEP, 0.05)
    for k, x in enumerate((belt - half, belt + half)):
        scene.add_plate(f"rail_{k}", (x, 0.0, TABLE_TOP + 0.03), (WALL_T, 0.8, 0.06))
    towers = _grid(-0.45, 0.0, 2, 3 if large else 2)
    starts = [(x, y, BLOCK_Z + level * BLOCK_SIZE) for x, y in towers for level in range(3)][:num_boxes]
    goals = rng.sample(_grid(belt, 0.0, 3 if large else 2, 6), num_boxes)
    for s, (gx, gy) in zip(starts, goals):
        _block(scene, s, (gx, gy, BLOCK_Z))
    for i in range(1, max(2, num_arms - 1)):
        _parking(scene, SPACING * i, 0.45)
    return scene


def make_assembly(num_stacks: int = 3, seed: int = 0, num_arms: int = 4) -> Scene:
    """Feeders of bases, middles and tops at three arms -> assembly station at the fourth. With 3 arms, one of them
    serves two feeders, and with 2 arms all three. For more than 4 stacks the feeders are longer."""
    if not 2 <= num_arms <= 4:
        raise ValueError("assembly needs 2 to 4 arms")
    if not 1 <= num_stacks <= 6:
        raise ValueError("the assembly station has 6 fixtures")
    rng = random.Random(seed)
    scene = _scene(f"assembly-{_arms_in_name(num_arms, 4)}{num_stacks}-s{seed}", (-1.4, -1.4), (1.4, 1.4),
                   {"kind": "assembly", "stacks": num_stacks, "seed": seed, **({"arms": num_arms} if num_arms != 4 else {})})
    # Square, 1.2 m sides: arm 3 assembles, arm 1 (diagonal) feeds bases, arms 0 and 2 the rest.
    corners = [(-0.6, -0.6), (0.6, -0.6), (0.6, 0.6), (-0.6, 0.6)]
    used = {2: (0, 3), 3: (0, 2, 3), 4: (0, 1, 2, 3)}[num_arms]
    for i in used:
        scene.arms.append(Arm(f"ur5e_{i}", [*corners[i], BASE_Z], BASE_YAW))
    half = (1.3 - TABLE_TOP) / 2
    scene.obstacles.append({"id": "cabinet", "type": "cylinder", "center": [0.0, 0.0, r(TABLE_TOP + half)],
                            "axis": [0.0, 0.0, 1.0], "radius": 0.3, "half_height": r(half)})

    def outward(i, d, side=0.0):
        """`d` out from arm i's base, away from the centre, and `side` across."""
        x, y = corners[i]
        n = math.hypot(x, y)
        ux, uy = x / n, y / n
        return x + d * ux - side * uy, y + d * uy + side * ux

    # Where the feeders are: outward from their arm, or for an arm with more than one, also to its sides.
    aside = [outward(0, 0.45 * math.cos(turn), 0.45 * math.sin(turn)) for turn in (math.radians(65), -math.radians(65))]
    feeders = {"base": outward(1, 0.42) if num_arms == 4 else aside[0], "middle": outward(0, 0.42),
               "top": outward(2, 0.42) if num_arms > 2 else aside[1]}
    slots = 2 if num_stacks <= 4 else 3
    bins = {}
    for part, (cx, cy) in feeders.items():
        _container(scene, f"feeder_{part}", cx, cy, slots * STEP + 0.11, 0.30, 0.08)
        bins[part] = rng.sample(_grid(cx, cy, slots, 2), num_stacks)
    # Fixtures in a row across the station's outward direction, which grows to both sides.
    fixtures = [outward(3, 0.42, side * STEP) for side in (-1, 0, 1, -2, 2, -3)][:num_stacks]
    radius = RADIUS if num_stacks <= 3 else WIDE_RADIUS  # in a long row, a base is often lowered next to a stack
    for k, (gx, gy) in enumerate(fixtures):
        for level, part in enumerate(("base", "middle", "top")):
            sx, sy = bins[part][k]
            _block(scene, (sx, sy, BLOCK_Z), (gx, gy, BLOCK_Z + level * BLOCK_SIZE), radius)
    for i in used:  # an arm with feeders at its side has the free spot between itself and the station
        _parking(scene, *(outward(i, 0.42, 0.32) if i or num_arms == 4 else (corners[0][0], corners[0][1] + 0.45)))
    return scene
