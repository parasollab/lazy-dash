"""Lab inspection, the Lab scenario of the paper (Fig. 5h): two 3-axis gantries inspect specimens in
lidded containers. A lid is taken off and parked in the sanitization zone, the specimen
is inspected, and the lid goes back on.

The planner needs nothing special for this. A lid starts and ends on its container, in
the way of the inspection both times, so the planner has to find it a move-out pose. It
tries the zone's spots first, and there is one for every lid; without a free spot, a lid
would go on the open deck. An inspection is a pick and a place of the specimen where it
stands, held by the tool instead of the gripper: the container's walls keep the gripper
out, and the tool cannot reach down to the deck, so it never parks a lid.

The paper gives no dimensions; the layout is ours, one deck for up to 52 containers. Lids
and specimens use a sphere inside the cube and 2 mm padding, as in the workcells: they rest
on each other. The planner then does not see their corners, so the zone is a grid of spots
and not one open area, and the gantries travel above everything on the deck.

The cell can be repeated as modules in a grid. They do not reach into each other.
"""
from __future__ import annotations

import math

from lazydash.scene import (BLOCK_SIZE, GANTRY_HOME, GANTRY_TYPE, Arm, Block, Pose, Scene, r,
                            with_symmetric_grasps)

RADIUS = 0.016
BASE_X = 0.55                                    # the gantries stand this far from the middle, facing each other
COLUMNS = (0.24, 0.40)                           # containers: two columns per gantry, the inner one fills first
ROWS = [0.0] + [side * k * 0.08 for k in range(1, 7) for side in (-1, 1)]
BASE, INNER, WALL = 0.031, 0.024, 0.008          # container: base height, inner half width, wall
# Spots for lids, between the containers. The planner gives every lid a spot of its own and does
# not reuse one, so there are as many as places for containers. The zone is so narrow that the
# beams collide before the gantries can pass each other, which spares the planner that search.
ZONE = [(x, y) for y in ROWS for x in (-0.0825, -0.0275, 0.0275, 0.0825)]
SPOT = 0.004                                     # half size of a spot: open fingers clear the lids next to it by 3 mm
RAIL_Y, RAIL_TOP = 0.59, 0.51                    # the beams run 1 cm above the rails
PITCH = (1.20, 1.60)                             # modules: deck to deck along the rails, with an aisle between rows


def _from_above(name: str, link: str, depth: float, lift: float) -> dict:
    """Hold an object `depth` below `link`, approached from `lift` higher."""
    return {"name": name, "link": link, "translation": [r(depth), 0.0, 0.0], "rpy": [0.0, r(-math.pi / 2), 0.0],
            "approach_translation": [r(depth + lift), 0.0, 0.0]}


# The gripper holds as in the paper's grasps; the tool stops 3 mm above the specimen. Both lift
# what they hold over the lids on the containers, from the zone too. Each comes in the two
# orientations of gantries that face each other.
GRASPS = with_symmetric_grasps([_from_above("gripper", "flange", 0.15, 0.12),
                                _from_above("tool", "inspection_tip", BLOCK_SIZE / 2 + 0.003, 0.10)])


def _container(scene: Scene, label: str, x: float, y: float, top: float):
    a, b = INNER, INNER + WALL
    scene.add_slab(f"{label}_base", (x - b, y - b), (x + b, y + b), top=BASE)
    scene.add_board(f"{label}_xlo", (x - b, y - b, BASE), (x - a, y + b, top))
    scene.add_board(f"{label}_xhi", (x + a, y - b, BASE), (x + b, y + b, top))
    scene.add_board(f"{label}_ylo", (x - a, y - b, BASE), (x + a, y - a, top))
    scene.add_board(f"{label}_yhi", (x - a, y + a, BASE), (x + a, y + b, top))


def make_lab_inspection(num_containers: int = 4, modules: tuple[int, int] = (1, 1)) -> Scene:
    """Containers alternate between the two gantries; neither reaches the other's. `modules` is
    the grid, (along the rails, rows), and `num_containers` the number in each module."""
    places = [(side * x, y) for x in COLUMNS for y in ROWS for side in (-1, 1)]
    if not 1 <= num_containers <= len(places):
        raise ValueError(f"1 to {len(places)} containers fit")
    along, rows = modules
    if along < 1 or rows < 1:
        raise ValueError("the grid needs at least 1x1 modules")
    origins = [(PITCH[0] * i, PITCH[1] * j) for j in range(rows) for i in range(along)]
    end_x, end_y = origins[-1]
    many = len(origins) > 1
    total = len(origins) * num_containers
    scene = Scene(name=f"lab-inspection-{along}x{rows}modules-{total}containers" if many
                  else f"lab-inspection-{total}containers",
                  workspace_min=[-0.75, -0.72, -0.1], workspace_max=[end_x + 0.75, end_y + 0.72, 1.0],
                  params={"planning_padding": 0.002, "robot_range": 1.5}, grasps=[dict(g) for g in GRASPS],
                  source={"generator": "lazydash.scenarios.lab_inspection", "containers": num_containers,
                          **({"modules": [along, rows]} if many else {})})

    def tag(k):  # labels of the scenery that is there once per module or row
        return f"_{k}" if many else ""

    for m, (x0, y0) in enumerate(origins):
        for x, yaw in ((-BASE_X, 0.0), (BASE_X, math.pi)):
            scene.arms.append(Arm(f"gantry_{len(scene.arms)}", [x0 + x, y0, 0.0], yaw, list(GANTRY_HOME), "gantry", GANTRY_TYPE))
        scene.add_slab(f"deck{tag(m)}", (x0 - 0.60, y0 - 0.61), (x0 + 0.60, y0 + 0.61), top=0.0, bottom=-0.02)
    legs = [("left", -0.65)] + [(f"mid{i}", PITCH[0] * i - 0.60) for i in range(1, along)] + [("right", end_x + 0.65)]
    for j in range(rows):
        for name, y in (("front", PITCH[1] * j - RAIL_Y), ("back", PITCH[1] * j + RAIL_Y)):
            scene.add_board(f"rail_{name}{tag(j)}", (-0.67, y - 0.02, RAIL_TOP - 0.03), (end_x + 0.67, y + 0.02, RAIL_TOP))
            for side, x in legs:
                scene.add_board(f"leg_{name}_{side}{tag(j)}", (x - 0.02, y - 0.02, -0.02), (x + 0.02, y + 0.02, RAIL_TOP - 0.03))

    inside, on_top = BASE + BLOCK_SIZE / 2, BASE + 1.5 * BLOCK_SIZE
    for x0, y0 in origins:
        lids = []
        for x, y in places[:num_containers]:
            k = len(scene.blocks) // 2
            _container(scene, f"container_{k}", x0 + x, y0 + y, top=BASE + BLOCK_SIZE)
            lids.append(len(scene.blocks))
            for name, z in (("lid", on_top), ("specimen", inside)):  # both end where they start
                pose = Pose([x0 + x, y0 + y, z])
                scene.blocks.append(Block(f"{name}_{k}", pose, [pose], RADIUS))
        # The planner parks a lid on any free spot that some gantry reaches. With several modules
        # that could be one in the wrong module, so there every lid has the spots of its own.
        owners = [{"object": lid} for lid in lids] if many else [{}]
        for x, y in ZONE:
            spot = {"min": [r(x0 + x - SPOT), r(y0 + y - SPOT), r(BLOCK_SIZE / 2)],
                    "max": [r(x0 + x + SPOT), r(y0 + y + SPOT), r(BLOCK_SIZE / 2)], "yaw": [0.0, 0.0]}
            scene.placement_regions += [{**spot, **owner} for owner in owners]
    return scene
