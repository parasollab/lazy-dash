"""The Lab scenario of the paper (Fig. 5h): two 3-axis gantries inspect specimens in
lidded containers. A lid is taken off and parked in the sanitization zone, the specimen
is inspected, and the lid goes back on.

The planner needs nothing special for this. A lid starts and ends on its container, in
the way of the inspection both times, so the planner has to find it a move-out pose, and
the zone's spots are the only regions for those. An inspection is a pick and a place of
the specimen where it stands, held by the tool instead of the gripper: the container's
walls keep the gripper out, and the tool cannot reach down to the deck, so it never parks
a lid.

The paper gives no dimensions; the layout is ours, one deck for up to 52 containers. Lids
and specimens use a sphere inside the cube and 2 mm padding, as in the workcells: they rest
on each other. The planner then does not see their corners, so the zone is a grid of spots
and not one open area, and the gantries travel above everything on the deck.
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


def make_lab(num_containers: int = 4) -> Scene:
    """Containers alternate between the two gantries; neither reaches the other's."""
    places = [(side * x, y) for x in COLUMNS for y in ROWS for side in (-1, 1)]
    if not 1 <= num_containers <= len(places):
        raise ValueError(f"1 to {len(places)} containers fit")
    scene = Scene(name=f"lab-{num_containers}containers", workspace_min=[-0.75, -0.72, -0.1], workspace_max=[0.75, 0.72, 1.0],
                  params={"planning_padding": 0.002, "robot_range": 1.5}, grasps=[dict(g) for g in GRASPS],
                  source={"generator": "lazydash.scenarios.lab", "containers": num_containers})
    for k, (x, yaw) in enumerate(((-BASE_X, 0.0), (BASE_X, math.pi))):
        scene.arms.append(Arm(f"gantry_{k}", [x, 0.0, 0.0], yaw, list(GANTRY_HOME), "gantry", GANTRY_TYPE))

    scene.add_slab("deck", (-0.60, -0.61), (0.60, 0.61), top=0.0, bottom=-0.02)
    for name, y in (("front", -RAIL_Y), ("back", RAIL_Y)):
        scene.add_board(f"rail_{name}", (-0.67, y - 0.02, RAIL_TOP - 0.03), (0.67, y + 0.02, RAIL_TOP))
        for side, x in (("left", -0.65), ("right", 0.65)):
            scene.add_board(f"leg_{name}_{side}", (x - 0.02, y - 0.02, -0.02), (x + 0.02, y + 0.02, RAIL_TOP - 0.03))

    inside, on_top = BASE + BLOCK_SIZE / 2, BASE + 1.5 * BLOCK_SIZE
    for k, (x, y) in enumerate(places[:num_containers]):
        _container(scene, f"container_{k}", x, y, top=BASE + BLOCK_SIZE)
        for name, z in (("lid", on_top), ("specimen", inside)):  # both end where they start
            pose = Pose([x, y, z])
            scene.blocks.append(Block(f"{name}_{k}", pose, [pose], RADIUS))
    for x, y in ZONE:
        scene.placement_regions.append({"min": [r(x - SPOT), r(y - SPOT), r(BLOCK_SIZE / 2)],
                                        "max": [r(x + SPOT), r(y + SPOT), r(BLOCK_SIZE / 2)], "yaw": [0.0, 0.0]})
    return scene
