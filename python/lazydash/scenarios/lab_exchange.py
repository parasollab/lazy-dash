"""Lab exchange: the two gantries of Lab inspection, with a UR5e on either side. Recorded cultures
leave their lidded containers for the output racks, and fresh ones take their places.

The planner needs nothing special for this. A lid starts and ends on its container, in the way
of both cultures, so it has to be parked. A container holds one culture, so the old one leaves
first. No arm reaches a container and no gantry a rack, so every culture changes hands on the way:
the planner adds a halfway spot, and tries the stands at the deck's edges first. Each container has
its own two, as the planner does not give a spot to two objects. That a culture has been recorded
is taken as given.

Two options make it harder. Transfers: a culture does not leave but moves to a container of the other
gantry, over a spot in the middle. Deep racks: cabinets with two rows, open to the arm only. The back
row is a step higher, so that a hand passes over an empty front place but not over a culture there.

Seen from above, x to the right and y up:

             image
      keep  unloader  discard
      ------- rail --------
      out 0         out 1
      box 0   lids  box 1
      in 0          in 1
      ------- rail --------
             loader
             fresh
"""
from __future__ import annotations

import math

from lazydash.scene import (BLOCK_SIZE, GANTRY_HOME, GANTRY_TYPE, Arm, Block, Pose, Scene, face_grasps, r, rpy_matrix,
                            with_symmetric_grasps)
from lazydash.scenarios.lab_inspection import BASE, BASE_X, RADIUS, RAIL_TOP, RAIL_Y, _container

RACKS = ("keep", "image", "discard")
HALF = BLOCK_SIZE / 2
LANE = 0.30                    # containers and stands: this far from the middle, where only one gantry reaches
PITCH = 0.12                   # between the containers of one gantry, and between places in a rack
STAND_PITCH = 0.18             # between the stands of one gantry, for an arm next to its gripper
RIM = 0.010                    # the containers are shallow: the gripper holds a culture above the rim
STAND_Y, STAND_TOP, STAND = 0.46, 0.10, 0.021   # stands: so high that a hand fits in from the side; half width
SPOTS = (0.06, 0.05)           # parked lids: distance from the middle in x, half their spacing in y
SPOT = 0.004                   # half size of a spot
ARM_Y, ARM_Z = 1.05, 0.02      # the arms, 2 cm above the bench as in the paper's scenes
GUARD_Y, GUARD_TOP = 0.66, 1.10  # panels above the rails, clear of the gantries' beams
RACK_R = 0.55                  # from an arm's base to its racks
REACH = 0.80                   # from a robot's base: the arms get to the stands, but not to lids or containers
ROW, STEP = 0.10, 0.04         # deep racks: the back row is this much further away and higher
CABINET = (0.14, 0.03, 0.24)   # deep racks: width of a column, depth beyond the places, height below the roof
MEET_Y = 0.22                  # where a culture changes gantries: this far from the lids
LIFT = 0.17                    # a gantry waits this high over a stand, above an arm that reaches in


def _grasps() -> list[dict]:
    """From above in the four quarter turns, for the gantries; from the four sides with the fingers
    level, for the arms, which reach in under the rail."""
    out = []
    for g in with_symmetric_grasps(face_grasps()):
        if g["name"].startswith("top"):
            out.append({**g, "approach_translation": [r(g["translation"][0] + LIFT), 0.0, 0.0]})
        elif g["name"].startswith("side") and abs(rpy_matrix(g["rpy"])[1][2]) < 0.1:  # fingers open along the flange's y
            out.append(g)
    return out


def _stand(scene: Scene, label: str, x: float, y: float, row: int = 0) -> list[float]:
    """A post for one culture. Returns where the culture's centre is."""
    top = STAND_TOP + row * STEP
    scene.add_box(label, (x - STAND, y - STAND), (x + STAND, y + STAND), top=top, cell=2 * STAND)
    return [x, y, top + HALF]


def _cabinet(scene: Scene, label: str, axis: int, side: int, front: float, columns: list[float]):
    """Walls and a roof around the places of a deep rack: columns next to each other, open towards the arm.
    It goes back along `axis` (0: x, 1: y) in direction `side`, from the front row's coordinate `front`."""
    width, margin, height = CABINET
    depth = sorted((front - side * margin, front + side * (ROW + margin)))
    edges = [columns[0] - width / 2] + [c + width / 2 for c in columns]

    def board(name, across, z):
        lo, hi = [0.0, 0.0, z[0]], [0.0, 0.0, z[1]]
        lo[axis], hi[axis] = depth
        lo[1 - axis], hi[1 - axis] = across
        scene.add_board(f"{label}_{name}", lo, hi, tolerance=0.006)

    for i, e in enumerate(edges):
        board(f"wall_{i}", (e - 0.005, e + 0.005), (0.0, height))
    board("roof", (edges[0] - 0.005, edges[-1] + 0.005), (height, height + 0.01))


def make_lab_exchange(num_containers: int = 2, transfers: int = 0, deep_racks: bool = False) -> Scene:
    """Containers alternate between the two gantries; their old cultures go to keep, image and discard in turn
    (deep racks: keep and discard). With one transfer the culture of container 0 moves to container 1, with two
    these swap."""
    if not 1 <= num_containers <= 4:
        raise ValueError("1 to 4 containers fit")
    if not 0 <= transfers <= 2 or (transfers and num_containers < 2):
        raise ValueError("0 to 2 transfers, between at least two containers")
    scene = Scene(name=f"lab-exchange-{num_containers}containers" + ["", "-1transfer", "-2transfers"][transfers]
                  + ("-deep" if deep_racks else ""),
                  workspace_min=[-0.95, -1.90, -0.1], workspace_max=[0.95, 1.90, 1.6],
                  params={"planning_padding": 0.002, "robot_range": REACH,
                          "handover_max_base_distance": 0.0},  # none is possible: a gantry only holds from above
                  grasps=_grasps(),
                  source={"generator": "lazydash.scenarios.lab_exchange", "containers": num_containers,
                          **({"transfers": transfers} if transfers else {}), **({"deep_racks": True} if deep_racks else {})})
    for x, yaw in ((-BASE_X, 0.0), (BASE_X, math.pi)):
        scene.arms.append(Arm(f"gantry_{len(scene.arms)}", [x, 0.0, 0.0], yaw, list(GANTRY_HOME), "gantry", GANTRY_TYPE))
    # Turned to their racks, so that an idle arm does not hang over the deck.
    scene.arms += [Arm("loader", [0.0, -ARM_Y, ARM_Z], -math.pi / 2), Arm("unloader", [0.0, ARM_Y, ARM_Z], math.pi / 2)]

    scene.add_slab("deck", (-0.60, -0.61), (0.60, 0.61), top=0.0, bottom=-0.02)
    for name, side in (("front", -1), ("back", 1)):
        lo, hi = sorted((side * 0.75, side * 1.85))
        scene.add_slab(f"bench_{name}", (-0.75, lo), (0.75, hi), top=0.0, bottom=-0.02)
        y = side * RAIL_Y
        scene.add_board(f"rail_{name}", (-0.67, y - 0.02, RAIL_TOP - 0.03), (0.67, y + 0.02, RAIL_TOP))
        for end, x in (("left", -0.65), ("right", 0.65)):
            scene.add_board(f"leg_{name}_{end}", (x - 0.02, y - 0.02, -0.02), (x + 0.02, y + 0.02, RAIL_TOP - 0.03))
        # The guard keeps the arms out of the gantries' way: they reach in below the rail only.
        y = side * GUARD_Y
        scene.add_board(f"guard_{name}", (-0.67, y - 0.005, RAIL_TOP), (0.67, y + 0.005, GUARD_TOP), tolerance=0.02)

    def lane(k):  # -1: the first gantry's side
        return -1 if k % 2 == 0 else 1

    lanes = [[k for k in range(num_containers) if lane(k) == side] for side in (-1, 1)]
    names = ("keep", "discard") if deep_racks else RACKS
    filled = dict.fromkeys(names, 0)

    def output(rack: str) -> tuple[float, float, int]:  # the next place: x, y, row
        i, row = divmod(filled[rack], 2) if deep_racks else (filled[rack], 0)
        filled[rack] += 1
        far, along = RACK_R + row * ROW, i * PITCH
        return {"keep": (-far, ARM_Y + along, row), "discard": (far, ARM_Y + along, row),
                "image": (along, ARM_Y + far, row)}[rack]

    # Which container each old culture goes to, if it stays; the other containers get a fresh one.
    moves = {0: 1, 1: 0} if transfers == 2 else {0: 1} if transfers else {}
    fresh_for = [k for k in range(num_containers) if k not in moves.values()]
    leaving = [k for k in range(num_containers) if k not in moves]

    def container(k: int) -> tuple[float, float, float]:  # x and y, and its place in the row, from the middle
        own = lanes[k % 2]
        row = own.index(k) - (len(own) - 1) / 2
        return lane(k) * LANE, row * PITCH, row

    def turned(x: float, y: float, z: float) -> list[Pose]:
        return [Pose([x, y, z], [0.0, 0.0, r(q * math.pi / 2)]) for q in range(4)]

    def region(block: int, centre, half: float):
        scene.placement_regions.append({"min": [r(centre[0] - half), r(centre[1] - half), r(centre[2])],
                                        "max": [r(centre[0] + half), r(centre[1] + half), r(centre[2])],
                                        "yaw": [0.0, 0.0], "object": block})

    columns = (len(fresh_for) + 1) // 2 if deep_racks else len(fresh_for)
    fresh_x = [(c - (columns - 1) / 2) * (CABINET[0] if deep_racks else PITCH) for c in range(columns)]
    if deep_racks:
        if fresh_for:
            _cabinet(scene, "cabinet_fresh", 1, -1, -ARM_Y - RACK_R, fresh_x)
        for rack, side in list(zip(names, (-1, 1)))[:len(leaving)]:
            _cabinet(scene, f"cabinet_{rack}", 0, side, side * RACK_R, [ARM_Y])

    for k in range(num_containers):
        side, (x, y, row) = lane(k), container(k)
        stand_x = side * (LANE + row * STAND_PITCH)
        _container(scene, f"container_{k}", x, y, top=BASE + RIM)
        inside, on_top = Pose([x, y, BASE + HALF]), Pose([x, y, BASE + 3 * HALF])

        scene.blocks.append(Block(f"lid_{k}", on_top, [on_top], RADIUS))
        for dy in (-SPOTS[1], SPOTS[1]):
            region(len(scene.blocks) - 1, (side * SPOTS[0], dy, HALF), SPOT)

        if k in moves:
            to = container(moves[k])
            scene.blocks.append(Block(f"move_{k}", inside, turned(to[0], to[1], BASE + HALF), RADIUS))
            region(len(scene.blocks) - 1, (0.0, MEET_Y * (1 - 2 * k), HALF), SPOT)
        else:
            rack = names[leaving.index(k) % len(names)]
            i = filled[rack]
            place = _stand(scene, f"rack_{rack}_{i}", *output(rack))
            scene.blocks.append(Block(f"{rack}_{k}", inside, turned(*place), RADIUS))
            region(len(scene.blocks) - 1, _stand(scene, f"out_{k}", stand_x, STAND_Y), SPOT / 2)

        if k in fresh_for:
            # A fresh culture has its back to the deck: the side that faces the loader now also does on the stand.
            i = fresh_for.index(k)
            column, row = divmod(i, 2) if deep_racks else (i, 0)
            fresh = _stand(scene, f"rack_fresh_{k}", fresh_x[column], -ARM_Y - RACK_R - row * ROW, row)
            scene.blocks.append(Block(f"fresh_{k}", Pose(fresh, [0.0, 0.0, r(math.pi)]), turned(x, y, BASE + HALF), RADIUS))
            region(len(scene.blocks) - 1, _stand(scene, f"in_{k}", stand_x, -STAND_Y), SPOT / 2)
    return scene
