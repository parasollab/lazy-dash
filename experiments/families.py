"""The scenarios of the benchmarks: scenes in scenes/paper and extra that differ only in size."""
from __future__ import annotations

import re
from pathlib import Path

from run_trials import ROOT

EIGHT_ROBOTS = (4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32, 34, 36, 40)
PACKING, DEPALLETIZE, ASSEMBLY = (2, 4, 6, 8, 12, 16), (3, 6, 9, 12, 15, 18), (1, 2, 3, 4, 5, 6)

# Id: label, name of the scenes, sizes, and whether objects can be in each other's way, which SMART's
# paper rules out (its Condition 3).
FAMILIES = {
    "sorting-2robots": ("Sorting: 2 robots", "sorting-2robots-{}objects", (2, 4, 6, 8, 10, 12, 14, 16), False),
    "sorting-4robots": ("Sorting: 4 robots", "sorting-4robots-{}objects",
                        (4, 6, 8, 10, 12, 14, 16, 20, 24, 32, 36, 40, 80), False),
    "sorting-9robots": ("Sorting: 9 robots", "sorting-9robots-{}objects",
                        (4, 8, 16, 20, 24, 32, 36, 40, 50, 60, 70, 80, 100, 120), False),
    "sorting-16robots": ("Sorting: 16 robots", "sorting-16robots-{}objects",
                         (4, 8, 12, 16, 20, 24, 32, 36, 40, 60, 80, 100, 120), False),
    "wall-5robots-1wall": ("Wall: 5 robots / 1 wall", "wall-5robots-1wall-{}objects", (4, 6, 8, 10), False),
    "wall-5robots-3walls": ("Wall: 5 robots / 3 walls", "wall-5robots-3walls-{}objects", (4, 6, 8, 10), False),
    "wall-2walls": ("Wall: 8 robots / 2 walls", "wall-2walls-{}objects", EIGHT_ROBOTS, False),
    "wall-4walls": ("Wall: 8 robots / 4 walls", "wall-4walls-{}objects", EIGHT_ROBOTS, False),
    "wall-6walls": ("Wall: 8 robots / 6 walls", "wall-6walls-{}objects", EIGHT_ROBOTS, False),
    "shelf-wall-2robots": ("Shelf-wall: 2 robots / 2 shelves", "shelf-wall-2robots-{}objects",
                           (4, 8, 12, 16, 20, 24, 28, 32), True),
    "shelf-wall-4robots": ("Shelf-wall: 4 robots / 4 shelves", "shelf-wall-4robots-{}objects",
                           (4, 8, 12, 16, 20, 24, 28, 32), True),
    "stocking-2layers": ("Stocking: 2 robots / 2 layers", "stocking-2layers-{}objects",
                         (4, 8, 12, 16, 20, 24, 28), True),
    "stocking-3layers": ("Stocking: 2 robots / 3 layers", "stocking-3layers-{}objects", (3, 6, 9, 12, 15, 18), True),
    "lab": ("Lab inspection: 2 gantries (containers)", "lab-inspection-{}containers",
            (2, 4, 6, 8, 12, 16, 24, 32, 44), True),
    # Not in the paper.
    "lab-exchange": ("Lab exchange: 2 gantries, 2 arms (containers)", "lab-exchange-{}containers", (1, 2, 3, 4), True),
    "lab-exchange-deep": ("Lab exchange: one transfer, deep racks (containers)",
                          "lab-exchange-{}containers-1transfer-deep", (2, 3, 4), True),
    "ring": ("Ring: 6 robots", "ring-6-{}", (6, 12, 18, 24), False),
    "ring-bays": ("Ring: 6 robots / walls", "ring-6-{}-bays", (6, 12, 18, 24), False),
    "ring-stack2": ("Ring: 6 robots / towers of 2", "ring-6-{}-stack2", (2, 4, 6, 12, 24), True),
    "ring-stack3": ("Ring: 6 robots / towers of 3", "ring-6-{}-stack3", (3, 6, 9, 18), True),
    "ring-bays-stack2": ("Ring: 6 robots / walls, towers of 2", "ring-6-{}-bays-stack2", (2, 4, 6, 12, 24), True),
    "ring-bays-stack3": ("Ring: 6 robots / walls, towers of 3", "ring-6-{}-bays-stack3", (3, 6, 9, 18), True),
    "packing": ("Packing: 2 robots", "packing-{}", PACKING, True),
    "packing-4robots": ("Packing: 4 robots", "packing-4robots-{}", PACKING, True),
    "packing-6robots": ("Packing: 6 robots", "packing-6robots-{}", PACKING, True),
    "depalletize-2robots": ("Depalletize: 2 robots", "depalletize-2robots-{}", DEPALLETIZE, True),
    "depalletize": ("Depalletize: 3 robots", "depalletize-{}", DEPALLETIZE, True),
    "depalletize-4robots": ("Depalletize: 4 robots", "depalletize-4robots-{}", DEPALLETIZE, True),
    "assembly-2robots": ("Assembly: 2 robots (stacks of 3)", "assembly-2robots-{}", ASSEMBLY, True),
    "assembly-3robots": ("Assembly: 3 robots (stacks of 3)", "assembly-3robots-{}", ASSEMBLY, True),
    "assembly": ("Assembly: 4 robots (stacks of 3)", "assembly-{}", ASSEMBLY, True),
}


def scene_file(family: str, size: int) -> Path:
    name = FAMILIES[family][1].format(size)
    files = [ROOT / "scenes" / "paper" / f"{name}.json",
             *(ROOT / "scenes" / "extra").glob(f"*/{name}*.json")]
    found = [f for f in files if f.exists() and family_of(f.stem) == (family, size)]
    if len(found) != 1:
        raise SystemExit(f"{len(found)} scenes {name} in scenes/paper and extra")
    return found[0]


def family_of(scene: str) -> tuple[str, int] | None:
    """Id and size of a scene's family, by the scene's name; that may end in a seed (-s0)."""
    for family, (_, name, *_) in FAMILIES.items():
        if m := re.fullmatch(name.replace("{}", r"(\d+)") + r"(-s\d+)?", scene):
            return family, int(m[1])
    return None
