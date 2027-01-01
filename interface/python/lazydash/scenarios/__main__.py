"""Write scene files.

  python -m lazydash.scenarios sorting --arms 4 --blocks 8 --seed 0 -o out.json
  python -m lazydash.scenarios set-grasps scene.json --set faces -o my-scenes
  python -m lazydash.scenarios extra scenes
  python -m lazydash.scenarios dash results/scenes/dash
  python -m lazydash.scenarios smart results/scenes/smart
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from lazydash.scenarios import dash_paper, smart_paper
from lazydash.scenarios.lab_exchange import make_lab_exchange
from lazydash.scenarios.lab_inspection import make_lab_inspection
from lazydash.scenarios.ring import make_ring
from lazydash.scenarios.sorting import make_sorting
from lazydash.scenarios.wall import make_wall
from lazydash.scenarios.workcell import make_assembly, make_depalletize, make_packing
from lazydash.scene import face_grasps


def extra_scenes():
    """The extra benchmark: (folder, scene), in growing sizes. Ring cell: plain, with bay walls, with
    towers of 2 and 3, and with both; three workcells, each with three numbers of arms; Lab inspection and
    Lab exchange. And what experiments/compare_methods.py needs beyond the paper's files: Wall with 5 arms,
    and Sorting with 12 and 14 blocks."""
    scenes = {
        "ring": [make_ring(6, n) for n in (6, 12, 18, 24)] + [make_ring(6, n, bays=True) for n in (6, 12, 18, 24)]
        + [make_ring(6, n, bays=bays, stack=2) for bays in (False, True) for n in (2, 4, 6, 12, 24)]
        + [make_ring(6, n, bays=bays, stack=3) for bays in (False, True) for n in (3, 6, 9, 18)],
        "workcell": [make_packing(n, num_arms=arms) for arms in (2, 4, 6) for n in (2, 4, 6, 8, 12, 16)]
        + [make_depalletize(n, num_arms=arms) for arms in (2, 3, 4) for n in (3, 6, 9, 12, 15, 18)]
        + [make_assembly(n, num_arms=arms) for arms in (2, 3, 4) for n in (1, 2, 3, 4, 5, 6)],
        "lab": [make_lab_inspection(n) for n in (2, 4, 6, 8, 12, 16, 24, 32, 44)]
        + [make_lab_exchange(n) for n in (1, 2, 3, 4)] + [make_lab_exchange(n, 1, deep_racks=True) for n in (2, 3, 4)],
        "wall": [make_wall(walls, n, num_arms=5) for walls in (1, 3) for n in (4, 6, 8, 10)],
        "sorting": [make_sorting(4, n) for n in (12, 14)],
    }
    return [(folder, scene) for folder, group in scenes.items() for scene in group]


def set_grasps(paths, grasp_set, out_dir):
    """Copies of scene files with another grasp set, at each scene's grasp depth."""
    out_dir.mkdir(parents=True, exist_ok=True)
    for path in paths:
        scene = json.loads(path.read_text(encoding="utf-8"))
        ld = scene["lazydash"]
        first = ld["grasps"][0]
        approach = first.get("approach_translation", first["translation"])[0]
        ld["grasps"] = {"faces": face_grasps}[grasp_set](first["translation"][0], approach)
        scene["name"] = f"{scene['name']}-{grasp_set}"
        ld.setdefault("source", {})["grasp_set"] = grasp_set
        out = out_dir / f"{scene['name']}.json"
        with open(out, "w", encoding="utf-8", newline="\n") as f:
            f.write(json.dumps(scene, indent=1) + "\n")
        print(f"{out}: {len(ld['grasps'])} grasps")


def grid(text: str) -> tuple[int, int]:
    """'2x3' -> (2, 3)"""
    along, rows = (int(v) for v in text.split("x"))
    return along, rows


def main():
    ap = argparse.ArgumentParser(prog="python -m lazydash.scenarios")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def add_block_scene(name, arms, blocks, arms_help, text):
        p = sub.add_parser(name, help=text)
        p.add_argument("--arms", type=int, default=arms, help=f"{arms_help} ({arms})")
        p.add_argument("--blocks", type=int, default=blocks, help=f"({blocks})")
        p.add_argument("--seed", type=int, default=0, help="for where the blocks are (0)")
        p.add_argument("-o", "--out", type=Path, required=True)
        p.add_argument("--joint-limits", choices=["paper", "ur5e"], default="paper",
                       help="paper: half a turn either way; ur5e: the real limits")
        p.add_argument("--grasp-symmetry", action="store_true", help="add every grasp with the hand turned by 180 degrees")
        p.add_argument("--grasp-set", choices=["paper", "faces"], default="paper",
                       help="paper: the paper's top and bottom grasps; faces: every face, two finger orientations")
        return p

    add_block_scene("sorting", 4, 4, "4, 9 or 16", "the paper's Sorting")
    w = add_block_scene("wall", 8, 4, "8, or 5 for a smaller version", "the paper's Wall")
    w.add_argument("--walls", type=int, default=2, help="2, 4 or 6; with 5 arms 1 or 3 (2)")
    g = add_block_scene("ring", 6, 12, "an even number, at least 4", "arms around a pillar, blocks bound for the opposite one")
    g.add_argument("--bays", action="store_true", help="a wall between every two neighbouring stations")
    g.add_argument("--stack", type=int, default=1, help="tower height: blocks start stacked, rebuilt in order")
    c = sub.add_parser("workcell", help="packing, depalletizing or an assembly station")
    c.add_argument("kind", choices=["packing", "depalletize", "assembly"])
    c.add_argument("--arms", type=int, help="packing: 2, 4 or 6 (2); depalletize: 2 to 4 (3); assembly: 2 to 4 (4)")
    c.add_argument("--count", type=int, help="up to 16 items per 2 arms (packing), 18 boxes (depalletize) or 6 stacks (assembly)")
    c.add_argument("--seed", type=int, default=0)
    c.add_argument("-o", "--out", type=Path, required=True)
    b = sub.add_parser("lab-inspection", help="the paper's Lab: two gantries inspect specimens in lidded containers")
    b.add_argument("--containers", type=int, default=4, help="up to 52 per module, each with a lid and a specimen")
    b.add_argument("--modules", type=grid, default=(1, 1), metavar="NxM",
                   help="repeat the two gantries and their deck in a grid: N along the rails, M rows")
    b.add_argument("-o", "--out", type=Path, required=True)
    o = sub.add_parser("lab-exchange", help="two gantries and two arms replace recorded cultures by fresh ones")
    o.add_argument("--containers", type=int, default=2, help="1 to 4, each with a lid, a recorded and a fresh culture (2)")
    o.add_argument("--transfers", type=int, default=0, help="cultures that move to a container of the other gantry, 0 to 2 (0)")
    o.add_argument("--deep-racks", action="store_true", help="racks of two rows, the front one in the way of the back one")
    o.add_argument("-o", "--out", type=Path, required=True)
    t = sub.add_parser("set-grasps", help="copy scenes with another grasp set")
    t.add_argument("scenes", nargs="+", type=Path)
    t.add_argument("--set", choices=["faces"], default="faces")
    t.add_argument("-o", "--out-dir", type=Path, required=True)
    e = sub.add_parser("extra", help="the extra benchmark, scenes/extra")
    e.add_argument("dir", type=Path, help="the scenes folder (writes extra/)")
    d = sub.add_parser("dash", help="the scenarios of the DaSH paper, 10 instances each")
    d.add_argument("dir", type=Path)
    m = sub.add_parser("smart", help="the benchmarks of the SMART paper, 20 trials each, and its swap")
    m.add_argument("dir", type=Path)
    args = ap.parse_args()
    try:
        write(args)
    except ValueError as e:  # a scene that does not exist
        raise SystemExit(str(e)) from None


def write(args):
    if args.cmd == "sorting":
        print(make_sorting(args.arms, args.blocks, args.seed, args.joint_limits,
                           args.grasp_symmetry, args.grasp_set).write(args.out))
    elif args.cmd == "wall":
        print(make_wall(args.walls, args.blocks, args.seed, args.joint_limits,
                        args.grasp_symmetry, args.grasp_set, args.arms).write(args.out))
    elif args.cmd == "ring":
        print(make_ring(args.arms, args.blocks, args.seed, args.joint_limits,
                        args.grasp_symmetry, args.grasp_set, args.bays, args.stack).write(args.out))
    elif args.cmd == "workcell":
        make = {"packing": make_packing, "depalletize": make_depalletize, "assembly": make_assembly}[args.kind]
        given = {"num_arms": args.arms} if args.arms else {}
        scene = make(seed=args.seed, **given) if args.count is None else make(args.count, args.seed, **given)
        print(scene.write(args.out))
    elif args.cmd == "lab-inspection":
        print(make_lab_inspection(args.containers, args.modules).write(args.out))
    elif args.cmd == "lab-exchange":
        print(make_lab_exchange(args.containers, args.transfers, args.deep_racks).write(args.out))
    elif args.cmd == "set-grasps":
        set_grasps(args.scenes, args.set, args.out_dir)
    elif args.cmd in ("dash", "smart"):
        paper = {"dash": dash_paper, "smart": smart_paper}[args.cmd]
        print(f"{paper.write_all(args.dir)} scenes in {args.dir}")
    else:
        for folder, scene in extra_scenes():
            print(scene.write(args.dir / "extra" / folder / f"{scene.name}.json"))


if __name__ == "__main__":
    main()
