"""Check a plan (what the solvers write with --out) against its scene, for any of the planners and without
their code: where arms and objects start and end, joint limits, speed, objects that no arm ever picks up or
that move while no arm holds them, and objects that overlap. The planners check all other collisions
themselves, on the exact meshes.

  python3 experiments/check_plan.py SCENE RESULT
"""
from __future__ import annotations

import json
import sys

import numpy as np

from run_trials import STEPS_PER_SECOND

VMAX = 1.0  # rad/s of a joint, m/s of a gantry axis


def problems(scene: dict, result: dict) -> list[str]:
    """What is wrong with the plan, one line each."""
    if not result["success"]:
        return ["not solved"]
    if result["resolution"] != STEPS_PER_SECOND:
        return [f"{result['resolution']} timesteps per second"]
    arms, objects, found = scene["robots"], scene["lazydash"]["objects"], []
    stride, end = result["lazydash"]["stride"], result["lazydash"]["stats"]["makespan"]
    t = np.minimum(np.arange(-(-end // stride) + 1) * stride, end)  # the file keeps the last timestep, too
    paths = [np.asarray(r["path"], float) for r in result["robots"]]
    names = [r["name"] for r in (*arms, *objects)]
    if len(paths) != len(names) or any(len(p) != len(t) for p in paths):
        return ["a path is missing or does not last until the makespan"]

    for name, arm, q in zip(names, arms, paths):
        low, high = (np.asarray(arm["joint_limits"][k], float) for k in ("lower", "upper"))
        if np.abs(q[0] - arm["start"]).max() > 1e-6:
            found.append(f"{name} does not begin at its start")
        if (q < low - 1e-6).any() or (q > high + 1e-6).any():
            found.append(f"{name} leaves its joint limits")
        for k in (1, 2, 4, 8, 16, 32):  # moves begin and end on whole timesteps: allow one more than there are
            if k < len(t):
                moved = np.abs(q[k:] - q[:-k]).max(axis=1) * STEPS_PER_SECOND / VMAX
                if (moved > 1.001 * (t[k:] - t[:-k] + 1)).any():
                    found.append(f"{name} is too fast")
                    break

    timeline = result["lazydash"]["timeline"]
    picked = {e["object"] for e in timeline if e["holding"]}
    held = np.zeros((len(objects), len(t)), bool)
    for e in timeline:
        if e["object"] >= 0 and (e["holding"] or e["kind"] == "stage"):
            held[e["object"], (t >= e["start"] - stride) & (t <= e["end"] + stride)] = True
    at = np.stack(paths[len(arms):])
    for o, spec in enumerate(objects):
        if np.linalg.norm(at[o, 0] - spec["start"]["position"]) > 1e-4:
            found.append(f"{spec['name']} does not begin at its start")
        if min(np.linalg.norm(at[o, -1] - goal["position"]) for goal in spec["goals"]) > 1e-3:
            found.append(f"{spec['name']} does not end at a goal")
        if o not in picked:  # in Lab inspection, an object's goal is its start
            found.append(f"{spec['name']} is never picked up")
        moves = np.linalg.norm(np.diff(at[o], axis=0), axis=1) > 1e-6
        if (moves & ~(held[o, :-1] | held[o, 1:])).any():
            found.append(f"{spec['name']} moves while no arm holds it")
    half = np.array([min(spec["shape"]["size"]) / 2 for spec in objects])
    for o in range(len(objects) - 1):
        gap = np.linalg.norm(at[o + 1:] - at[o], axis=2).min(axis=1) - half[o + 1:] - half[o]
        found += [f"{objects[o]['name']} and {objects[o + 1 + k]['name']} overlap" for k in np.nonzero(gap < -1e-3)[0]]
    return found


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    scene_file, result_file = (json.load(open(path, encoding="utf-8")) for path in sys.argv[1:])
    wrong = problems(scene_file, result_file)
    print("\n".join(wrong) or "no problem found")
    sys.exit(bool(wrong))
