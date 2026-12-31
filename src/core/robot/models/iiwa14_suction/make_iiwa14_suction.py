"""Write the model of a KUKA LBR iiwa 14 with a suction tool, as in the SMART paper:
iiwa14_suction.urdf (meshes, for verification and display), iiwa14_suction_spherized.urdf
(spheres, for planning), iiwa14_suction.srdf and, with --meshes, meshes/*.stl.

  python src/core/robot/models/iiwa14_suction/make_iiwa14_suction.py [--meshes path/to/mujoco_menagerie/kuka_iiwa_14]

Kinematics, spheres and meshes are those of the MuJoCo Menagerie. Its spheres leave parts of
the base and of link 1 out, so these have more here; with 10 mm of padding, all spheres
together contain the whole arm (checked by --check). The tool is a cylinder as wide as the
flange that holds a cube by the middle of one face. z of `tool_tip` points out of it.
"""
import argparse
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAME = "iiwa14_suction"
FLANGE = 0.045              # link 7 to the flange
TOOL_RADIUS = 0.0315        # as the flange
TOOL_LENGTH = 0.07          # so that an arm that takes a cube keeps clear of it with its flange
GREY, LIGHT, BLACK, ORANGE, RED = "0.7 0.7 0.7 1", "0.6 0.6 0.6 1", "0.1 0.1 0.1 1", "1 0.4235 0.0392 1", "0.8 0.05 0.05 1"

# link -> [(mesh, colour)]
MESHES = {
    "iiwa_link_0": [("link_0", GREY)],
    "iiwa_link_1": [("link_1", GREY)],
    "iiwa_link_2": [("link_2_orange", ORANGE), ("link_2_grey", GREY)],
    "iiwa_link_3": [("link_3", GREY), ("band", LIGHT), ("kuka", BLACK)],
    "iiwa_link_4": [("link_4_orange", ORANGE), ("link_4_grey", GREY)],
    "iiwa_link_5": [("link_5", GREY), ("band", LIGHT), ("kuka", BLACK)],
    "iiwa_link_6": [("link_6_orange", ORANGE), ("link_6_grey", GREY)],
    "iiwa_link_7": [("link_7", GREY)],
}


def ring(radius, z, n, r, phase=0.0):
    return [(radius * math.cos(phase + 2 * math.pi * i / n), radius * math.sin(phase + 2 * math.pi * i / n), z, r) for i in range(n)]


SPHERES = {  # link -> [(x, y, z, radius)]
    # The base reaches less than 2 cm below its mounting plane, where a pedestal can begin.
    "iiwa_link_0": ring(0.08, 0.035, 10, 0.055) + [(-0.095, 0.04, 0.035, 0.055), (-0.095, -0.04, 0.035, 0.055),
                                                  (-0.085, 0.02, 0.102, 0.067), (-0.085, -0.02, 0.102, 0.067), (0, 0, 0.105, 0.095)],
    "iiwa_link_1": [(0, 0, -0.0005, 0.08), (0.01, -0.025, 0.0425, 0.075), (-0.01, -0.025, 0.0425, 0.075),
                    (0.01, -0.045, 0.1025, 0.07), (-0.01, -0.045, 0.1025, 0.07), (0, -0.045, 0.155, 0.07)],
    "iiwa_link_2": [(0, 0, -0.01, 0.095), (0, 0, 0.045, 0.09), (-0.01, 0.04, 0.054, 0.07), (-0.01, 0.09, 0.04, 0.065),
                    (-0.01, 0.13, 0.02, 0.065), (0.01, 0.04, 0.054, 0.07), (0.01, 0.09, 0.04, 0.065),
                    (0.01, 0.13, 0.02, 0.065), (0, 0.18, 0, 0.075)],
    "iiwa_link_3": [(0, 0, 0.0355, 0.075), (0.01, 0.023, 0.0855, 0.06), (0.01, 0.048, 0.1255, 0.055), (0.01, 0.056, 0.1755, 0.06),
                    (-0.01, 0.023, 0.0855, 0.06), (-0.01, 0.048, 0.1255, 0.055), (-0.01, 0.056, 0.1755, 0.06),
                    (0, 0.045, 0.2155, 0.075), (0, 0, 0.2155, 0.075)],
    "iiwa_link_4": [(0, 0.01, 0.046, 0.078), (0.01, 0.06, 0.052, 0.06), (0.01, 0.12, 0.034, 0.065), (-0.01, 0.06, 0.052, 0.06),
                    (-0.01, 0.12, 0.034, 0.065), (0, 0.184, 0, 0.075)],
    "iiwa_link_5": [(0, 0, 0.0335, 0.075), (-0.012, 0.031, 0.0755, 0.05), (0.012, 0.031, 0.0755, 0.05), (-0.012, 0.06, 0.1155, 0.04),
                    (0.012, 0.06, 0.1155, 0.04), (-0.01, 0.065, 0.1655, 0.04), (0.01, 0.065, 0.1655, 0.04),
                    (-0.012, 0.065, 0.1855, 0.035), (0.012, 0.065, 0.1855, 0.035)],
    "iiwa_link_6": [(0, 0, -0.059, 0.055), (0, -0.03, 0.011, 0.065), (0, 0, 0, 0.08)],
    "iiwa_link_7": [(0, 0, 0.001, 0.06)],
    # Nothing beyond the tip: another tool can hold the opposite face of the cube.
    "suction_tool": [(0, 0, 0.0, 0.034), (0, 0, 0.0185, 0.0315), (0, 0, 0.0385, 0.0315)] + ring(0.0205, 0.059, 6, 0.011) +
                    [(0, 0, 0.054, 0.016)],
}
RX, RZX = f"{math.pi / 2:.12g} 0 0", f"{math.pi / 2:.12g} 0 {math.pi:.12g}"
# (name, parent, child, xyz, rpy, limit); no limit: fixed
JOINTS = [
    ("iiwa_joint_1", "iiwa_link_0", "iiwa_link_1", (0, 0, 0.1575), "0 0 0", 2.96706),
    ("iiwa_joint_2", "iiwa_link_1", "iiwa_link_2", (0, 0, 0.2025), RZX, 2.0944),
    ("iiwa_joint_3", "iiwa_link_2", "iiwa_link_3", (0, 0.2045, 0), RZX, 2.96706),
    ("iiwa_joint_4", "iiwa_link_3", "iiwa_link_4", (0, 0, 0.2155), RX, 2.0944),
    ("iiwa_joint_5", "iiwa_link_4", "iiwa_link_5", (0, 0.1845, 0), RZX, 2.96706),
    ("iiwa_joint_6", "iiwa_link_5", "iiwa_link_6", (0, 0, 0.2155), RX, 2.0944),
    ("iiwa_joint_7", "iiwa_link_6", "iiwa_link_7", (0, 0.081, 0), RZX, 3.05433),
    ("iiwa_joint_ee", "iiwa_link_7", "tool0", (0, 0, FLANGE), "0 0 0", None),
    ("tool_joint", "tool0", "suction_tool", (0, 0, 0), "0 0 0", None),
    ("tool_tip_joint", "suction_tool", "tool_tip", (0, 0, TOOL_LENGTH), "0 0 0", None),
]
LINKS = [JOINTS[0][1]] + [j[2] for j in JOINTS]
# Pairs that cannot meet within the joint limits although their spheres do: neighbours, and
# neighbours but one, as in the Menagerie's model.
APART = [(LINKS[i], LINKS[i + 1]) for i in range(7)] + [
    ("iiwa_link_0", "iiwa_link_2"), ("iiwa_link_0", "iiwa_link_3"), ("iiwa_link_1", "iiwa_link_3"), ("iiwa_link_3", "iiwa_link_5"),
    ("iiwa_link_4", "iiwa_link_7"), ("iiwa_link_5", "iiwa_link_7"), ("iiwa_link_6", "suction_tool"), ("iiwa_link_7", "suction_tool")]


def num(values):
    return " ".join(f"{v:.6g}" for v in values)


def element(parent, tag, **attributes):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attributes.items()})


def shape(link, tag, geometry, attributes, xyz=None, colour=None):
    e = element(link, tag)
    if xyz is not None:
        element(e, "origin", xyz=num(xyz), rpy="0 0 0")
    element(element(e, "geometry"), geometry, **attributes)
    if colour:
        element(element(e, "material", name=f"rgba {colour}"), "color", rgba=colour)


def urdf(name, spheres):
    robot = ET.Element("robot", name=name)
    robot.append(ET.Comment(" Written by make_iiwa14_suction.py. "))
    tool = dict(radius=TOOL_RADIUS, length=TOOL_LENGTH)
    for name in LINKS:
        link = element(robot, "link", name=name)
        for mesh, colour in MESHES.get(name, []):
            shape(link, "visual", "mesh", dict(filename=f"meshes/{mesh}.stl"), colour=colour)
        if name == "suction_tool":
            shape(link, "visual", "cylinder", tool, (0, 0, TOOL_LENGTH / 2), RED)
        if spheres:
            for x, y, z, r in SPHERES.get(name, []):
                shape(link, "collision", "sphere", dict(radius=f"{r:.6g}"), (x, y, z))
            continue
        for mesh, _ in MESHES.get(name, []):
            shape(link, "collision", "mesh", dict(filename=f"meshes/{mesh}.stl"))
        if name == "suction_tool":
            shape(link, "collision", "cylinder", tool, (0, 0, TOOL_LENGTH / 2))
    for name, parent, child, xyz, rpy, limit in JOINTS:
        joint = element(robot, "joint", name=name, type="fixed" if limit is None else "revolute")
        element(joint, "parent", link=parent)
        element(joint, "child", link=child)
        element(joint, "origin", xyz=num(xyz), rpy=rpy)
        if limit is not None:
            element(joint, "axis", xyz="0 0 1")
            element(joint, "limit", lower=-limit, upper=limit, velocity=1, effort=100)
    return robot


def srdf():
    robot = ET.Element("robot", name=NAME)
    for a, b in APART:
        element(robot, "disable_collisions", link1=a, link2=b, reason="Adjacent")
    return robot


def read_obj(path):
    vertices, triangles = [], []
    for line in open(path):
        if line.startswith("v "):
            vertices.append(tuple(float(v) for v in line.split()[1:4]))
        elif line.startswith("f "):
            corners = [int(v.split("/")[0]) - 1 for v in line.split()[1:]]
            triangles += [(corners[0], corners[k], corners[k + 1]) for k in range(1, len(corners) - 1)]
    return vertices, triangles


def write_stl(path, vertices, triangles):
    out = [bytes(80), struct.pack("<I", len(triangles))]
    for t in triangles:
        a, b, c = (vertices[i] for i in t)
        u, v = [b[i] - a[i] for i in range(3)], [c[i] - a[i] for i in range(3)]
        n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
        length = math.sqrt(sum(x * x for x in n)) or 1.0
        out.append(struct.pack("<12fH", *(x / length for x in n), *a, *b, *c, 0))
    path.write_bytes(b"".join(out))


def check(samples=60):
    """How far the meshes reach out of the spheres, and how often links that may collide do."""
    import numpy as np
    rng = np.random.default_rng(0)

    def rotation(rpy):
        (cr, sr), (cp, sp), (cy, sy) = [(math.cos(float(a)), math.sin(float(a))) for a in rpy.split()]
        return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])

    points = {}
    for link, meshes in MESHES.items():
        parts = []
        for mesh, _ in meshes:
            data = np.frombuffer((HERE / "meshes" / f"{mesh}.stl").read_bytes()[84:], dtype=np.dtype([("f", "<12f4"), ("n", "<u2")]))["f"]
            corners = data[:, 3:].reshape(-1, 3, 3).astype(float)
            parts += [corners.reshape(-1, 3), corners.mean(axis=1)]
        p = np.vstack(parts)
        points[link] = p[rng.permutation(len(p))[:3000]]
    t = np.linspace(0, 2 * math.pi, 48, endpoint=False)
    points["suction_tool"] = np.vstack([np.c_[r * np.cos(t), r * np.sin(t), np.full_like(t, z)] for r in (0.01, 0.02, TOOL_RADIUS)
                                        for z in np.linspace(0, TOOL_LENGTH, 6)])
    worst, meet = {}, {}
    for k in range(40 * samples):
        R, p, placed = np.eye(3), np.zeros(3), {LINKS[0]: (np.eye(3), np.zeros(3))}
        for _, parent, child, xyz, rpy, limit in JOINTS:
            R, p = placed[parent]
            p = p + R @ np.array(xyz)
            a = rng.uniform(-limit, limit) if limit else 0.0
            R = R @ rotation(rpy) @ rotation(f"0 0 {a}")
            placed[child] = (R, p)
        balls = {l: np.c_[np.array(s)[:, :3] @ placed[l][0].T + placed[l][1], np.array(s)[:, 3]] for l, s in SPHERES.items()}
        names = list(balls)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                gap = np.linalg.norm(balls[a][:, None, :3] - balls[b][None, :, :3], axis=2) - balls[a][:, None, 3] - balls[b][None, :, 3]
                meet[a, b] = meet.get((a, b), 0) + (gap.min() < 0.02)  # with 10 mm of padding each
        if k < samples:
            every = np.vstack(list(balls.values()))
            for link, v in points.items():
                w = v @ placed[link][0].T + placed[link][1]
                out = np.min(np.linalg.norm(w[:, None] - every[None, :, :3], axis=2) - every[None, :, 3], axis=1)
                if out.max() > worst.get(link, (-1.0,))[0]:
                    worst[link] = (out.max(), np.round(v[out.argmax()], 3).tolist())
    for link, (d, at) in worst.items():
        print(f"{link}: the surface is at most {1000 * d:.1f} mm outside the spheres, at {at}")
    disabled = {frozenset(p) for p in APART}
    for (a, b), n in sorted(meet.items(), key=lambda x: -x[1]):
        if n:
            print(f"{a} - {b}: {100 * n / (40 * samples):.1f} % of random configurations{' (not checked)' if frozenset((a, b)) in disabled else ''}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--meshes", type=Path, help="convert the meshes of this model folder of the MuJoCo Menagerie")
    ap.add_argument("--check", action="store_true", help="only compare the spheres with the meshes (needs numpy)")
    args = ap.parse_args()
    if args.check:
        check()
        raise SystemExit
    if args.meshes:
        (HERE / "meshes").mkdir(exist_ok=True)
        for mesh in sorted({m for parts in MESHES.values() for m, _ in parts}):
            write_stl(HERE / "meshes" / f"{mesh}.stl", *read_obj(args.meshes / "assets" / f"{mesh}.obj"))
    for name, root in [(f"{NAME}.urdf", urdf(NAME, False)), (f"{NAME}_spherized.urdf", urdf(f"{NAME}_spherized", True)),
                       (f"{NAME}.srdf", srdf())]:
        ET.indent(root)
        text = '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n"
        (HERE / name).write_text(text, encoding="utf-8", newline="\n")
        print(HERE / name)
