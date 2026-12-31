"""Write the 3-axis gantry model: gantry_hande.urdf (exact shapes, for verification and
display), gantry_hande_spherized.urdf (spheres, for planning) and gantry_hande.srdf.

  python src/core/robot/models/gantry_hande/make_gantry_hande.py

Base frame: on the deck at the robot's home edge, x into the workspace. The beam (along
y) travels in x, the carriage along the beam in y, the column in z: at joint values
(x, y, z) the gripper's grasp centre is at (x, y, z). The column carries the Hand-e of
the UR5e model (../ur5e_hande), with its link names, and behind it an inspection tool.
"""
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
UR5E = HERE.parent / "ur5e_hande"

HEIGHT = 0.55         # beam centre above the deck
BEAM_X = -0.055       # the beam runs behind the column, so two gantries can face each other
GRASP = 0.15          # flange to grasp centre, as in the paper's grasps
TOOL_X = -0.08        # inspection tool behind the gripper
TOOL_TIP = 0.053      # its tip above the grasp centre: 5 cm above the fingertips
PLATE = GRASP + 0.014 # height of the plate that carries the tool, at the gripper's mount

DARK, GREY, STEEL, ORANGE = "0.25 0.25 0.27 1", "0.55 0.56 0.58 1", "0.75 0.76 0.78 1", "0.95 0.60 0.10 1"

# link -> [(shape, size, centre, colour)]; a cylinder's size is (radius, length) along z
SHAPES = {
    "beam_link": [("box", (0.06, 1.22, 0.06), (BEAM_X, 0, 0), GREY)],
    "carriage_link": [("box", (0.08, 0.08, 0.08), (BEAM_X, 0, 0), DARK)],
    "column_link": [("box", (0.03, 0.03, 0.50), (0, 0, GRASP + 0.25), DARK)],
    "tool_link": [("box", (0.11, 0.03, 0.012), (TOOL_X / 2, 0, PLATE), STEEL),
                  ("cylinder", (0.006, PLATE - TOOL_TIP), (TOOL_X, 0, (PLATE + TOOL_TIP) / 2), ORANGE)],
}


def row(lo, hi, step):
    """Points from lo to hi, at most `step` apart."""
    n = max(1, round((hi - lo) / step + 0.499))
    return [lo + (hi - lo) * i / n for i in range(n + 1)]


SPHERES = {  # link -> [(centre, radius)]
    "beam_link": [((BEAM_X, y, 0), 0.03) for y in row(-0.58, 0.58, 0.03)],
    "carriage_link": [((BEAM_X, 0, 0), 0.04)] + [((BEAM_X + dx, dy, dz), 0.02) for dx in (-0.02, 0.02)
                                                 for dy in (-0.02, 0.02) for dz in (-0.02, 0.02)],
    "column_link": [((0, 0, z), 0.015) for z in row(GRASP + 0.015, GRASP + 0.485, 0.015)],
    "tool_link": [((x, y, PLATE), 0.0075) for x in row(-0.0875, 0.0075, 0.015) for y in (-0.0075, 0.0075)]
                 + [((TOOL_X, 0, z), 0.006) for z in row(TOOL_TIP + 0.006, PLATE, 0.006)],
}
# (name, type, parent, child, xyz, rpy, axis, lower, upper). The x travel of 0.67 m ends
# 12 cm past the middle of a cell whose two gantries stand 1.1 m apart.
JOINTS = [
    ("joint_x", "prismatic", "base_link", "beam_link", (0, 0, HEIGHT), "0 0 0", (1, 0, 0), 0.1, 0.67),
    ("joint_y", "prismatic", "beam_link", "carriage_link", (0, 0, 0), "0 0 0", (0, 1, 0), -0.5, 0.5),
    ("joint_z", "prismatic", "carriage_link", "column_link", (0, 0, -HEIGHT), "0 0 0", (0, 0, 1), 0.0, 0.3),
    ("tool_joint", "fixed", "column_link", "tool_link", (0, 0, 0), "0 0 0", None, 0, 0),
    # x of `flange` and of `inspection_tip` points out of the gripper and out of the tool: down.
    ("flange_joint", "fixed", "column_link", "flange", (0, 0, GRASP), "0 1.57079632679 0", None, 0, 0),
    ("tip_joint", "fixed", "column_link", "inspection_tip", (TOOL_X, 0, TOOL_TIP), "0 1.57079632679 0", None, 0, 0),
]
HAND_LINKS = ["tool0", "robotiq_hande_base_link", "left_finger", "right_finger"]
HAND_JOINTS = ["flange-tool0", "virtual_ee_joint", "joint_finger", "right_finger_joint"]


def num(values):
    return " ".join(f"{v:.6g}" for v in values)


def element(tag, **attributes):
    return ET.Element(tag, {k: str(v) for k, v in attributes.items()})


def part(tag, shape, size, centre, colour=None):
    """A <visual> or <collision> element."""
    out = element(tag)
    out.append(element("origin", xyz=num(centre), rpy="0 0 0"))
    geometry = ET.SubElement(out, "geometry")
    geometry.append({"box": lambda: element("box", size=num(size)),
                     "cylinder": lambda: element("cylinder", radius=f"{size[0]:.6g}", length=f"{size[1]:.6g}"),
                     "sphere": lambda: element("sphere", radius=f"{size:.6g}")}[shape]())
    if colour:
        ET.SubElement(out, "material", name=f"rgba {colour}").append(element("color", rgba=colour))
    return out


def hand(source):
    """The Hand-e's links and fixed joints from a UR5e model, with its meshes."""
    root = ET.parse(UR5E / source).getroot()
    picked = [e for e in root if (e.tag == "link" and e.get("name") in HAND_LINKS)
              or (e.tag == "joint" and e.get("name") in HAND_JOINTS)]
    for e in picked:
        for mesh in e.iter("mesh"):
            mesh.set("filename", "../ur5e_hande/" + mesh.get("filename"))
    return picked


def urdf(name, source, spheres):
    robot = element("robot", name=name)
    robot.append(ET.Comment(" Written by make_gantry_hande.py. "))
    for link in ["base_link"] + [j[3] for j in JOINTS]:
        e = ET.SubElement(robot, "link", name=link)
        for shape in SHAPES.get(link, []):
            e.append(part("visual", *shape))
        for c in ([("sphere", r, centre) for centre, r in SPHERES.get(link, [])] if spheres
                  else [s[:3] for s in SHAPES.get(link, [])]):
            e.append(part("collision", *c))
    for joint, kind, parent, child, xyz, rpy, axis, lower, upper in JOINTS:
        e = ET.SubElement(robot, "joint", name=joint, type=kind)
        e.append(element("parent", link=parent))
        e.append(element("child", link=child))
        e.append(element("origin", xyz=num(xyz), rpy=rpy))
        if axis:
            e.append(element("axis", xyz=num(axis)))
            e.append(element("limit", lower=lower, upper=upper, velocity=1, effort=100))
    robot.extend(hand(source))
    return robot


def srdf():
    # No self-collision is possible: the gripper hangs below the beam over the whole z travel.
    robot = element("robot", name="gantry_hande")
    links = sorted(list(SHAPES) + HAND_LINKS[1:])
    for i, a in enumerate(links):
        for b in links[i + 1:]:
            robot.append(element("disable_collisions", link1=a, link2=b, reason="Never"))
    return robot


if __name__ == "__main__":
    for name, root in [("gantry_hande.urdf", urdf("gantry_hande", "ur5e_hande.urdf", False)),
                       ("gantry_hande_spherized.urdf", urdf("gantry_hande_spherized", "ur5e_hande_spherized.urdf", True)),
                       ("gantry_hande.srdf", srdf())]:
        ET.indent(root)
        text = '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n"
        (HERE / name).write_text(text, encoding="utf-8", newline="\n")
        print(HERE / name)
