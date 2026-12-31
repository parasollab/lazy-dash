# Third-party notices

Lazy-DaSH is under the BSD 3-Clause license in `LICENSE`. The robot models in
`resources/ur5e_hande/`, whose gripper `resources/gantry_hande/` shares, use files and data of
other projects, which keep their licenses:

- UR5e (`meshes/ur_description/` and the arm in the URDF): `ur_description` in
  [ros-industrial/universal_robot](https://github.com/ros-industrial/universal_robot), BSD 3-Clause
  (`LICENSES/ur_description-BSD-3-Clause.txt`).
- Robotiq Hand-E (`meshes/robotiq_hande_gripper_visualization/`): `robotiq_description` in
  [cambel/robotiq](https://github.com/cambel/robotiq), declared BSD in its `package.xml`.

The visual meshes (`.dae`) are unchanged copies. The UR5e's collision meshes (`.obj`) are converted
from its `.stl` files, and `meshes/collision_hulls/` holds convex hulls of the Hand-E meshes.

`resources/iiwa14_suction/` (meshes, kinematics and most collision spheres): the KUKA iiwa 14 of
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), which derives from
[Drake](https://github.com/RobotLocomotion/drake), BSD 3-Clause (`LICENSES/drake-BSD-3-Clause.txt`).
The meshes are converted to `.stl`.

`reference/` holds code from the Parasol Motion Planning Library, BSD 3-Clause, that is only for
reference and not built: the DaSH authors' implementation (`ppl/`, with its `LICENSE`) and an earlier
implementation of SMART (`smart-ppl/`, with its `LICENSE`).
