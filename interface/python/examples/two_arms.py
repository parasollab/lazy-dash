"""A scene written from scratch: two arms swap two blocks by handing them over.

  PYTHONPATH=interface/python python3 interface/python/examples/two_arms.py

Lengths are in metres and angles in radians. Without the compiled module, drop the last
three lines and solve the written file with lazydash_solve.
"""
import lazydash
from lazydash.scene import TABLE_TOP, Arm, Block, Pose, Scene, upright_or_rolled

scene = Scene("two-arms", workspace_min=[-2, -2, 0], workspace_max=[2, 2, 2.5])
scene.add_slab("table", (-2, -2), (2, 2), top=TABLE_TOP)
scene.arms = [Arm("left", [-0.7, 0, 0.705], base_yaw=0), Arm("right", [0.7, 0, 0.705], base_yaw=0)]
# A handover turns a block over, so the goals must allow both orientations.
scene.blocks = [Block("block_0", Pose([-1.1, 0.3, 0.75]), upright_or_rolled([1.1, 0.3, 0.75], yaw=0)),
                Block("block_1", Pose([1.1, -0.3, 0.75]), upright_or_rolled([-1.1, -0.3, 0.75], yaw=0))]
print(scene.write("scenes/mine/two-arms.json"))

result = lazydash.solve(scene)
print("solved" if result.success else f"not solved: {result.failure}")
print("\n".join(result.task_plan))
