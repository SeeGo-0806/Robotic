"""Alicia-M FK for caller-owned MuJoCo model/data. No scene or device initialization."""
from typing import Any, List, Sequence, Tuple

from robot_core.safety_guard import ARM_JOINTS


def arm_dof_columns(model: Any) -> List[int]:
    return [int(model.joint(j).dofadr[0]) for j in ARM_JOINTS]


def update_fk_fields(model: Any, data: Any, q_rad: Sequence[float]) -> Tuple[List[float], List[float], List[float]]:
    """Write the six joint angles in radians, then return world positions and link6 rotation."""
    import mujoco

    for i, jname in enumerate(ARM_JOINTS):
        data.joint(jname).qpos[0] = float(q_rad[i])
    mujoco.mj_forward(model, data)
    grasp_pos = data.site("grasp_center").xpos.tolist()
    link6_pos = data.body("link6").xpos.tolist()
    link6_xmat = data.body("link6").xmat.tolist()
    return grasp_pos, link6_pos, link6_xmat
