"""A joint-space task without an arm-specific kinematic assumption."""
NAME = "joint"
REQUIRES = {"arm": None}


def execute(bot, offset_deg, record):
    state = bot.arm.get_state()
    target = [offset_deg] * state.dof
    record(bot.move_joints_result(target, wait=True), target_deg=target)
    actual = bot.arm.get_state().joint_positions_deg
    if actual != target:
        raise ValueError("joint feedback mismatch")
    return {"joint_positions_deg": actual}
