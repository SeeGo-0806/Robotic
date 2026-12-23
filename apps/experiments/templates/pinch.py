"""Fixed simulated six-axis fixture and parallel gripper."""
NAME = "pinch"
REQUIRES = {"arm": "mock_arm", "gripper": "mock_parallel"}


def execute(bot, offset_deg, record):
    target = [offset_deg, -55, -55, 0, -45, 0]
    record(bot.move_joints_result(target, wait=True), target_deg=target)
    if bot.arm.get_state().joint_positions_deg != target:
        raise ValueError("joint feedback mismatch")
    record(bot.set_gripper_position_result(500, wait=True), position_0_1000=500)
    position = bot.gripper.get_state().position
    if position != 500:
        raise ValueError("gripper feedback mismatch")
    return {"joint_positions_deg": target, "position_0_1000": position}
