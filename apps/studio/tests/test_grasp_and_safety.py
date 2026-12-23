"""
test_grasp_and_safety.py — V3.1 自动化验收测试：
    1. 真物理抓取抬升测试（red_cube / blue_cylinder / green_block）
    2. MoveL 大跨度平移 X (+12cm) + 小幅抬升 Z (+2.5cm) 搬运红方块测试（直击用户反馈场景！）
    3. Arch 门型抬移跨桌搬运 (-18cm) 测试
    4. SafetyGuard + TrajectoryPlanner 全路径安全预检拦截测试
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import mujoco
import numpy as np

from studio.core.safety_guard import SafetyGuard
from studio.core.trajectory_planner import TrajectoryPlanner
from studio.sim.scene_builder import build_workbench_model
from studio.sim.sim_workers import ARM_ACTUATORS, ARM_JOINTS, _SyncTrajectoryRunner, _extract_raw_finger_contacts


def _run_sync_plan(model, data, plan, gripper_val, max_vel=0.95, table_z_m: float = 0.0):
    """用与正式引擎完全相同的 _SyncTrajectoryRunner 500Hz 执行轨迹，并返回全程轨迹统计"""
    assert plan.ok, f"规划失败: {plan.reason}"
    runner = _SyncTrajectoryRunner()
    runner.load(plan.q_path_rad, max_vel_rad_s=max_vel, mode=plan.mode)

    dt = float(model.opt.timestep)
    g_cur = float(np.clip((1.0 - 0.5 * ((-data.actuator("act_left_finger").ctrl[0] / 0.05) + (data.actuator("act_right_finger").ctrl[0] / 0.05))) * 1000.0, 0.0, 1000.0))
    max_g_step = 900.0 * dt

    z_trace = []
    min_tip_z_mm = 1e9
    while runner.active:
        q_cmd = runner.step(dt)
        for i, act_name in enumerate(ARM_ACTUATORS):
            data.actuator(act_name).ctrl[0] = float(q_cmd[i])
        g_err = gripper_val - g_cur
        g_cur = gripper_val if abs(g_err) <= max_g_step else g_cur + np.sign(g_err) * max_g_step
        closed_frac = float(np.clip(1.0 - g_cur / 1000.0, 0.0, 1.0))
        data.actuator("act_left_finger").ctrl[0] = -0.05 * closed_frac
        data.actuator("act_right_finger").ctrl[0] = +0.05 * closed_frac
        mujoco.mj_step(model, data)

        z_trace.append(float(data.site("grasp_center").xpos[2]))
        tip_z = (min(float(data.site("left_tip_site").xpos[2]), float(data.site("right_tip_site").xpos[2])) - table_z_m) * 1000.0
        min_tip_z_mm = min(min_tip_z_mm, tip_z)

    # 到位后再稳态跑 80 步
    for _ in range(80):
        mujoco.mj_step(model, data)
    return z_trace, min_tip_z_mm


def _plan_after_closing(planner, data, q_start, target):
    """Only this CPU simulation fixture requests recovery after finger contact."""
    start = planner.safety.check_table_clearance(data)
    assert not start.invalid_input
    plan = planner.plan_cartesian(q_start, target, mode="MoveL", base_qpos=data.qpos)
    if not start.blocked:
        return plan, [], float("inf")
    assert not plan.ok and not plan.q_path_rad, "普通搬运不得自动脱离"
    lift = data.site("grasp_center").xpos.copy()
    lift[2] += 0.012
    recovery = planner.plan_cartesian(q_start, lift, mode="MoveL", base_qpos=data.qpos,
                                      table_recovery=True)
    assert recovery.ok, recovery.reason
    assert not planner.safety.check_table_clearance(planner.fk_data).blocked
    trace, tip = _run_sync_plan(planner.model, data, recovery, gripper_val=200.0,
                                max_vel=0.85, table_z_m=planner.safety.table_z_m)
    assert tip >= 0, f"脱离过程中指尖穿桌 {tip:.3f} mm"
    assert not planner.safety.check_table_clearance(data).blocked
    q_clear = np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS])
    return planner.plan_cartesian(q_clear, target, mode="MoveL", base_qpos=data.qpos), trace, tip


def _close_gripper_smooth(model, data, target_gripper=200.0, steps=260):
    dt = float(model.opt.timestep)
    g_start = float(np.clip((1.0 - (-data.actuator("act_left_finger").ctrl[0] / 0.05)) * 1000.0, 0.0, 1000.0))
    for k in range(1, steps + 1):
        s = 0.5 * (1.0 - np.cos(np.pi * k / steps))
        g_now = g_start + s * (target_gripper - g_start)
        closed_frac = float(np.clip(1.0 - g_now / 1000.0, 0.0, 1.0))
        data.actuator("act_left_finger").ctrl[0] = -0.05 * closed_frac
        data.actuator("act_right_finger").ctrl[0] = +0.05 * closed_frac
        mujoco.mj_step(model, data)


def test_movel_large_dx_small_dz_carry() -> None:
    """
    核心回归测试（精准复现用户报告的场景）：
    抓住红方块后，使用 MoveL 大跨度平移 X (+12 cm: 0.28 -> 0.40) 且仅小幅抬升 Z (+2.5 cm: 0.021 -> 0.046)，
    再使用 Arch 门型搬回 X=0.22 (-18 cm)！
    验证：全程无下沉、无擦桌穿模、红方块稳稳搬到目标 X！
    """
    print("\n[核心测试 1] MoveL 大跨度平移 X (+12cm) + 小幅抬升 Z (+2.5cm) 搬运红方块 + Arch 门型回搬")
    safety = SafetyGuard.load()
    model, data = build_workbench_model()
    planner = TrajectoryPlanner(model, safety)

    for _ in range(80):
        mujoco.mj_step(model, data)

    cube0 = data.body("red_cube").xpos.copy()
    q_cur = lambda: np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)

    # 1. Arch 悬停 -> MoveL 垂直下降 -> 夹紧红方块
    p_hover = planner.plan_cartesian(q_cur(), [cube0[0], cube0[1], cube0[2] + 0.09], mode="Arch", arch_clearance_m=0.05, base_qpos=data.qpos)
    _run_sync_plan(model, data, p_hover, gripper_val=950.0, max_vel=1.1)

    p_down = planner.plan_cartesian(q_cur(), [cube0[0], cube0[1], cube0[2]], mode="MoveL", base_qpos=data.qpos)
    _run_sync_plan(model, data, p_down, gripper_val=950.0, max_vel=0.8)

    _close_gripper_smooth(model, data, target_gripper=200.0)
    z_start_carry = float(data.site("grasp_center").xpos[2])

    # 2. 关键测试：MoveL 大范围 +X (0.28 -> 0.40, +12 cm) 且仅小幅 +Z (+2.5 cm)!
    target_carry = [cube0[0] + 0.12, cube0[1], cube0[2] + 0.025]
    p_carry, lift_trace, lift_min = _plan_after_closing(planner, data, q_cur(), target_carry)
    assert p_carry.ok, f"MoveL 平移 X 规划失败: {p_carry.reason}"
    z_trace, min_tip_z = _run_sync_plan(model, data, p_carry, gripper_val=200.0, max_vel=0.85, table_z_m=safety.table_z_m)

    cube_after_x = data.body("red_cube").xpos.copy()
    z_dip_mm = (z_start_carry - min(lift_trace + z_trace)) * 1000.0
    min_tip_z = min(lift_min, min_tip_z)
    rt1 = safety.inspect_mujoco_runtime(model, data)
    lc, rc = _extract_raw_finger_contacts(model, data)
    fl, fr = sum(c[2] for c in lc), sum(c[2] for c in rc)

    print(
        f"  MoveL 搬运完成：红方块 X={cube0[0]:.3f}→{cube_after_x[0]:.3f}m (ΔX={(cube_after_x[0]-cube0[0])*100:+.1f}cm), "
        f"Z={cube_after_x[2]:.3f}m | 途中最大下沉={z_dip_mm:.2f}mm | 指尖最低距桌={min_tip_z:.1f}mm | "
        f"双指力=({fl:.0f},{fr:.0f})mN | 安全={rt1.level}"
    )
    assert (cube_after_x[0] - cube0[0]) > 0.10, "红方块未成功随 MoveL 平移至目标 X！"
    assert z_dip_mm < 3.0, f"MoveL 途中末端下沉过大 ({z_dip_mm:.2f} mm)！"
    assert min_tip_z >= 0.0, f"MoveL 途中指尖擦穿桌面 (min_tip_z={min_tip_z:.1f} mm)！"
    assert rt1.level != "danger", f"MoveL 搬运触发危险警报: {rt1.summary_text}"
    assert fl > 300.0 and fr > 300.0, "搬运后夹爪脱手！"

    # 3. Arch 门型搬回 X=0.22 (-18 cm)，验证自动先抬高 8cm 再跨桌平移
    target_back = [0.22, 0.0, safety.table_z_m + 0.035]
    p_arch = planner.plan_cartesian(q_cur(), target_back, mode="Arch", arch_clearance_m=0.08, base_qpos=data.qpos)
    assert p_arch.ok, f"Arch 回搬规划失败: {p_arch.reason}"
    z_trace_arch, min_tip_arch = _run_sync_plan(model, data, p_arch, gripper_val=200.0, max_vel=0.9, table_z_m=safety.table_z_m)
    cube_back = data.body("red_cube").xpos.copy()
    rt2 = safety.inspect_mujoco_runtime(model, data)

    print(
        f"  Arch 门型回搬完成：红方块 X={cube_after_x[0]:.3f}→{cube_back[0]:.3f}m | "
        f"最高门型弧顶 Z={max(z_trace_arch):.3f}m | 最低指尖桌距={min_tip_arch:.1f}mm | 安全={rt2.level}"
    )
    assert abs(cube_back[0] - 0.22) < 0.025, f"Arch 回搬落点偏差过大: X={cube_back[0]:.3f}"
    assert max(z_trace_arch) > safety.table_z_m + 0.11, "Arch 未达到预期的抬高净空！"
    assert rt2.level != "danger", f"Arch 搬运触发危险警报: {rt2.summary_text}"
    print("  ✓ PASS: MoveL 直线大跨度平移 X & Arch 门型跨桌搬运全部无擦桌、无穿模、稳稳持物！")


def test_real_physics_pick_and_lift_all_objects() -> None:
    print("\n[核心测试 2] 全桌面物体 MoveL 抓取并抬升 13+ cm 验收")
    safety = SafetyGuard.load()
    for obj_name in ("red_cube", "blue_cylinder", "green_block"):
        model, data = build_workbench_model()
        planner = TrajectoryPlanner(model, safety)
        for _ in range(80):
            mujoco.mj_step(model, data)
        obj0 = data.body(obj_name).xpos.copy()
        q_cur = lambda: np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)

        p1 = planner.plan_cartesian(q_cur(), [obj0[0], obj0[1], obj0[2] + 0.09], mode="Arch", arch_clearance_m=0.05, base_qpos=data.qpos)
        _run_sync_plan(model, data, p1, gripper_val=950.0, max_vel=1.1)

        p2 = planner.plan_cartesian(q_cur(), [obj0[0], obj0[1], max(safety.grasp_z_min, obj0[2])], mode="MoveL", base_qpos=data.qpos)
        _run_sync_plan(model, data, p2, gripper_val=950.0, max_vel=0.8)

        _close_gripper_smooth(model, data, target_gripper=200.0)

        p3, _, _ = _plan_after_closing(planner, data, q_cur(), [obj0[0], obj0[1], obj0[2] + 0.14])
        assert p3.ok, p3.reason
        _run_sync_plan(model, data, p3, gripper_val=200.0, max_vel=0.85)
        for _ in range(300):
            mujoco.mj_step(model, data)

        obj1 = data.body(obj_name).xpos.copy()
        dz = float(obj1[2] - obj0[2])
        lc, rc = _extract_raw_finger_contacts(model, data)
        fl, fr = sum(c[2] for c in lc), sum(c[2] for c in rc)
        assert dz > 0.10 and fl > 300.0 and fr > 300.0
        print(f"  ✓ PASS {obj_name}: 抬高 {dz*100:.1f} cm | 双指压触 ({fl:.0f}, {fr:.0f}) mN")


def test_safety_and_midpath_rejection() -> None:
    print("\n[核心测试 3] SafetyGuard + 全路径安全预检拦截")
    safety = SafetyGuard.load()
    model, data = build_workbench_model()
    planner = TrajectoryPlanner(model, safety)
    q_cur = np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)

    # 1. 目标低于防撞桌 Z 下限 -> MoveL 必须直接拦截
    bad_plan = planner.plan_cartesian(q_cur, [0.28, 0.0, safety.table_z_m + 0.004], mode="MoveL", base_qpos=data.qpos)
    assert not bad_plan.ok
    print(f"  ✓ PASS 撞桌 MoveL 拦截: {bad_plan.reason}")

    # 2. 超出安全工作半径 -> 必须拦截
    far_plan = planner.plan_cartesian(q_cur, [0.75, 0.0, 0.10], mode="MoveL", base_qpos=data.qpos)
    assert not far_plan.ok
    print(f"  ✓ PASS 超界 MoveL 拦截: {far_plan.reason}")

    # 3. 软限位自动限幅 & 真机余弦防乱飞插补
    rep, traj, spd, kp, kd = safety.sanitize_real_command(
        q_current_deg=[0.0, -75.0, -65.0, 0.0, -40.0, 0.0],
        q_target_deg=[50.0, -55.0, -45.0, 0.0, -20.0, 0.0],
        speed=120.0, kp=260.0, kd=0.2, fk_model=model, fk_data=data,
    )
    assert not rep.blocked and spd <= safety.real_max_speed and len(traj) >= 8
    print(f"  ✓ PASS 真机防乱飞消毒: speed→{spd}, kp→{kp}, kd→{kd}, 拆分 {len(traj)} 步余弦平滑路点")


if __name__ == "__main__":
    test_movel_large_dx_small_dz_carry()
    test_real_physics_pick_and_lift_all_objects()
    test_safety_and_midpath_rejection()
    print("\n==================================================")
    print("ALL V3.1 MOVEL / ARCH / GRASP / SAFETY TESTS PASS!")
    print("==================================================")
