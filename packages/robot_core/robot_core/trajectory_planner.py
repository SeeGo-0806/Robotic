"""
trajectory_planner.py — Alicia-M v1.2 笛卡尔直线 (MoveL) / 门型抬移 (Arch) / 6轴时间同步 (MoveJ) 轨迹规划器

彻底解决大跨度移动 X + 小幅抬升 Z 时：
    - 之前各轴独立限速导致 J2/J3 先动而前臂/腕部滞后下垂擦桌穿模的问题；
    - 之前关节空间点对点圆弧导致末端在半途向下弯曲的问题。

核心机制（仿真与真机 100% 共用）：
    1. MoveL（笛卡尔直线）：沿起点→终点按 <= 5 mm 密采插值点，逐点热启动连续 IK 保持末端走精确直线 + 垂直姿态，
       并对每一个中间点做「软限位 + IK 收敛 + 相邻步关节防跳变 (防奇异翻腕) + FK 桌面净空防撞」全量预检！
    2. Arch（门型抬移）：自动先垂直抬高至安全净空高度 -> 水平平移 -> 垂直下降，避开桌面与其他物体。
    3. MoveJ（6 轴时间同步）：所有 6 个关节共享同一余弦平滑进度 s(t) ∈ [0,1]，同启、同峰值、同毫秒到达，
       同时对沿途采样点执行 FK 防撞桌预检。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, List, Optional, Sequence, Tuple

try:
    import mujoco
except ModuleNotFoundError as exc:
    if exc.name != "mujoco":
        raise
    raise ImportError("Alicia-M trajectory planning requires the optional mujoco package") from exc
import numpy as np

from robot_core.safety_config import finite_number
from robot_core.safety_guard import ARM_JOINTS, TABLE_PARTS, SafetyGuard, SafetyReport, TableSafetyReport, finite_vector


VALID_MODES = ("MoveL", "Arch", "MoveJ")


@dataclass
class PlanResult:
    """轨迹规划与全路径安全预检结果"""

    ok: bool
    mode: str
    q_path_rad: List[np.ndarray] = field(default_factory=list)   # 连续密集关节路点序列 (rad)
    xyz_path: List[np.ndarray] = field(default_factory=list)     # 对应的 grasp_center 笛卡尔 3D 轨迹 (m)
    reason: str = ""
    failed_index: Optional[int] = None
    failed_xyz: Optional[List[float]] = None
    total_cart_dist_m: float = 0.0
    max_joint_span_deg: float = 0.0


def _solve_continuous_ik_step(
    model: mujoco.MjModel,
    ik_data: mujoco.MjData,
    arm_dof_cols: List[int],
    site_id: int,
    q_seed: np.ndarray,
    target_pos: np.ndarray,
    soft_min_rad: np.ndarray,
    soft_max_rad: np.ndarray,
    target_z: np.ndarray,
    max_iters: int = 80,
) -> Tuple[bool, np.ndarray, float, float]:
    """
    从上一轨迹点 q_seed 热启动的连续阻尼最小二乘 IK（带极小零空间正则，防止 J4/J6 莫名翻转！）。
    返回 (converged, q_sol, pos_err_m, rot_err_rad)。
    """
    q = np.clip(q_seed.copy(), soft_min_rad, soft_max_rad)
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    jacr = np.zeros((3, model.nv), dtype=np.float64)

    best_q = q.copy()
    best_pos_err = 1e9
    best_rot_err = 1e9

    for _ in range(max_iters):
        for i, jname in enumerate(ARM_JOINTS):
            ik_data.joint(jname).qpos[0] = float(q[i])
        mujoco.mj_forward(model, ik_data)

        pos = ik_data.site("grasp_center").xpos.copy()
        z_cur = ik_data.site("grasp_center").xmat.reshape(3, 3)[:, 2]
        e_pos = target_pos - pos
        e_rot = np.cross(z_cur, target_z)
        pos_err = float(np.linalg.norm(e_pos))
        rot_err = float(np.linalg.norm(e_rot))

        if pos_err < best_pos_err:
            best_pos_err = pos_err
            best_rot_err = rot_err
            best_q = q.copy()

        if pos_err < 0.0018 and rot_err < 0.025:
            return True, q, pos_err, rot_err

        mujoco.mj_jacSite(model, ik_data, jacp, jacr, site_id)
        Jp = jacp[:, arm_dof_cols]
        Jr = jacr[:, arm_dof_cols]
        # 位置优先 + 保持夹爪垂直向下，同时加入温和的 q_seed 贴近阻尼避免关节突变
        J = np.vstack([Jp, Jr * 0.45])
        err_vec = np.concatenate([e_pos, e_rot * 0.45])
        damping = 0.008
        J_pinv = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), np.eye(6))
        # 零空间微弱拉回 q_seed，保证连续分支平滑不翻腕
        dq_task = J_pinv @ err_vec
        N_null = np.eye(6) - J_pinv @ J
        dq_null = 0.08 * (N_null @ (q_seed - q))
        dq = np.clip(dq_task + dq_null, -0.18, 0.18)
        q = np.clip(q + 0.65 * dq, soft_min_rad, soft_max_rad)

    return (best_pos_err < 0.006 and best_rot_err < 0.09), best_q, best_pos_err, best_rot_err


def _sample_cartesian_segment(p0: np.ndarray, p1: np.ndarray, step_m: float = 0.005) -> List[np.ndarray]:
    dist = float(np.linalg.norm(p1 - p0))
    n = max(4, min(100, int(np.ceil(dist / max(0.002, step_m)))))
    return [p0 + (k / n) * (p1 - p0) for k in range(1, n + 1)]


def _table_error(report: SafetyReport, *, recovery: bool, previous: Optional[TableSafetyReport] = None,
                 final: bool = False) -> str:
    """No implicit escape. Explicit recovery may only clear existing violations."""
    if not isinstance(report, TableSafetyReport):
        return report.summary_text if isinstance(report, SafetyReport) and report.invalid_input else "缺少分部件桌面净空"
    if report.invalid_input:
        return report.summary_text
    try:
        finite_number(report.min_clearance_mm, "min_clearance_mm")
        for name in TABLE_PARTS:
            finite_number(report.clearance_mm[name], name)
            finite_number(report.margin_mm[name], name)
    except (KeyError, TypeError, ValueError):
        return "分部件桌面净空无效"
    violations = {name for name in TABLE_PARTS if report.margin_mm[name] < 0}
    if report.blocked != bool(violations):
        return "桌面净空与拦截状态不一致"
    if violations and (not recovery or final):
        return report.summary_text
    if not recovery:
        return ""
    if any(a.level == "danger" and a.code not in ("FINGERTIP_TABLE_FLOOR", "WRIST_TABLE_COLLISION")
           for a in report.alerts):
        return report.summary_text
    if previous is None:
        return "" if violations else "起点无需脱离，请使用普通规划"
    for name in TABLE_PARTS:
        old, new = previous.margin_mm[name], report.margin_mm[name]
        if old >= 0 and new < 0:
            return f"{name} 出现新的桌面越界"
        # Do not treat floating-point roundoff at exactly 0.3 mm as progress.
        if old < 0 and new - old <= 0.3 + 1e-12:
            return f"{name} 脱离进度不足"
        if previous.blocked and old >= 0 and new < old:
            return f"{name} 脱离期间净空减小"
    return ""


def _reject_target(report: SafetyReport, enabled: bool) -> bool:
    return (report.invalid_input or any(a.code == "TABLE_Z_FLOOR" for a in report.alerts)
            or (report.blocked and enabled))


class TrajectoryPlanner:
    """仿真与真机共用的全路径安全预检轨迹规划器"""

    def __init__(self, model: mujoco.MjModel, safety: SafetyGuard) -> None:
        self.model = model
        self.safety = safety
        self.ik_data = mujoco.MjData(model)
        self.fk_data = mujoco.MjData(model)
        self.arm_dof_cols = [int(model.joint(j).dofadr[0]) for j in ARM_JOINTS]
        self.site_id = int(model.site("grasp_center").id)

    def _start_error(self, q):
        return self.safety.start_error(q)

    def _current_grasp_pose_and_clearance(
        self, q_rad: Sequence[float], base_qpos: Optional[np.ndarray] = None
    ) -> Tuple[np.ndarray, np.ndarray, SafetyReport]:
        if base_qpos is not None:
            self.fk_data.qpos[:] = base_qpos
        for i, jname in enumerate(ARM_JOINTS):
            self.fk_data.joint(jname).qpos[0] = float(q_rad[i])
        mujoco.mj_forward(self.model, self.fk_data)
        pos = self.fk_data.site("grasp_center").xpos.copy()
        z_axis = self.fk_data.site("grasp_center").xmat.reshape(3, 3)[:, 2].copy()
        return pos, z_axis, self.safety.check_table_clearance(self.fk_data)

    def plan_cartesian(
        self,
        q_start_rad: Sequence[float],
        target_xyz: Sequence[float],
        mode: str = "MoveL",
        arch_clearance_m: float = 0.08,
        base_qpos: Optional[np.ndarray] = None,
        safety_block_enabled: bool = True,
        step_m: float = 0.005,
        max_step_jump_deg: float = 14.0,
        *, table_recovery: bool = False,
    ) -> PlanResult:
        """
        规划从当前姿态 q_start_rad 到目标 grasp_center XYZ 的 MoveL / Arch / MoveJ 轨迹，
        并对所有中间点执行全量安全预检（软限位 + FK 防撞桌 + 连续性防奇异突变）。
        """
        if not isinstance(mode, str) or mode not in VALID_MODES:
            return PlanResult(ok=False, mode=str(mode), reason="无效运动模式")
        try:
            q_start = finite_vector(q_start_rad, 6, "q_start")
            p_end = finite_vector(target_xyz, 3, "target_xyz")
            for key, value in (("step_m", step_m), ("arch_clearance_m", arch_clearance_m),
                               ("max_step_jump_deg", max_step_jump_deg)):
                if finite_number(value, key) <= 0:
                    raise ValueError(key)
        except (TypeError, ValueError, OverflowError) as exc:
            return PlanResult(ok=False, mode=mode, reason=f"无效规划参数 {exc}")
        error = self._start_error(q_start)
        if error:
            return PlanResult(ok=False, mode=mode, failed_index=0, reason=error)

        if base_qpos is not None:
            self.ik_data.qpos[:] = base_qpos
            self.fk_data.qpos[:] = base_qpos

        p_start, z_start, previous = self._current_grasp_pose_and_clearance(q_start, base_qpos)
        if type(table_recovery) is not bool or (table_recovery and safety_block_enabled is not True):
            return PlanResult(ok=False, mode=mode, reason="脱离模式要求启用安全检查")
        error = _table_error(previous, recovery=table_recovery)
        if error or not np.isfinite([p_start, z_start]).all():
            return PlanResult(ok=False, mode=mode, reason=error or "无效起始位姿")

        # 1. 终点笛卡尔围栏预检
        end_rep = self.safety.check_cartesian_target(p_end)
        if _reject_target(end_rep, safety_block_enabled):
            return PlanResult(ok=False, mode=mode, reason=end_rep.summary_text, failed_xyz=p_end.tolist())

        # 若为 MoveJ（末端 XYZ 目标）：先求终点 IK，再做 6 轴时间同步联合插补与全程预检
        if mode == "MoveJ":
            target_z = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            # 先尝试从当前位置热启动，不行再试俯视标准初值
            j1_guess = float(
                np.clip(
                    np.arctan2(p_end[1], max(0.05, p_end[0])),
                    self.safety.soft_min_rad[0],
                    self.safety.soft_max_rad[0],
                )
            )
            seeds = [
                q_start,
                np.clip(
                    np.array([j1_guess, np.deg2rad(-82.0), np.deg2rad(-64.0), 0.0, np.deg2rad(-34.0), 0.0]),
                    self.safety.soft_min_rad,
                    self.safety.soft_max_rad,
                ),
            ]
            best_ok, best_q, best_err = False, q_start.copy(), 1e9
            for sd in seeds:
                ok_s, q_s, err_s, _ = _solve_continuous_ik_step(
                    self.model, self.ik_data, self.arm_dof_cols, self.site_id,
                    sd, p_end, self.safety.soft_min_rad, self.safety.soft_max_rad, target_z, max_iters=120
                )
                if err_s < best_err:
                    best_ok, best_q, best_err = ok_s, q_s, err_s
                if ok_s and err_s < 0.0025:
                    break
            if not best_ok and best_err > 0.012:
                return PlanResult(
                    ok=False, mode=mode,
                    reason=f"MoveJ 终点不可达 ({p_end[0]:+.3f},{p_end[1]:+.3f},{p_end[2]:+.3f})m (误差 {best_err*1000:.1f}mm)",
                    failed_xyz=p_end.tolist(),
                )
            return self.plan_joint_sync(
                q_start_rad=q_start,
                q_end_rad=best_q,
                base_qpos=base_qpos,
                safety_block_enabled=safety_block_enabled,
                table_recovery=table_recovery,
            )

        # 2. 构建笛卡尔路径采样点（MoveL 直线 vs Arch 门型抬移）
        cart_points: List[np.ndarray] = []
        if mode == "Arch":
            # 若起点已远高于终点+净空，则沿起点高度平飞再垂直下降；若都在低位则先抬高 arch_clearance_m 再平移
            if float(p_start[2]) >= float(p_end[2]) + max(0.04, float(arch_clearance_m)):
                z_arch = float(p_start[2])
            else:
                z_arch = max(float(p_start[2]), float(p_end[2])) + max(0.02, float(arch_clearance_m))
            z_arch = min(self.safety.table_z_m + self.safety.z_max - 0.04, z_arch)
            p_up = np.array([p_start[0], p_start[1], z_arch], dtype=np.float64)
            p_over = np.array([p_end[0], p_end[1], z_arch], dtype=np.float64)
            if abs(p_up[2] - p_start[2]) > 0.004:
                cart_points.extend(_sample_cartesian_segment(p_start, p_up, step_m=step_m))
            if float(np.linalg.norm(p_over[:2] - p_up[:2])) > 0.004:
                cart_points.extend(_sample_cartesian_segment(p_up, p_over, step_m=step_m))
            if abs(p_end[2] - p_over[2]) > 0.004:
                cart_points.extend(_sample_cartesian_segment(p_over, p_end, step_m=step_m))
            if not cart_points:
                cart_points = [p_end]
        else:  # MoveL 严格直线
            cart_points = _sample_cartesian_segment(p_start, p_end, step_m=step_m)

        # 3. 沿路径逐点连续热启动 IK + 姿态平滑过渡(z_start -> 垂直向下) + 全量中间点安全预检
        z_goal = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        q_path: List[np.ndarray] = [q_start.copy()]
        xyz_path: List[np.ndarray] = [p_start.copy()]
        q_prev = q_start.copy()
        total_pts = len(cart_points)

        for idx, pt in enumerate(cart_points, 1):
            # 若起点已有倾斜角，在路径前段平滑插值过渡到垂直向下；若本就垂直则全程严格锁死垂直！
            blend = min(1.0, idx / float(max(1, total_pts)))
            z_blend = (1.0 - blend) * z_start + blend * z_goal
            zn = float(np.linalg.norm(z_blend))
            target_z = (z_blend / zn) if zn > 1e-6 else z_goal
            # (a) 中间点笛卡尔围栏校验
            c_rep = self.safety.check_cartesian_target(pt)
            if _reject_target(c_rep, safety_block_enabled):
                return PlanResult(
                    ok=False, mode=mode, failed_index=idx, failed_xyz=pt.tolist(),
                    reason=f"{mode} 路径第 {idx}/{len(cart_points)} 点越界拦截：{c_rep.summary_text}",
                )

            # (b) 连续热启动 IK
            ok_ik, q_sol, pos_err, rot_err = _solve_continuous_ik_step(
                self.model, self.ik_data, self.arm_dof_cols, self.site_id,
                q_prev, pt, self.safety.soft_min_rad, self.safety.soft_max_rad, target_z, max_iters=85
            )
            if not ok_ik:
                hint = "（建议改用「门型抬移 Arch」或调高 Z 避开奇异/限位区）" if mode == "MoveL" else ""
                return PlanResult(
                    ok=False, mode=mode, failed_index=idx, failed_xyz=pt.tolist(),
                    reason=f"{mode} 途中第 {idx}/{len(cart_points)} 点 ({pt[0]:+.3f},{pt[1]:+.3f},{pt[2]:+.3f})m IK 不可达 (误差 {pos_err*1000:.1f}mm){hint}",
                )

            # (c) 相邻 5mm 步防关节突变（拦截腕部奇异翻转 / 肘部跳变）
            step_jump_deg = float(np.max(np.abs(np.rad2deg(q_sol - q_prev))))
            if step_jump_deg > max_step_jump_deg:
                return PlanResult(
                    ok=False, mode=mode, failed_index=idx, failed_xyz=pt.tolist(),
                    reason=f"{mode} 途中第 {idx}/{len(cart_points)} 点发生关节突变 ({step_jump_deg:.1f}° > {max_step_jump_deg:.0f}°，靠近奇异点)，已拦截！建议改用 Arch 或 MoveJ",
                )

            # (d) Evaluate the same per-part rule for Cartesian and joint paths.
            fk_rep = self.safety.check_fk_pose_safety(self.model, self.fk_data, q_sol)
            error = _table_error(fk_rep, recovery=table_recovery, previous=previous, final=idx == total_pts)
            if error:
                return PlanResult(ok=False, mode=mode, failed_index=idx, failed_xyz=pt.tolist(),
                                  reason=f"{mode} 第 {idx}/{total_pts} 点拦截：{error}")

            q_clamped = np.deg2rad(fk_rep.clamped_joints_deg)
            q_path.append(q_clamped)
            xyz_path.append(self.fk_data.site("grasp_center").xpos.copy())
            q_prev = q_clamped
            previous = fk_rep

        total_dist = sum(float(np.linalg.norm(xyz_path[k] - xyz_path[k - 1])) for k in range(1, len(xyz_path)))
        max_span = float(np.max(np.abs(np.rad2deg(q_path[-1] - q_path[0]))))
        return PlanResult(
            ok=True,
            mode=mode,
            q_path_rad=q_path,
            xyz_path=xyz_path,
            total_cart_dist_m=total_dist,
            max_joint_span_deg=max_span,
        )

    def plan_joint_sync(
        self,
        q_start_rad: Sequence[float],
        q_end_rad: Sequence[float],
        base_qpos: Optional[np.ndarray] = None,
        safety_block_enabled: bool = True,
        max_step_deg: float = 2.0,
        *, table_recovery: bool = False,
    ) -> PlanResult:
        """
        规划 6 轴严格时间同步的 MoveJ 关节空间轨迹，并对沿途每个采样点做 FK 防撞桌全量预检！
        """
        try:
            q0 = finite_vector(q_start_rad, 6, "q_start")
            q_end_rad = finite_vector(q_end_rad, 6, "q_end")
            if finite_number(max_step_deg, "max_step_deg") <= 0:
                raise ValueError("max_step_deg")
        except (TypeError, ValueError, OverflowError) as exc:
            return PlanResult(ok=False, mode="MoveJ", reason=f"无效关节输入 {exc}")
        error = self._start_error(q0)
        if error:
            return PlanResult(ok=False, mode="MoveJ", failed_index=0, reason=error)
        rep_end = self.safety.check_and_clamp_joints_deg(np.rad2deg(q_end_rad))
        if rep_end.blocked:
            return PlanResult(ok=False, mode="MoveJ", reason=rep_end.summary_text)
        q1 = np.deg2rad(rep_end.clamped_joints_deg)

        if base_qpos is not None:
            self.fk_data.qpos[:] = base_qpos

        p_start, _, previous = self._current_grasp_pose_and_clearance(q0, base_qpos)
        if type(table_recovery) is not bool or (table_recovery and safety_block_enabled is not True):
            return PlanResult(ok=False, mode="MoveJ", reason="脱离模式要求启用安全检查")
        error = _table_error(previous, recovery=table_recovery)
        if error or not np.isfinite(p_start).all():
            return PlanResult(ok=False, mode="MoveJ", reason=error or "无效起始位姿")
        max_span_deg = float(np.max(np.abs(np.rad2deg(q1 - q0))))
        n_steps = max(4, min(90, int(np.ceil(max_span_deg / max(0.8, max_step_deg)))))

        q_path: List[np.ndarray] = [q0.copy()]
        xyz_path: List[np.ndarray] = [p_start.copy()]

        for k in range(1, n_steps + 1):
            s = k / float(n_steps)
            qk = q0 + s * (q1 - q0)
            fk_rep = self.safety.check_fk_pose_safety(self.model, self.fk_data, qk)
            error = _table_error(fk_rep, recovery=table_recovery, previous=previous, final=k == n_steps)
            if not error and not np.allclose(qk, np.deg2rad(fk_rep.clamped_joints_deg), rtol=0, atol=1e-12):
                error = "插补关节与净空检查姿态不一致"
            if error:
                failed_xyz = None
                if isinstance(fk_rep, TableSafetyReport):
                    failed_xyz = self.fk_data.site("grasp_center").xpos.tolist()
                return PlanResult(ok=False, mode="MoveJ", failed_index=k,
                                  failed_xyz=failed_xyz,
                                  reason=f"MoveJ 第 {k}/{n_steps} 段拦截：{error}")
            q_path.append(qk)
            xyz_path.append(self.fk_data.site("grasp_center").xpos.copy())
            previous = fk_rep

        total_dist = sum(float(np.linalg.norm(xyz_path[k] - xyz_path[k - 1])) for k in range(1, len(xyz_path)))
        return PlanResult(
            ok=True,
            mode="MoveJ",
            q_path_rad=q_path,
            xyz_path=xyz_path,
            total_cart_dist_m=total_dist,
            max_joint_span_deg=max_span_deg,
        )
