"""
sim_workers.py — V3.2 1:1 零滞后 3D 绿球 IK + 主动重力补偿 + MIT/PV 真实物理差异 + MoveL/Arch 同步引擎

V3.2 核心升级（彻底解决 3D 绿球反馈奇怪、重力下垂与拉很远才动的问题）：
    1. 精确重力补偿 (`mj_step1` -> `qfrc_applied = qfrc_bias` -> `mj_step2`)，默认开启且界面可随时开关对比体验！
    2. 真实还原 MIT 与 PV 物理差异：
       - PV 模式：高刚度工业位置-速度闭环，几乎零静差、硬朗跟手；
       - MIT 模式：实时联动界面 Kp / Kd 数值，低 Kp 柔顺有弹性、高 Kp 紧致硬朗，配合重力补偿低 Kp 也不下垂！
    3. 1:1 零滞后 6-DOF 绿球 IK 牵引：
       - 基于指令态 `cmd_joints` 多步热启动迭代求解（不再被重力静差吃掉小位移，拖 2mm 就跟 2mm！）；
       - 支持「垂直向下」与「锁定当前姿态」两种姿态锁，手腕不再莫名歪扭；
       - 实时绿/黄/红三色视觉反馈（可达亮绿 / 接近边界亮黄 / 撞桌或超距亮红并自动吸附安全边界）；
       - 开启绿球牵引时自动屏蔽误拖机械臂连杆产生的物理弹簧外力 (`xfrc_applied = 0`)。
"""

from __future__ import annotations

import multiprocessing as mp
import queue
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
ARM_ACTUATORS = [f"act_joint{i}" for i in range(1, 7)]
ROBOT_BODIES = ("base_link", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "link8")
CAM_W, CAM_H = 480, 360
NUM_TRAJ_DOTS = 24

# PV 高刚度与 MIT 基准刚度（按各关节物理惯量匹配）
PV_KP = [280.0, 480.0, 420.0, 220.0, 180.0, 140.0]
PV_KV = [26.0, 42.0, 36.0, 20.0, 16.0, 12.0]
MIT_KP_BASE = [120.0, 210.0, 180.0, 95.0, 80.0, 60.0]
MIT_KV_BASE = [14.0, 22.0, 19.0, 10.0, 8.5, 6.5]

RGBA_BALL_OK = np.array([0.15, 0.96, 0.42, 0.62], dtype=np.float32)
RGBA_BALL_WARN = np.array([1.00, 0.78, 0.12, 0.76], dtype=np.float32)
RGBA_BALL_DANGER = np.array([0.98, 0.20, 0.22, 0.84], dtype=np.float32)


def unproject_pixel_to_world(u: float, v: float, meta: Dict[str, Any]) -> Optional[np.ndarray]:
    """将相机像素 (u, v) 结合深度图与相机内外参反投影到 base_link 3D 坐标 (m)。"""
    depth_m: np.ndarray = meta["depth_m"]
    h, w = depth_m.shape
    ui = int(np.clip(round(u), 0, w - 1))
    vi = int(np.clip(round(v), 0, h - 1))

    patch = depth_m[max(0, vi - 1) : min(h, vi + 2), max(0, ui - 1) : min(w, ui + 2)]
    z_cam = float(np.median(patch))
    if not np.isfinite(z_cam) or z_cam <= 0.02 or z_cam > 3.0:
        return None

    fovy_rad = float(np.deg2rad(meta["fovy"]))
    fy = (h * 0.5) / float(np.tan(fovy_rad * 0.5))
    fx = fy
    cx = w * 0.5
    cy = h * 0.5

    x_c = (ui - cx) * z_cam / fx
    y_c = -(vi - cy) * z_cam / fy
    z_c = -z_cam

    cam_pos = np.asarray(meta["cam_pos"], dtype=np.float64)
    cam_xmat = np.asarray(meta["cam_xmat"], dtype=np.float64).reshape(3, 3)
    return cam_pos + cam_xmat @ np.array([x_c, y_c, z_c], dtype=np.float64)


def _put_latest(q: mp.Queue, item: Any) -> None:
    try:
        while True:
            q.get_nowait()
    except queue.Empty:
        pass
    try:
        q.put_nowait(item)
    except queue.Full:
        pass


def _rot_to_rpy_deg(rot: np.ndarray) -> List[float]:
    sy = float(np.sqrt(rot[0, 0] ** 2 + rot[1, 0] ** 2))
    if sy > 1e-6:
        rx = float(np.arctan2(rot[2, 1], rot[2, 2]))
        ry = float(np.arctan2(-rot[2, 0], sy))
        rz = float(np.arctan2(rot[1, 0], rot[0, 0]))
    else:
        rx = float(np.arctan2(-rot[1, 2], rot[1, 1]))
        ry = float(np.arctan2(-rot[2, 0], sy))
        rz = 0.0
    return [float(np.rad2deg(rx)), float(np.rad2deg(ry)), float(np.rad2deg(rz))]


def _colorize_depth(depth_m: np.ndarray, min_mm: float = 50.0, max_mm: float = 850.0) -> np.ndarray:
    norm = np.clip((depth_m * 1000.0 - min_mm) / max(1.0, max_mm - min_mm), 0.0, 1.0)
    r_ch = np.clip(255.0 * (1.5 - 2.0 * np.abs(norm - 0.15)), 0, 255).astype(np.uint8)
    g_ch = np.clip(255.0 * (1.5 - 2.0 * np.abs(norm - 0.48)), 0, 255).astype(np.uint8)
    b_ch = np.clip(255.0 * (1.5 - 2.0 * np.abs(norm - 0.82)), 0, 255).astype(np.uint8)
    return np.stack([r_ch, g_ch, b_ch], axis=-1)


def _extract_raw_finger_contacts(
    model, data
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
    import mujoco

    left_id = model.body("link7").id
    right_id = model.body("link8").id
    left_pts: List[Tuple[float, float, float]] = []
    right_pts: List[Tuple[float, float, float]] = []
    wrench = np.zeros(6, dtype=np.float64)

    for i in range(data.ncon):
        con = data.contact[i]
        b1 = int(model.geom_bodyid[con.geom1])
        b2 = int(model.geom_bodyid[con.geom2])
        if b1 == left_id or b2 == left_id:
            side, bname = "left", "link7"
            other = b2 if b1 == left_id else b1
        elif b1 == right_id or b2 == right_id:
            side, bname = "right", "link8"
            other = b2 if b1 == right_id else b1
        else:
            continue
        if other in (left_id, right_id):
            continue

        mujoco.mj_contactForce(model, data, i, wrench)
        fn = float(abs(wrench[0]))
        if fn < 1e-4:
            continue

        b_pos = data.body(bname).xpos
        b_rot = data.body(bname).xmat.reshape(3, 3)
        local_mm = (b_rot.T @ (con.pos - b_pos)) * 1000.0
        u_mm = float(np.clip(-local_mm[0] if side == "left" else local_mm[0], 0.0, 60.0))
        v_mm = float(np.clip(local_mm[1], -22.5, 22.5))
        entry = (u_mm, v_mm, fn * 1000.0)
        if side == "left":
            left_pts.append(entry)
        else:
            right_pts.append(entry)

    return left_pts, right_pts


def apply_servo_mode_gains(
    model,
    enabled: bool,
    ctrl_mode: str,
    mit_kp: float,
    mit_kd: float,
) -> None:
    """按 PV / MIT 模式与面板 Kp/Kd 实时设置 6 个关节的真实物理刚度与阻尼"""
    if not enabled:
        for act_name in ARM_ACTUATORS:
            act = model.actuator(act_name)
            act.gainprm[0] = 0.0
            act.biasprm[1] = 0.0
            act.biasprm[2] = -1.5
        return

    mode_u = ctrl_mode.upper()
    if mode_u == "PV":
        kps = PV_KP
        kvs = PV_KV
    else:
        # MIT 模式：实时按界面 Kp (基准 120) 与 Kd (基准 2.0) 缩放物理刚度与阻尼！
        kp_scale = float(np.clip(mit_kp / 120.0, 0.15, 2.5))
        kd_scale = float(np.clip(mit_kd / 2.0, 0.35, 3.0))
        kps = [b * kp_scale for b in MIT_KP_BASE]
        kvs = [b * kd_scale for b in MIT_KV_BASE]

    for act_name, kp, kv in zip(ARM_ACTUATORS, kps, kvs):
        act = model.actuator(act_name)
        act.gainprm[0] = float(kp)
        act.biasprm[1] = float(-kp)
        act.biasprm[2] = float(-kv)


def step_with_gravity_comp(
    model,
    data,
    arm_dof_cols: List[int],
    robot_body_ids: List[int],
    enabled: bool,
    gravity_comp: bool,
    block_link_perturbation: bool,
) -> None:
    """
    执行单步 500 Hz 物理推进：
    - 使用 mj_step1 -> 施加精确 qfrc_bias 重力/科氏力补偿 -> 屏蔽误拖连杆外力 -> mj_step2，
      实现零滞后精确重力补偿！
    """
    import mujoco

    mujoco.mj_step1(model, data)
    data.qfrc_applied[:] = 0.0
    if enabled and gravity_comp:
        for dof in arm_dof_cols:
            data.qfrc_applied[dof] = data.qfrc_bias[dof]
    if block_link_perturbation:
        for bid in robot_body_ids:
            data.xfrc_applied[bid, :] = 0.0
    mujoco.mj_step2(model, data)


def solve_mocap_drag_ik(
    model,
    ik_data,
    arm_dof_cols: List[int],
    site_id: int,
    q_seed: np.ndarray,
    target_pos: np.ndarray,
    target_z: np.ndarray,
    soft_min_rad: np.ndarray,
    soft_max_rad: np.ndarray,
    max_iters: int = 16,
) -> Tuple[np.ndarray, float]:
    """
    专为 3D 绿球实时拖拽优化的 6-DOF 热启动多步迭代 IK：
    - 从指令关节角 q_seed 起算（彻底不受重力下垂静差干扰，拖 2mm 立刻解出精确 2mm 位移！）
    - 强权重锁住姿态轴 target_z（垂直向下或锁定当前姿态），零空间贴近 q_seed 杜绝手腕歪扭翻转！
    """
    import mujoco

    q = np.clip(q_seed.copy(), soft_min_rad, soft_max_rad)
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    jacr = np.zeros((3, model.nv), dtype=np.float64)

    pos_err = 1e9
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

        if pos_err < 0.0006 and rot_err < 0.015:
            break

        mujoco.mj_jacSite(model, ik_data, jacp, jacr, site_id)
        Jp = jacp[:, arm_dof_cols]
        Jr = jacr[:, arm_dof_cols]
        J = np.vstack([Jp, Jr * 0.42])
        err_vec = np.concatenate([e_pos, e_rot * 0.42])
        J_pinv = J.T @ np.linalg.solve(J @ J.T + 0.006 * np.eye(6), np.eye(6))
        dq_task = J_pinv @ err_vec
        dq_null = 0.06 * ((np.eye(6) - J_pinv @ J) @ (q_seed - q))
        dq = np.clip(dq_task + dq_null, -0.22, 0.22)
        q = np.clip(q + 0.78 * dq, soft_min_rad, soft_max_rad)

    return q, pos_err


class _SyncTrajectoryRunner:
    """500 Hz 严格 6 轴时间同步 7 段限加加速度 S 曲线执行器（与真机 1:1 共享 smooth_motion 动力学曲线）。"""

    def __init__(self) -> None:
        self.active = False
        self.traj: Optional[Any] = None
        self.duration: float = 0.0
        self.elapsed: float = 0.0
        self.mode: str = "MoveL"

    def load(self, q_path_rad: List[np.ndarray], max_vel_rad_s: float, mode: str = "MoveL") -> None:
        from studio.core.smooth_motion import (
            DEFAULT_MAX_ACCEL_RAD_S2,
            DEFAULT_MAX_JERK_RAD_S3,
            MultiAxisSCurveTrajectory,
        )

        pts = np.asarray(q_path_rad, dtype=np.float64)
        if pts.ndim != 2 or len(pts) < 2:
            self.active = False
            return
        v_lim = max(0.20, float(max_vel_rad_s))
        self.traj = MultiAxisSCurveTrajectory(
            pts,
            v_max_rad_s=v_lim,
            a_max_rad_s2=DEFAULT_MAX_ACCEL_RAD_S2,
            j_max_rad_s3=DEFAULT_MAX_JERK_RAD_S3,
        )
        self.duration = self.traj.duration
        self.elapsed = 0.0
        self.mode = mode
        self.active = self.duration > 1e-5

    def clear(self) -> None:
        self.active = False
        self.traj = None

    def step(self, dt: float) -> Optional[np.ndarray]:
        if not self.active or self.traj is None:
            return None
        self.elapsed += dt
        q_now, _, _ = self.traj.sample(min(self.elapsed, self.duration))
        if self.elapsed >= self.duration:
            q_now = self.traj.pts[-1].copy()
            self.active = False
        return q_now


def mujoco_sim_worker(
    cmd_q: mp.Queue,
    state_q: mp.Queue,
    d405_qpos_q: mp.Queue,
    stop_evt: mp.Event,
    launch_viewer: bool = True,
) -> None:
    """独立进程：500 Hz 物理 + 精确重力补偿 + MIT/PV 物理模式 + 1:1 绿球 IK + MoveL 轨迹"""
    import mujoco
    from studio.core.safety_guard import SafetyGuard
    from robot_core.safety_guard import finite_vector
    from robot_core.safety_config import finite_number
    from studio.core.trajectory_planner import TrajectoryPlanner
    from studio.sim.scene_builder import (
        DEFAULT_OBJECTS,
        build_workbench_model,
        load_sim2real_calibration,
    )
    from studio.tactile.gripper_force_ctrl import (
        AdaptiveTactileGripperController,
        TactileGraspProfileManager,
        extract_features_from_sim_contacts,
    )

    cfg = load_sim2real_calibration()
    tz = float(cfg["workbench"].get("table_z_offset_m", 0.0))
    anchors = cfg.get("calibration_anchors", {})
    safety = SafetyGuard.load()

    model, data = build_workbench_model()
    fk_data = mujoco.MjData(model)
    ik_drag_data = mujoco.MjData(model)
    planner = TrajectoryPlanner(model, safety)
    traj_runner = _SyncTrajectoryRunner()
    force_ctrl = AdaptiveTactileGripperController(TactileGraspProfileManager().profile)

    ik_mocap_id = int(model.body("ik_target").mocapid[0])
    ik_geom_id = int(model.geom("ik_target_geom").id)
    pick_mocap_id = int(model.body("pick_marker").mocapid[0])
    traj_dot_mocap_ids = [int(model.body(f"traj_dot_{i}").mocapid[0]) for i in range(NUM_TRAJ_DOTS)]
    ws_dot_mocap_ids = [int(model.body(f"ws_dot_{i}").mocapid[0]) for i in range(16)]
    arm_dof_cols = [int(model.joint(j).dofadr[0]) for j in ARM_JOINTS]
    robot_body_ids = [int(model.body(b).id) for b in ROBOT_BODIES]
    grasp_site_id = int(model.site("grasp_center").id)

    soft_min_rad = safety.soft_min_rad.copy()
    soft_max_rad = safety.soft_max_rad.copy()

    target_joints = np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)
    cmd_joints = target_joints.copy()
    target_gripper = 1000.0
    cmd_gripper = 1000.0

    speed_setting = 30.0
    enabled = True
    ctrl_mode = "MIT"
    mit_kp = float(safety.mit_kp_default)
    mit_kd = float(safety.mit_kd_default)
    gravity_comp = True
    mocap_ik = False
    mocap_orient_mode = "lock"       # 默认锁定当前姿态，开启 3D 绿球零突跳！
    locked_z_axis = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    last_mocap_ball_pos = data.site("grasp_center").xpos.copy()
    panel_owns_pose = False
    cam_enabled = True
    cam_mode = "dual_rgb"
    real_mirror = False
    workspace_fault = ""
    safety_block_enabled = safety.block_unsafe
    last_cmd_alert: Optional[Dict[str, Any]] = None
    last_cmd_alert_until = 0.0
    last_plan_msg = ""

    # 初始化默认 MIT 刚度与阻尼
    apply_servo_mode_gains(model, enabled=enabled, ctrl_mode=ctrl_mode, mit_kp=mit_kp, mit_kd=mit_kd)

    viewer = None
    if launch_viewer:
        import mujoco.viewer

        viewer = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
        viewer.cam.lookat[:] = [0.24, 0.0, tz + 0.14]
        viewer.cam.distance = 1.02
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -26.0

    def _post_cmd_alert(level: str, message: str, duration: float = 3.5) -> None:
        nonlocal last_cmd_alert, last_cmd_alert_until
        last_cmd_alert = {"level": level, "message": message}
        last_cmd_alert_until = time.perf_counter() + duration

    def _set_ball_color(rgba: np.ndarray) -> None:
        model.geom_rgba[ik_geom_id] = rgba

    def _hide_traj_preview() -> None:
        for mid in traj_dot_mocap_ids:
            data.mocap_pos[mid] = [0.28, 0.0, tz - 1.0]

    def _update_ws_overlay(x0: float, x1: float, y0: float, y1: float, zt: float) -> None:
        corners = [
            np.array([x0, y0, zt + 0.004]),
            np.array([x1, y0, zt + 0.004]),
            np.array([x1, y1, zt + 0.004]),
            np.array([x0, y1, zt + 0.004]),
        ]
        slot = 0
        for edge in range(4):
            p_a = corners[edge]
            p_b = corners[(edge + 1) % 4]
            for k in range(4):
                a = k / 4.0
                data.mocap_pos[ws_dot_mocap_ids[slot]] = (1.0 - a) * p_a + a * p_b
                slot += 1

    # 默认显示工作垫高亮边界
    _wz0 = cfg.get("work_zone", {})
    _update_ws_overlay(
        float(_wz0.get("x_min", 0.12)),
        float(_wz0.get("x_max", 0.48)),
        float(_wz0.get("y_min", -0.24)),
        float(_wz0.get("y_max", 0.24)),
        tz,
    )

    def _show_traj_preview(xyz_path: List[np.ndarray]) -> None:
        if not xyz_path:
            _hide_traj_preview()
            return
        n = len(xyz_path)
        idxs = np.linspace(0, n - 1, NUM_TRAJ_DOTS)
        for slot, fidx in enumerate(idxs):
            i0 = int(np.floor(fidx))
            i1 = min(n - 1, i0 + 1)
            a = float(fidx - i0)
            data.mocap_pos[traj_dot_mocap_ids[slot]] = (1.0 - a) * xyz_path[i0] + a * xyz_path[i1]

    def _max_vel_rad_s() -> float:
        return max(0.30, speed_setting / 32.0)

    def _clamp_ball_to_safe_workspace(pos: np.ndarray) -> Tuple[np.ndarray, bool, bool]:
        """将绿球位置安全钳制在工作空间内，返回 (clamped_pos, hit_danger_fence, near_boundary)"""
        p = pos.copy()
        hit_danger = False
        near_edge = False
        z_floor = tz + safety.grasp_z_min
        z_ceil = tz + safety.z_max

        if p[2] < z_floor:
            p[2] = z_floor
            hit_danger = True
        elif p[2] > z_ceil:
            p[2] = z_ceil
            hit_danger = True

        if p[0] < safety.x_min or p[0] > safety.x_max:
            p[0] = float(np.clip(p[0], safety.x_min, safety.x_max))
            hit_danger = True
        if p[1] < safety.y_min or p[1] > safety.y_max:
            p[1] = float(np.clip(p[1], safety.y_min, safety.y_max))
            hit_danger = True

        # 球面可达半径钳制（以肩关节 [0, 0, tz+0.134] 为球心）
        shoulder = np.array([0.0, 0.0, tz + 0.134], dtype=np.float64)
        vec = p - shoulder
        r = float(np.linalg.norm(vec))
        if r > safety.max_reach:
            p = shoulder + vec * (safety.max_reach / r)
            if p[2] < z_floor:
                p[2] = z_floor
            hit_danger = True
        elif r > safety.max_reach * 0.90 or p[2] < z_floor + 0.012:
            near_edge = True

        return p, hit_danger, near_edge

    def _checked_joint_plan(goal):
        # Servo lag can put the measured pose and the next command on different paths.
        measured = np.array([data.joint(j).qpos[0] for j in ARM_JOINTS])
        result = planner.plan_joint_sync(measured, goal, base_qpos=data.qpos)
        if result.ok and not np.array_equal(cmd_joints, measured):
            result = planner.plan_joint_sync(cmd_joints.copy(), goal, base_qpos=data.qpos)
        return result

    def _accept_direct_joint_target(q_rad_candidate: np.ndarray, silent_warn: bool = False) -> bool:
        nonlocal target_joints
        plan = _checked_joint_plan(q_rad_candidate)
        if not plan.ok:
            _post_cmd_alert("danger", plan.reason, duration=2.5)
            return False
        fk_data.qpos[:] = data.qpos
        rep = safety.check_fk_pose_safety(model, fk_data, q_rad_candidate)
        if rep.invalid_input or rep.blocked:
            _post_cmd_alert("danger", rep.summary_text, duration=2.5)
            return False
        q_clamped = np.deg2rad(rep.clamped_joints_deg)
        if not silent_warn:
            if rep.level == "danger":
                _post_cmd_alert("danger", rep.summary_text, duration=2.0)
            elif rep.level == "warn":
                _post_cmd_alert("warn", rep.summary_text, duration=1.5)
        traj_runner.clear()
        target_joints = q_clamped
        return True

    def _execute_planned_cartesian(t_pos: np.ndarray, mode: str, arch_h: float, gripper_after: Optional[float] = None) -> bool:
        nonlocal target_joints, target_gripper, last_plan_msg
        if gripper_after is not None:
            try:
                gripper_after = finite_number(gripper_after, "gripper")
            except ValueError:
                _post_cmd_alert("danger", "无效夹爪目标", duration=2.5)
                return False
        error = safety.start_error([data.joint(j).qpos[0] for j in ARM_JOINTS])
        if error:
            _post_cmd_alert("danger", error, duration=4.5)
            return False
        res = planner.plan_cartesian(
            q_start_rad=cmd_joints.copy(),
            target_xyz=t_pos,
            mode=mode,
            arch_clearance_m=arch_h,
            base_qpos=data.qpos,
            safety_block_enabled=safety_block_enabled,
        )
        if not res.ok:
            _hide_traj_preview()
            last_plan_msg = f"拦截: {res.reason}"
            _post_cmd_alert("danger", res.reason, duration=4.5)
            return False

        _show_traj_preview(res.xyz_path)
        traj_runner.load(res.q_path_rad, max_vel_rad_s=_max_vel_rad_s(), mode=res.mode)
        target_joints = res.q_path_rad[-1].copy()
        if gripper_after is not None:
            force_ctrl.stop()
            target_gripper = float(np.clip(gripper_after, 0.0, 1000.0))
        last_plan_msg = (
            f"✓ {res.mode} 全路径预检通过：{len(res.q_path_rad)} 节点, 路程 {res.total_cart_dist_m*100:.1f} cm, "
            f"预计 {traj_runner.duration:.2f}s"
        )
        return True

    def _execute_planned_joint_sync(q_end_rad: np.ndarray) -> bool:
        nonlocal target_joints, last_plan_msg
        res = _checked_joint_plan(q_end_rad)
        if not res.ok:
            _hide_traj_preview()
            last_plan_msg = f"拦截: {res.reason}"
            _post_cmd_alert("danger", res.reason, duration=4.5)
            return False

        _show_traj_preview(res.xyz_path)
        traj_runner.load(res.q_path_rad, max_vel_rad_s=_max_vel_rad_s(), mode="MoveJ")
        target_joints = res.q_path_rad[-1].copy()
        last_plan_msg = f"✓ MoveJ 6轴同步预检通过：最大关节跨度 {res.max_joint_span_deg:.1f}°, 预计 {traj_runner.duration:.2f}s"
        return True

    def _apply_state(cmd):
        nonlocal panel_owns_pose, target_gripper
        grip = cmd.get("gripper")
        try:
            if grip is not None:
                grip = float(np.clip(finite_number(grip, "gripper"), 0., 1000.))
            joints = cmd.get("joints_deg")
            if joints is not None:
                q = np.deg2rad(finite_vector(joints, 6, "joints_deg"))
        except (ValueError, TypeError, OverflowError):
            _post_cmd_alert("danger", "无效关节或夹爪目标", duration=2.5)
            return False
        if joints is not None:
            accept = _execute_planned_joint_sync if cmd.get("sync_plan", False) else _accept_direct_joint_target
            if not accept(q):
                return False
            panel_owns_pose = True
        if grip is not None:
            force_ctrl.stop()
            target_gripper = grip
        return True

    def _switch_workspace(cmd):
        """Runs on the sole simulation thread, before the next control tick."""
        nonlocal cmd_joints, target_joints, cmd_gripper, target_gripper, tz
        nonlocal mocap_ik, panel_owns_pose, last_plan_msg, workspace_fault

        # The previous plan and direct target both belong to the old fence.
        traj_runner.clear()
        force_ctrl.stop()
        mocap_ik = False
        panel_owns_pose = False
        _hide_traj_preview()
        last_plan_msg = "工作区变更，旧目标已撤销"
        try:
            safety.apply_workspace_bounds(
                str(cmd.get("zone_id", "active")), str(cmd.get("label", "工作区")),
                cmd.get("x_min", safety.global_x_min), cmd.get("x_max", safety.global_x_max),
                cmd.get("y_min", safety.global_y_min), cmd.get("y_max", safety.global_y_max),
                cmd.get("z_table_m", tz), z_clearance_m=cmd.get("z_clearance_m"),
            )
            tz = safety.table_z_m
            if safety.x_min >= safety.x_max or safety.y_min >= safety.y_max:
                raise ValueError("工作区无有效交集")
            _update_ws_overlay(safety.x_min, safety.x_max, safety.y_min, safety.y_max, tz)
            measured = np.array([data.joint(j).qpos[0] for j in ARM_JOINTS])
            error = safety.start_error(measured)
            if error:
                raise ValueError(error)
            # Check the measured pose, not clipped joint angles or the last goal.
            fk_data.qpos[:] = data.qpos
            mujoco.mj_forward(model, fk_data)
            table = safety.check_table_clearance(fk_data)
            center = safety.check_cartesian_target(fk_data.site("grasp_center").xpos)
            if table.blocked:
                raise ValueError(table.summary_text)
            if center.blocked or any(a.level == "danger" for a in center.alerts):
                raise ValueError(center.summary_text)
            left = finite_number(data.joint("left_finger").qpos[0], "left_finger")
            right = finite_number(data.joint("right_finger").qpos[0], "right_finger")
            grip = float(np.clip(1000.0 * (1.0 - (right - left) / 0.1), 0., 1000.))
        except (TypeError, ValueError, OverflowError, KeyError, IndexError) as exc:
            workspace_fault = f"工作区切换后暂停仿真，请重新核验工作区：{exc}"
            last_plan_msg = workspace_fault
            _post_cmd_alert("danger", workspace_fault)
            return
        cmd_joints = measured.copy()
        target_joints = measured.copy()
        cmd_gripper = target_gripper = grip
        if workspace_fault:
            _post_cmd_alert("warn", "工作区已重新核验，旧目标已撤销")
        workspace_fault = ""

    dt = float(model.opt.timestep)
    substeps = 8
    frame_idx = 0

    try:
        while not stop_evt.is_set():
            t0 = time.perf_counter()

            # 1. 处理控制指令
            while True:
                try:
                    cmd = cmd_q.get_nowait()
                except queue.Empty:
                    break
                ctype = cmd.get("type")
                if ctype == "quit":
                    stop_evt.set()
                    break
                elif ctype == "set_active_workspace":
                    _switch_workspace(cmd)
                elif workspace_fault and ctype not in ("estop", "set_real_mirror", "sync_real_qpos"):
                    # Never queue a delayed restart while waiting for valid bounds.
                    continue
                elif ctype == "estop":
                    mocap_ik = False
                    traj_runner.clear()
                    force_ctrl.stop()
                    _hide_traj_preview()
                    _set_ball_color(RGBA_BALL_OK)
                    q_now = np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)
                    target_joints = q_now.copy()
                    cmd_joints = q_now.copy()
                    lf = float(data.joint("left_finger").qpos[0])
                    rf = float(data.joint("right_finger").qpos[0])
                    g_now = float(np.clip((1.0 - 0.5 * ((-lf / 0.05) + (rf / 0.05))) * 1000.0, 0.0, 1000.0))
                    target_gripper = g_now
                    cmd_gripper = g_now
                    _post_cmd_alert("danger", "🛑 急停已触发：机械臂已伺服锁停在当前位置！", duration=4.0)
                elif ctype == "set_safety_block":
                    safety_block_enabled = bool(cmd["enabled"])
                elif ctype == "set_speed":
                    speed_setting = float(np.clip(cmd["speed"], 5.0, 180.0))
                elif ctype == "set_gravity_comp":
                    gravity_comp = bool(cmd["enabled"])
                elif ctype == "set_mit_gains":
                    mit_kp = float(np.clip(cmd.get("kp", mit_kp), 20.0, 260.0))
                    mit_kd = float(np.clip(cmd.get("kd", mit_kd), 0.5, 6.0))
                    apply_servo_mode_gains(model, enabled=enabled, ctrl_mode=ctrl_mode, mit_kp=mit_kp, mit_kd=mit_kd)
                elif ctype == "set_mit_gains_per_joint":
                    kp_list = cmd.get("kp")
                    kd_list = cmd.get("kd")
                    if kp_list and kd_list and len(kp_list) >= 6 and len(kd_list) >= 6:
                        mit_kp = float(np.mean(kp_list[:6]))
                        mit_kd = float(np.mean(kd_list[:6]))
                        if enabled and ctrl_mode.upper() == "MIT":
                            for i, act_name in enumerate(ARM_ACTUATORS):
                                act = model.actuator(act_name)
                                kpi = float(np.clip(kp_list[i], 20.0, 420.0))
                                kvi = float(np.clip(kd_list[i] * 8.0, 4.0, 45.0))
                                act.gainprm[0] = kpi
                                act.biasprm[1] = -kpi
                                act.biasprm[2] = -kvi
                elif ctype == "set_real_mirror":
                    real_mirror = bool(cmd.get("enabled", False))
                    traj_runner.clear()
                    if real_mirror:
                        mocap_ik = False
                        _hide_traj_preview()
                    else:
                        q_now = np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)
                        target_joints = q_now.copy()
                        cmd_joints = q_now.copy()
                        data.qvel[:] = 0.0
                elif ctype == "sync_real_qpos":
                    if real_mirror:
                        q_deg_r = cmd.get("angles_deg")
                        g_r = cmd.get("gripper")
                        if q_deg_r is not None and len(q_deg_r) >= 6:
                            q_rad_r = np.deg2rad(q_deg_r[:6])
                            for i, jname in enumerate(ARM_JOINTS):
                                data.joint(jname).qpos[0] = float(q_rad_r[i])
                                data.joint(jname).qvel[0] = 0.0
                                data.actuator(ARM_ACTUATORS[i]).ctrl[0] = float(q_rad_r[i])
                            target_joints = q_rad_r.copy()
                            cmd_joints = q_rad_r.copy()
                        if g_r is not None:
                            closed_f = float(np.clip(1.0 - (float(g_r) / 1000.0), 0.0, 1.0))
                            data.joint("left_finger").qpos[0] = -0.05 * closed_f
                            data.joint("right_finger").qpos[0] = +0.05 * closed_f
                            data.actuator("act_left_finger").ctrl[0] = -0.05 * closed_f
                            data.actuator("act_right_finger").ctrl[0] = +0.05 * closed_f
                            target_gripper = float(g_r)
                            cmd_gripper = float(g_r)
                        mujoco.mj_forward(model, data)
                        data.mocap_pos[ik_mocap_id] = [0.28, 0.0, tz - 1.5]
                elif ctype == "switch_mode":
                    ctrl_mode = str(cmd["mode"]).upper()
                    apply_servo_mode_gains(model, enabled=enabled, ctrl_mode=ctrl_mode, mit_kp=mit_kp, mit_kd=mit_kd)
                elif ctype == "adaptive_grasp_start":
                    if enabled and not real_mirror:
                        lf = float(data.joint("left_finger").qpos[0])
                        rf = float(data.joint("right_finger").qpos[0])
                        g_now = float(np.clip((1.0 - 0.5 * ((-lf / 0.05) + (rf / 0.05))) * 1000.0, 0.0, 1000.0))
                        force_ctrl.start_grasp(g_now)
                elif ctype == "adaptive_grasp_release":
                    if enabled and not real_mirror:
                        lf = float(data.joint("left_finger").qpos[0])
                        rf = float(data.joint("right_finger").qpos[0])
                        g_now = float(np.clip((1.0 - 0.5 * ((-lf / 0.05) + (rf / 0.05))) * 1000.0, 0.0, 1000.0))
                        force_ctrl.start_release(g_now, g_open=float(cmd.get("g_open", 950.0)))
                elif ctype == "adaptive_grasp_stop":
                    force_ctrl.stop()
                elif ctype == "set_state":
                    if enabled:
                        _apply_state(cmd)
                elif ctype == "set_ik_xyz":
                    if enabled:
                        if _execute_planned_cartesian(cmd.get("xyz"), mode=cmd.get("mode", "MoveL"),
                                                      arch_h=cmd.get("arch_clearance", 0.08),
                                                      gripper_after=cmd.get("gripper")):
                            panel_owns_pose = True
                elif ctype == "set_pick_marker":
                    xyz = cmd.get("xyz")
                    data.mocap_pos[pick_mocap_id] = np.asarray(xyz, dtype=np.float64) if xyz is not None else [0.28, 0.0, tz - 0.50]
                elif ctype == "mocap_ik":
                    if "orient_mode" in cmd:
                        mocap_orient_mode = str(cmd["orient_mode"])
                    if "enabled" in cmd:
                        mocap_ik = bool(cmd["enabled"])
                    if mocap_ik:
                        traj_runner.clear()
                        _hide_traj_preview()
                        _set_ball_color(RGBA_BALL_OK)
                        cur_p = data.site("grasp_center").xpos.copy()
                        data.mocap_pos[ik_mocap_id] = cur_p
                        last_mocap_ball_pos = cur_p.copy()
                        panel_owns_pose = True
                        # 默认锁定当前姿态，开启瞬间 0 突跳；仅当显式选 vertical 时切垂直向下
                        if mocap_orient_mode == "vertical":
                            locked_z_axis = np.array([0.0, 0.0, -1.0], dtype=np.float64)
                        else:
                            locked_z_axis = data.site("grasp_center").xmat.reshape(3, 3)[:, 2].copy()
                    else:
                        _set_ball_color(RGBA_BALL_OK)
                elif ctype == "cam_config":
                    if "enabled" in cmd:
                        cam_enabled = bool(cmd["enabled"])
                    if "mode" in cmd:
                        cam_mode = str(cmd["mode"])
                elif ctype == "enable":
                    enabled = bool(cmd["enabled"])
                    traj_runner.clear()
                    apply_servo_mode_gains(model, enabled=enabled, ctrl_mode=ctrl_mode, mit_kp=mit_kp, mit_kd=mit_kd)
                    if enabled:
                        q_now = np.array([float(data.joint(j).qpos[0]) for j in ARM_JOINTS], dtype=np.float64)
                        target_joints = q_now.copy()
                        cmd_joints = q_now.copy()
                    else:
                        mocap_ik = False
                        force_ctrl.stop()
                        _hide_traj_preview()
                        _set_ball_color(RGBA_BALL_OK)
                elif ctype == "reset_objects":
                    force_ctrl.stop()
                    _hide_traj_preview()
                    for name, pos in DEFAULT_OBJECTS.items():
                        fj = data.joint(f"{name}_free")
                        fj.qpos[:] = [pos[0], pos[1], tz + pos[2], 1.0, 0.0, 0.0, 0.0]
                        fj.qvel[:] = 0.0
                    mujoco.mj_forward(model, data)

            if stop_evt.is_set():
                break

            # 2. 1:1 零滞后 6-DOF 绿球实时 IK（真机数字孪生镜像模式下跳过物理积分，保持 1:1 实时同步）
            if real_mirror or workspace_fault:
                mujoco.mj_forward(model, data)
            else:
                if enabled:
                    if mocap_ik:
                        raw_pos = data.mocap_pos[ik_mocap_id].copy()
                        ball_moved = float(np.linalg.norm(raw_pos - last_mocap_ball_pos)) > 0.0008
                        if ball_moved:
                            # 保留面板控制权，直至拖动目标通过预检。
                            t_pos, hit_fence, near_edge = _clamp_ball_to_safe_workspace(raw_pos)
                            if hit_fence and safety_block_enabled:
                                data.mocap_pos[ik_mocap_id] = t_pos
                                _set_ball_color(RGBA_BALL_DANGER)
                                _post_cmd_alert("warn", "绿球已触及安全边界（防撞桌/最大半径），已自动吸附回安全区", duration=1.5)
                            else:
                                t_pos = t_pos if safety_block_enabled else raw_pos

                            target_z = (
                                np.array([0.0, 0.0, -1.0], dtype=np.float64)
                                if mocap_orient_mode == "vertical"
                                else locked_z_axis
                            )
                            ik_drag_data.qpos[:] = data.qpos
                            q_sol, pos_err = solve_mocap_drag_ik(
                                model=model,
                                ik_data=ik_drag_data,
                                arm_dof_cols=arm_dof_cols,
                                site_id=grasp_site_id,
                                q_seed=cmd_joints,
                                target_pos=t_pos,
                                target_z=target_z,
                                soft_min_rad=soft_min_rad,
                                soft_max_rad=soft_max_rad,
                                max_iters=16,
                            )
                            accepted = _accept_direct_joint_target(q_sol, silent_warn=True)
                            if accepted:
                                panel_owns_pose = False

                            cur_dist = float(np.linalg.norm(t_pos - data.site("grasp_center").xpos))
                            if (hit_fence and safety_block_enabled) or not accepted or pos_err > 0.015:
                                _set_ball_color(RGBA_BALL_DANGER)
                                if not accepted:
                                    data.mocap_pos[ik_mocap_id] = data.site("grasp_center").xpos.copy()
                            elif near_edge or cur_dist > 0.04 or pos_err > 0.005:
                                _set_ball_color(RGBA_BALL_WARN)
                            else:
                                _set_ball_color(RGBA_BALL_OK)
                            last_mocap_ball_pos = data.mocap_pos[ik_mocap_id].copy()
                        elif panel_owns_pose:
                            # 控制板正在微调细节 -> 绿球平滑跟随机械臂新位姿，与控制板 100% 双向兼容！
                            cur_p = data.site("grasp_center").xpos.copy()
                            data.mocap_pos[ik_mocap_id] = cur_p
                            last_mocap_ball_pos = cur_p.copy()
                            if mocap_orient_mode != "vertical":
                                locked_z_axis = data.site("grasp_center").xmat.reshape(3, 3)[:, 2].copy()
                            _set_ball_color(RGBA_BALL_OK)
                    else:
                        cur_p = data.site("grasp_center").xpos.copy()
                        data.mocap_pos[ik_mocap_id] = cur_p
                        last_mocap_ball_pos = cur_p.copy()

                # 2.5 V5.3 仿真 1:1 连续自适应压触力控步进 (~62.5 Hz，与真机共用同一状态机)
                if enabled and force_ctrl.is_active:
                    lf_c = float(data.joint("left_finger").qpos[0])
                    rf_c = float(data.joint("right_finger").qpos[0])
                    g_now_c = float(np.clip((1.0 - 0.5 * ((-lf_c / 0.05) + (rf_c / 0.05))) * 1000.0, 0.0, 1000.0))
                    lc_fc, rc_fc = _extract_raw_finger_contacts(model, data)
                    feat_sim = extract_features_from_sim_contacts(lc_fc, rc_fc)
                    g_fc_cmd, _, _ = force_ctrl.step(substeps * dt, g_now_c, feat_sim, m7_temp_c=32.0)
                    target_gripper = float(np.clip(g_fc_cmd, 0.0, 1000.0))

                # 3. 500 Hz 物理步进 + 精确重力补偿 + 6轴同步跟踪
                # 绿球拖拽时给予更轻快跟手的最大跟踪速度，保证指哪跟哪零迟滞
                max_vel = max(2.4, speed_setting / 14.0) if mocap_ik else _max_vel_rad_s()
                max_step_q = max_vel * dt
                max_g_step = max(350.0, speed_setting * 18.0) * dt

                for _ in range(substeps):
                    if enabled:
                        if traj_runner.active:
                            q_interp = traj_runner.step(dt)
                            if q_interp is not None:
                                cmd_joints = np.clip(q_interp, soft_min_rad, soft_max_rad)
                        else:
                            err_q = target_joints - cmd_joints
                            max_err = float(np.max(np.abs(err_q)))
                            if max_err > 0:
                                candidate = (target_joints.copy() if max_err <= max_step_q else
                                             np.clip(cmd_joints + err_q * (max_step_q / max_err),
                                                     soft_min_rad, soft_max_rad))
                                # Servo ticks do not generally coincide with planner samples.
                                fk_data.qpos[:] = data.qpos
                                check = safety.check_fk_pose_safety(model, fk_data, candidate)
                                if check.blocked or check.invalid_input:
                                    target_joints = cmd_joints.copy()
                                    _post_cmd_alert("danger", check.summary_text, duration=2.5)
                                else:
                                    cmd_joints = candidate

                        g_err = target_gripper - cmd_gripper
                        if abs(g_err) <= max_g_step:
                            cmd_gripper = target_gripper
                        else:
                            cmd_gripper += np.sign(g_err) * max_g_step

                        for i, act_name in enumerate(ARM_ACTUATORS):
                            data.actuator(act_name).ctrl[0] = float(cmd_joints[i])
                        closed_frac = float(np.clip(1.0 - (cmd_gripper / 1000.0), 0.0, 1.0))
                        data.actuator("act_left_finger").ctrl[0] = -0.05 * closed_frac
                        data.actuator("act_right_finger").ctrl[0] = +0.05 * closed_frac

                    step_with_gravity_comp(
                        model=model,
                        data=data,
                        arm_dof_cols=arm_dof_cols,
                        robot_body_ids=robot_body_ids,
                        enabled=enabled,
                        gravity_comp=gravity_comp,
                        block_link_perturbation=mocap_ik,
                    )

            # 4. 同步原生 MuJoCo 3D 窗
            if viewer is not None:
                if not viewer.is_running():
                    _put_latest(state_q, {"viewer_alive": False})
                    stop_evt.set()
                    break
                viewer.sync()

            # 5. 发布状态包
            frame_idx += 1
            if frame_idx % 4 == 0:
                q_rad = [float(data.joint(j).qpos[0]) for j in ARM_JOINTS]
                lf = float(data.joint("left_finger").qpos[0])
                rf = float(data.joint("right_finger").qpos[0])
                g_val = float(np.clip((1.0 - 0.5 * ((-lf / 0.05) + (rf / 0.05))) * 1000.0, 0.0, 1000.0))
                tool_pos = data.body("tool0").xpos.copy()
                tool_rot = data.body("tool0").xmat.reshape(3, 3).copy()
                grasp_pos = data.site("grasp_center").xpos.copy()
                left_c, right_c = _extract_raw_finger_contacts(model, data)

                rt_safety = safety.inspect_mujoco_runtime(model, data).to_dict()
                if workspace_fault:
                    rt_safety.update(level="danger", blocked=True, summary=workspace_fault)
                elif last_cmd_alert is not None and time.perf_counter() < last_cmd_alert_until:
                    order = {"ok": 0, "warn": 1, "danger": 2}
                    if order.get(last_cmd_alert["level"], 0) >= order.get(rt_safety["level"], 0):
                        rt_safety["level"] = last_cmd_alert["level"]
                        rt_safety["summary"] = last_cmd_alert["message"]
                else:
                    last_cmd_alert = None

                scene_points = [
                    ("red_cube", "红方块中心", data.body("red_cube").xpos.tolist()),
                    ("blue_cylinder", "蓝圆柱中心", data.body("blue_cylinder").xpos.tolist()),
                    ("green_block", "绿长方体中心", data.body("green_block").xpos.tolist()),
                    ("grasp_center", "夹持中心 grasp", grasp_pos.tolist()),
                    ("tool0", "末端 tool0", tool_pos.tolist()),
                    ("base_link", "底座原点 base", data.body("base_link").xpos.tolist()),
                ]
                for aname, apos in anchors.items():
                    scene_points.append((aname, f"标定锚点 {aname[:2]}", [float(apos[0]), float(apos[1]), tz + float(apos[2])]))

                fc_st = force_ctrl.get_status()
                _put_latest(
                    state_q,
                    {
                        "viewer_alive": True,
                        "workspace_fault": workspace_fault,
                        "angles_deg": [float(np.rad2deg(a)) for a in q_rad],
                        "target_angles_deg": np.rad2deg(target_joints).tolist(),
                        "gripper": g_val,
                        "tool_pos": tool_pos.tolist(),
                        "grasp_pos": grasp_pos.tolist(),
                        "tool_rpy_deg": _rot_to_rpy_deg(tool_rot),
                        "left_contacts": left_c,
                        "right_contacts": right_c,
                        "scene_points": scene_points,
                        "safety": rt_safety,
                        "traj_busy": bool(traj_runner.active),
                        "plan_msg": last_plan_msg,
                        "enabled": enabled,
                        "mode": ctrl_mode,
                        "gravity_comp": gravity_comp,
                        "gripper_force": {
                            "state": fc_st.state,
                            "force_mn": fc_st.force_mn,
                            "target_force_mn": fc_st.target_force_mn,
                            "kp7_cmd": fc_st.kp7_cmd,
                            "slip_events": fc_st.slip_events,
                            "descriptor": fc_st.strategy.descriptor if fc_st.strategy is not None else "",
                            "message": fc_st.message,
                        },
                    },
                )

            if cam_enabled and not real_mirror and frame_idx % 6 == 0:
                _put_latest(
                    d405_qpos_q,
                    (data.qpos.copy(), data.mocap_pos.copy(), data.mocap_quat.copy(), cam_mode),
                )

            elapsed = time.perf_counter() - t0
            sleep_t = substeps * dt - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)
    finally:
        for _q in (state_q, d405_qpos_q):
            try:
                _q.cancel_join_thread()
            except Exception:
                pass
        if viewer is not None:
            try:
                viewer.close()
            except Exception:
                pass


def d405_render_worker(
    d405_qpos_q: mp.Queue,
    d405_img_q: mp.Queue,
    stop_evt: mp.Event,
) -> None:
    """独立高清 480×360 多视角相机渲染进程"""
    import mujoco
    from studio.sim.scene_builder import build_workbench_model

    model, data = build_workbench_model()

    def _capture(renderer: mujoco.Renderer, cam_name: str) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
        renderer.update_scene(data, camera=cam_name)
        rgb = renderer.render().copy()
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera=cam_name)
        depth_m = renderer.render().copy().astype(np.float32)
        renderer.disable_depth_rendering()
        cam_pos = data.camera(cam_name).xpos.copy()
        cam_xmat = data.camera(cam_name).xmat.reshape(3, 3).copy()
        fovy = float(model.camera(cam_name).fovy[0])
        meta = {
            "cam_name": cam_name,
            "depth_m": depth_m,
            "cam_pos": cam_pos,
            "cam_xmat": cam_xmat,
            "fovy": fovy,
        }
        return rgb, depth_m, meta

    try:
        with mujoco.Renderer(model, height=CAM_H, width=CAM_W) as renderer:
            while not stop_evt.is_set():
                try:
                    qpos, mpos, mquat, cam_mode = d405_qpos_q.get(timeout=0.15)
                except queue.Empty:
                    continue
                data.qpos[:] = qpos
                data.mocap_pos[:] = mpos
                data.mocap_quat[:] = mquat
                mujoco.mj_forward(model, data)

                if cam_mode == "overhead_rgbd":
                    rgb, depth_m, meta = _capture(renderer, "table_overhead")
                    center_mm = float(depth_m[CAM_H // 2, CAM_W // 2] * 1000.0)
                    payload = {
                        "mode": cam_mode,
                        "left_img": rgb,
                        "left_title": "工作台正俯视 — 彩色图 (左键点选 3D 坐标 / 双击直达)",
                        "left_meta": meta,
                        "right_img": _colorize_depth(depth_m, 100.0, 900.0),
                        "right_title": f"工作台正俯视 — 深度图 (中心 {center_mm:.0f} mm)",
                        "right_meta": meta,
                    }
                elif cam_mode == "dual_rgb":
                    w_rgb, _, w_meta = _capture(renderer, "wrist_d405")
                    o_rgb, _, o_meta = _capture(renderer, "table_overhead")
                    payload = {
                        "mode": cam_mode,
                        "left_img": w_rgb,
                        "left_title": "腕部 D405 — 彩色图 (左键点选 3D 坐标)",
                        "left_meta": w_meta,
                        "right_img": o_rgb,
                        "right_title": "工作台正俯视 — 彩色图 (左键点选 3D 坐标)",
                        "right_meta": o_meta,
                    }
                else:
                    rgb, depth_m, meta = _capture(renderer, "wrist_d405")
                    center_mm = float(depth_m[CAM_H // 2, CAM_W // 2] * 1000.0)
                    payload = {
                        "mode": cam_mode,
                        "left_img": rgb,
                        "left_title": "腕部 D405 — 彩色图 (左键点选 3D 坐标 / 双击直达)",
                        "left_meta": meta,
                        "right_img": _colorize_depth(depth_m, 50.0, 700.0),
                        "right_title": f"腕部 D405 — 深度图 (中心 {center_mm:.0f} mm)",
                        "right_meta": meta,
                    }

                _put_latest(d405_img_q, payload)
    except Exception as exc:
        print(f"[D405Worker] 渲染进程退出: {exc}")
    finally:
        try:
            d405_img_q.cancel_join_thread()
        except Exception:
            pass
