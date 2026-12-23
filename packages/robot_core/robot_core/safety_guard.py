"""Alicia-M safety checks. Callers provide the resolved configuration and table height."""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from robot_core.safety_config import finite_number, validate_fence
from robot_core.workspace_transition import WorkspaceBounds

ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
ROBOT_BODY_NAMES = (
    "base_link", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "link8"
)
NON_FINGER_ARM_BODIES = ("link1", "link2", "link3", "link4", "link5", "link6")
WRIST_CHECK_BODIES = ("link4", "link5", "link6")
TIP_SITES = ("left_tip_site", "right_tip_site")
TABLE_PARTS = TIP_SITES + WRIST_CHECK_BODIES


@dataclass
class SafetyAlert:
    """单条安全警报"""
    level: str        # "ok" | "warn" | "danger"
    code: str         # 机器可读分类码，如 SOFT_LIMIT / TABLE_FLOOR / SELF_COLLISION / PENETRATION
    message: str      # 中文清晰提示


@dataclass
class SafetyReport:
    """综合安全检查结果"""
    level: str = "ok"                     # 最高严重等级："ok" | "warn" | "danger"
    blocked: bool = False                 # 是否拦截本次运动指令
    clamped_joints_deg: Optional[List[float]] = None
    alerts: List[SafetyAlert] = field(default_factory=list)
    min_clearance_mm: Optional[float] = None
    max_penetration_mm: float = 0.0

    @property
    def invalid_input(self) -> bool:
        return any(alert.code == "INVALID_SAFETY_INPUT" for alert in self.alerts)

    @property
    def summary_text(self) -> str:
        if not self.alerts:
            if self.min_clearance_mm is not None:
                return f"安全正常 | 距桌面最小净空 {self.min_clearance_mm:.1f} mm"
            return "安全正常 | 关节角度与碰撞状态均在安全范围内"
        return "；".join(a.message for a in self.alerts[:3])

    def to_dict(self) -> Dict[str, Any]:
        return {
            "level": self.level,
            "blocked": self.blocked,
            "summary": self.summary_text,
            "alerts": [{"level": a.level, "code": a.code, "message": a.message} for a in self.alerts],
            "min_clearance_mm": self.min_clearance_mm,
            "max_penetration_mm": round(self.max_penetration_mm, 2),
        }


@dataclass
class TableSafetyReport(SafetyReport):
    """Signed height above the table and remaining margin to each limit, in mm."""

    clearance_mm: Dict[str, float] = field(default_factory=dict)
    margin_mm: Dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {**super().to_dict(), "clearance_mm": dict(self.clearance_mm),
                "margin_mm": dict(self.margin_mm)}


def _bump_level(cur: str, new: str) -> str:
    order = {"ok": 0, "warn": 1, "danger": 2}
    return new if order.get(new, 0) > order.get(cur, 0) else cur


def _invalid(field: str) -> SafetyReport:
    return SafetyReport(level="danger", blocked=True, alerts=[
        SafetyAlert("danger", "INVALID_SAFETY_INPUT", f"安全输入无效，禁止运动：{field}")])


def finite_vector(values, size: int, field: str) -> np.ndarray:
    """Require exactly one flat vector, without truncation or string coercion."""
    if not isinstance(values, (list, tuple, np.ndarray, range)) or np.shape(values) != (size,):
        raise ValueError(field)
    return np.array([finite_number(x, field) for x in values], dtype=float)


class SafetyGuard:
    """仿真 & 真机共用的统一安全护栏"""

    def __init__(self, cfg: Dict[str, Any], table_z_m: float) -> None:
        self.cfg = cfg
        self.table_z_m = finite_number(table_z_m, "table_z_m")

        jcfg = cfg["joints"]
        self.hard_min_deg = np.asarray(jcfg["hard_min_deg"], dtype=np.float64)
        self.hard_max_deg = np.asarray(jcfg["hard_max_deg"], dtype=np.float64)
        self.soft_min_deg = np.asarray(jcfg["soft_min_deg"], dtype=np.float64)
        self.soft_max_deg = np.asarray(jcfg["soft_max_deg"], dtype=np.float64)
        self.soft_min_rad = np.deg2rad(self.soft_min_deg)
        self.soft_max_rad = np.deg2rad(self.soft_max_deg)
        self.warn_margin_deg = float(jcfg.get("warning_margin_deg", 6.0))

        wf = cfg["workspace_fence"]
        validate_fence(wf, "SafetyGuard")
        self.global_x_min = float(wf["x_min_m"])
        self.global_x_max = float(wf["x_max_m"])
        self.global_y_min = float(wf["y_min_m"])
        self.global_y_max = float(wf["y_max_m"])
        self.global_table_z_m = float(table_z_m)

        self.x_min = self.global_x_min
        self.x_max = self.global_x_max
        self.y_min = self.global_y_min
        self.y_max = self.global_y_max
        self.z_max = float(wf["z_max_m"])
        self.max_reach = float(wf["max_reach_m"])
        self.grasp_z_min = float(wf["grasp_center_z_min_m"])
        self.global_grasp_z_min = self.grasp_z_min
        self.tip_z_min = float(wf["fingertip_z_min_m"])
        self.wrist_z_min = float(wf["wrist_link_z_min_m"])
        self.active_workspace_id: str = "global"
        self.active_workspace_label: str = "全局安全围栏"

        cm = cfg["collision_monitor"]
        self.table_pen_warn_m = float(cm["table_penetration_warn_m"])
        self.obj_pen_warn_m = float(cm["object_penetration_warn_m"])
        self.table_force_warn_n = float(cm["table_force_warn_n"])
        self.contact_force_warn_n = float(cm["contact_force_warn_n"])
        self.block_unsafe = bool(cm.get("block_unsafe_commands", True))

        rs = cfg["real_robot_safety"]
        self.real_default_speed = float(rs["default_speed"])
        self.real_max_speed = float(rs["max_speed"])
        self.max_single_step_deg = float(rs["max_single_step_deg"])
        self.interp_step_deg = float(rs["interp_step_deg"])
        self.mit_kp_default = float(rs["mit_kp_default"])
        self.mit_kp_max = float(rs["mit_kp_max"])
        self.mit_kd_default = float(rs["mit_kd_default"])
        self.mit_kd_min = float(rs["mit_kd_min"])
        self.mit_kp_per_joint_default = [
            float(x) for x in rs.get("mit_kp_per_joint_default", [150.0, 200.0, 185.0, 130.0, 115.0, 95.0, 150.0])
        ][:7]
        self.mit_kd_per_joint_default = [
            float(x) for x in rs.get("mit_kd_per_joint_default", [1.6, 2.0, 1.8, 1.3, 1.2, 1.0, 1.8])
        ][:7]
        self.mit_kp_per_joint_max = [
            float(x) for x in rs.get("mit_kp_per_joint_max", [260.0, 320.0, 300.0, 220.0, 200.0, 180.0, 240.0])
        ][:7]
        self.mit_kd_per_joint_max = [
            float(x) for x in rs.get("mit_kd_per_joint_max", [2.8, 3.0, 2.8, 2.2, 2.0, 1.8, 2.5])
        ][:7]
        self.mit_gravity_comp_scale = float(rs.get("mit_gravity_comp_scale", 0.65))
        self.mit_presets: Dict[str, Dict[str, Any]] = dict(rs.get("mit_presets", {}))
        self.mit_autotune_cfg: Dict[str, Any] = dict(
            rs.get(
                "mit_autotune",
                {
                    "safe_center_joints_deg": [0.0, -55.0, -55.0, 0.0, -45.0, 0.0],
                    "sweep_amp_deg": 12.0,
                    "max_sweep_amp_deg": 18.0,
                    "sweep_period_s": 2.2,
                    "target_score": 90.0,
                    "max_outer_iters": 5,
                    "max_torque_nm": [18.0, 20.0, 18.0, 7.0, 7.0, 7.0],
                    "max_temp_c": 65.0,
                },
            )
        )
        self.mit_speed_table: Dict[str, Dict[str, Any]] = self._init_speed_table(rs.get("mit_speed_table"))
        self.safe_park_joints_deg = [float(x) for x in rs["safe_park_joints_deg"]]
        self.gripper_hold_warn_sec = float(rs.get("gripper_hold_warn_sec", 30.0))

    def _init_speed_table(self, raw_table: Any) -> Dict[str, Dict[str, Any]]:
        """加载并标准化 8 档速度分段 MIT 增益调度表 (11-15 ~ 46-50)。"""
        default_bands = [
            ("11-15", 11, 15, 0.88),
            ("16-20", 16, 20, 1.00),
            ("21-25", 21, 25, 1.10),
            ("26-30", 26, 30, 1.20),
            ("31-35", 31, 35, 1.28),
            ("36-40", 36, 40, 1.36),
            ("41-45", 41, 45, 1.44),
            ("46-50", 46, 50, 1.52),
        ]
        out: Dict[str, Dict[str, Any]] = {}
        raw = raw_table if isinstance(raw_table, dict) else {}
        for key, lo, hi, scale in default_bands:
            item = raw.get(key) if isinstance(raw.get(key), dict) else {}
            kp_raw = item.get("kp") or [round(x * scale, 1) for x in self.mit_kp_per_joint_default]
            kd_raw = item.get("kd") or [round(x * (0.85 + 0.15 * scale), 2) for x in self.mit_kd_per_joint_default]
            kp_s, kd_s = self.sanitize_mit_gains(kp_raw, kd_raw)
            out[key] = {
                "speed_min": int(item.get("speed_min", lo)),
                "speed_max": int(item.get("speed_max", hi)),
                "kp": kp_s,
                "kd": kd_s,
                "gravity_scale": round(float(np.clip(item.get("gravity_scale", self.mit_gravity_comp_scale), 0.0, 1.0)), 3),
                "score": round(float(item.get("score", 0.0)), 1),
                "calibrated": bool(item.get("calibrated", False)),
            }
        # 保留用户可能扩展的额外速度段
        for key, item in raw.items():
            if key not in out and isinstance(item, dict) and "speed_min" in item and "speed_max" in item:
                kp_s, kd_s = self.sanitize_mit_gains(
                    item.get("kp", self.mit_kp_per_joint_default),
                    item.get("kd", self.mit_kd_per_joint_default),
                )
                out[str(key)] = {
                    "speed_min": int(item["speed_min"]),
                    "speed_max": int(item["speed_max"]),
                    "kp": kp_s,
                    "kd": kd_s,
                    "gravity_scale": round(float(np.clip(item.get("gravity_scale", self.mit_gravity_comp_scale), 0.0, 1.0)), 3),
                    "score": round(float(item.get("score", 0.0)), 1),
                    "calibrated": bool(item.get("calibrated", False)),
                }
        return dict(sorted(out.items(), key=lambda kv: kv[1]["speed_min"]))

    # ------------------------------------------------------------------
    # 1. 关节角度软限位校验与限幅
    # ------------------------------------------------------------------
    def start_error(self, q_rad: Sequence[float]) -> str:
        """Validate raw feedback. A rejected request is never resumed automatically."""
        try:
            q = finite_vector(q_rad, 6, "q_start")
        except (TypeError, ValueError, OverflowError):
            return "起始关节反馈无效"
        for label, lo, hi in (
            ("硬限位", np.deg2rad(self.hard_min_deg), np.deg2rad(self.hard_max_deg)),
            ("软限位", self.soft_min_rad, self.soft_max_rad),
        ):
            outside = np.flatnonzero((q < lo) | (q > hi))
            if outside.size:
                axes = "、".join(f"J{i+1}={np.rad2deg(q[i]):+.6g}°" for i in outside)
                return f"起始关节超出{label}（{axes}），待反馈回到允许范围后重新请求"
        return ""

    def check_and_clamp_joints_deg(self, q_deg: Sequence[float]) -> SafetyReport:
        try:
            arr = finite_vector(q_deg, 6, "q_deg")
        except (TypeError, ValueError, OverflowError):
            return _invalid("q_deg")
        clamped = np.clip(arr, self.soft_min_deg, self.soft_max_deg)
        rep = SafetyReport(clamped_joints_deg=[float(x) for x in clamped])
        hard = np.flatnonzero((arr < self.hard_min_deg) | (arr > self.hard_max_deg))
        if hard.size:
            axes = "、".join(f"J{i+1}={arr[i]:+.6g}°" for i in hard)
            rep.level, rep.blocked = "danger", True
            rep.alerts.append(SafetyAlert("danger", "HARD_JOINT_LIMIT", f"关节超出硬限位（{axes}）"))
            return rep

        exceeded = []
        near = []
        for i in range(6):
            lo, hi = float(self.soft_min_deg[i]), float(self.soft_max_deg[i])
            if arr[i] < lo - 1e-3 or arr[i] > hi + 1e-3:
                exceeded.append(f"J{i+1}({arr[i]:.1f}°→{clamped[i]:.1f}°)")
            else:
                # J2/J3 上限 0° 为合法回零姿态，不误报黄色预警
                dist_lo = clamped[i] - lo
                dist_hi = hi - clamped[i]
                check_hi = not (i in (1, 2) and abs(hi) < 1e-3)
                if dist_lo <= self.warn_margin_deg or (check_hi and dist_hi <= self.warn_margin_deg):
                    near.append(f"J{i+1}={clamped[i]:.1f}°")

        if exceeded:
            rep.level = _bump_level(rep.level, "danger")
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="SOFT_JOINT_LIMIT",
                    message=f"关节超出安全软限位，已自动限幅：{', '.join(exceeded)}",
                )
            )
        elif near:
            rep.level = _bump_level(rep.level, "warn")
            rep.alerts.append(
                SafetyAlert(
                    level="warn",
                    code="NEAR_JOINT_LIMIT",
                    message=f"关节接近安全角边界：{', '.join(near)}",
                )
            )
        return rep

    # ------------------------------------------------------------------
    # 2. 笛卡尔目标围栏校验（夹持中心 grasp_center）
    # ------------------------------------------------------------------
    def _valid_table(self) -> bool:
        return bool(np.isfinite([self.table_z_m, self.global_table_z_m, self.grasp_z_min,
                                 self.global_grasp_z_min, self.tip_z_min, self.wrist_z_min,
                                 self.z_max, self.table_z_m + self.z_max]).all()
                    and self.table_z_m >= self.global_table_z_m
                    and 0 < self.global_grasp_z_min <= self.grasp_z_min < self.z_max
                    and self.tip_z_min > 0 and self.wrist_z_min > 0)

    def check_cartesian_target(self, xyz: Sequence[float]) -> SafetyReport:
        try:
            x, y, z = finite_vector(xyz, 3, "xyz")
        except (TypeError, ValueError, OverflowError):
            return _invalid("xyz")
        if not self._valid_table() or not np.isfinite(
                [self.x_min, self.x_max, self.y_min, self.y_max, self.max_reach]).all():
            return _invalid("table_z_m / workspace_fence")
        rep = SafetyReport()
        z_floor = self.table_z_m + self.grasp_z_min
        z_ceil = self.table_z_m + self.z_max

        if z < z_floor - 1e-4:
            rep.level = _bump_level(rep.level, "danger")
            rep.blocked = True
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="TABLE_Z_FLOOR",
                    message=f"目标高度 Z={z:.3f}m 低于防撞桌下限 {z_floor:.3f}m（会砸穿桌面！）",
                )
            )
        if not (self.x_min <= x <= self.x_max) or not (self.y_min <= y <= self.y_max) or z > z_ceil:
            rep.level = _bump_level(rep.level, "danger")
            rep.blocked = rep.blocked or self.block_unsafe
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="WORKSPACE_FENCE",
                    message=f"目标 ({x:+.3f},{y:+.3f},{z:+.3f})m 超出工作台安全围栏！",
                )
            )
        reach = float(np.linalg.norm([x, y, max(0.0, z - (self.table_z_m + 0.13))]))
        if reach > self.max_reach:
            rep.level = _bump_level(rep.level, "warn")
            rep.alerts.append(
                SafetyAlert(
                    level="warn",
                    code="OUT_OF_REACH",
                    message=f"目标距肩关节 {reach:.3f}m > 最大安全可达半径 {self.max_reach:.2f}m",
                )
            )
        return rep

    # ------------------------------------------------------------------
    # 3. FK 预检（用于仿真 & 真机发送指令前，预判腕部/指尖是否会撞桌！）
    # ------------------------------------------------------------------
    def check_table_clearance(self, data: Any, *, joints: Optional[SafetyReport] = None,
                              runtime: bool = False) -> SafetyReport:
        """Read all five points from one FK state. Never infer a wrist height from a tip."""
        if not self._valid_table():
            return _invalid("table_z_m / workspace_fence")
        table, tip, wrist = self.table_z_m, self.tip_z_min, self.wrist_z_min
        rep = TableSafetyReport()
        if joints is not None:
            rep.level, rep.blocked = joints.level, joints.blocked
            rep.alerts = list(joints.alerts)
            rep.max_penetration_mm = joints.max_penetration_mm
            if joints.clamped_joints_deg is not None:
                rep.clamped_joints_deg = list(joints.clamped_joints_deg)
        for name in TABLE_PARTS:
            is_tip = name in TIP_SITES
            try:
                point = data.site(name) if is_tip else data.body(name)
                height = finite_number(point.xpos[2], name) - table
            except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
                return _invalid(name)
            limit = tip if is_tip else wrist
            distance = height * 1000.0
            margin = (height - limit) * 1000.0
            if not np.isfinite(distance) or not np.isfinite(margin):
                return _invalid(name)
            rep.clearance_mm[name] = distance
            rep.margin_mm[name] = margin
            if margin < 0:
                code = "WRIST_TABLE_COLLISION"
                if is_tip:
                    code = "TIP_BELOW_TABLE" if runtime else "FINGERTIP_TABLE_FLOOR"
                rep.level = "danger"
                rep.blocked = True
                rep.alerts.append(SafetyAlert(
                    "danger", code,
                    f"{name} 距桌面 {distance:.2f} mm，低于下限 {limit * 1000:.2f} mm"))
        # Legacy UI displays the lower fingertip, not the minimum safety margin.
        rep.min_clearance_mm = min(rep.clearance_mm[name] for name in TIP_SITES)
        return rep

    def check_fk_pose_safety(self, model: Any, fk_data: Any, q_rad: Sequence[float]) -> SafetyReport:
        try:
            q_rad = finite_vector(q_rad, 6, "q_rad")
        except (TypeError, ValueError, OverflowError):
            return _invalid("FK q_rad")
        if not self._valid_table():
            return _invalid("table_z_m / FK")
        q_deg = np.rad2deg(q_rad)
        rep = self.check_and_clamp_joints_deg(q_deg)
        if rep.blocked:
            return rep
        import mujoco

        q_use = np.deg2rad(rep.clamped_joints_deg)

        for i, jname in enumerate(ARM_JOINTS):
            fk_data.joint(jname).qpos[0] = float(q_use[i])
        # 以当前或略闭合夹爪做指尖高度预检
        mujoco.mj_forward(model, fk_data)

        return self.check_table_clearance(fk_data, joints=rep)

    # ------------------------------------------------------------------
    # 4. MuJoCo 实时接触、碰撞与穿模监测
    # ------------------------------------------------------------------
    def inspect_mujoco_runtime(self, model: Any, data: Any) -> SafetyReport:
        import mujoco

        q_deg = [float(np.rad2deg(data.joint(j).qpos[0])) for j in ARM_JOINTS]
        if not np.isfinite(q_deg).all():
            return _invalid("runtime joints")
        rep = self.check_table_clearance(data, joints=self.check_and_clamp_joints_deg(q_deg), runtime=True)
        if rep.invalid_input:
            return rep
        if not rep.blocked and rep.min_clearance_mm < 8.0:
            rep.level = _bump_level(rep.level, "warn")
            rep.alerts.append(
                SafetyAlert(
                    level="warn",
                    code="LOW_TABLE_CLEARANCE",
                    message=f"指尖极度贴近桌面 (净空 {rep.min_clearance_mm:.1f} mm)，请低速操作",
                )
            )

        robot_body_ids = {model.body(n).id: n for n in ROBOT_BODY_NAMES}
        arm_non_finger_ids = {model.body(n).id: n for n in NON_FINGER_ARM_BODIES}
        table_body_id = model.body("workbench").id

        wrench = np.zeros(6, dtype=np.float64)
        self_col_pairs = set()
        table_hit_links = set()
        max_pen_mm = 0.0
        table_pen_mm = 0.0
        max_force_n = 0.0

        for i in range(data.ncon):
            con = data.contact[i]
            b1 = int(model.geom_bodyid[con.geom1])
            b2 = int(model.geom_bodyid[con.geom2])
            pen_mm = max(0.0, -float(con.dist) * 1000.0)

            in1 = b1 in robot_body_ids
            in2 = b2 in robot_body_ids
            if not (in1 or in2):
                continue

            mujoco.mj_contactForce(model, data, i, wrench)
            fn = float(abs(wrench[0]))
            max_pen_mm = max(max_pen_mm, pen_mm)
            max_force_n = max(max_force_n, fn)

            # (a) 机械臂自碰撞
            if in1 and in2:
                pair = tuple(sorted((robot_body_ids[b1], robot_body_ids[b2])))
                if pair != ("link7", "link8"):
                    self_col_pairs.add(f"{pair[0]}↔{pair[1]}")
                continue

            # (b) 机械臂与工作台碰撞/穿模
            other = b2 if in1 else b1
            r_id = b1 if in1 else b2
            if other == table_body_id:
                if r_id in arm_non_finger_ids:
                    table_hit_links.add(arm_non_finger_ids[r_id])
                if pen_mm > self.table_pen_warn_m * 1000.0 or fn > self.table_force_warn_n:
                    table_pen_mm = max(table_pen_mm, pen_mm)
                    table_hit_links.add(robot_body_ids[r_id])
                continue

            # (c) 手指与物体过深穿模或过载挤压
            if pen_mm > self.obj_pen_warn_m * 1000.0:
                rep.level = _bump_level(rep.level, "danger")
                rep.alerts.append(
                    SafetyAlert(
                        level="danger",
                        code="OBJECT_PENETRATION",
                        message=f"检测到物体穿模 {pen_mm:.1f} mm，请立即松开夹爪或上抬！",
                    )
                )
            elif fn > self.contact_force_warn_n:
                rep.level = _bump_level(rep.level, "danger")
                rep.alerts.append(
                    SafetyAlert(
                        level="danger",
                        code="OVER_FORCE",
                        message=f"接触力过载 {fn:.1f} N (> {self.contact_force_warn_n:.0f} N)，请注意保护电机与电子皮肤！",
                    )
                )

        rep.max_penetration_mm = max_pen_mm

        if self_col_pairs:
            rep.level = _bump_level(rep.level, "danger")
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="SELF_COLLISION",
                    message=f"机械臂自碰撞警报：{', '.join(sorted(self_col_pairs))}",
                )
            )
        if table_hit_links:
            rep.level = _bump_level(rep.level, "danger")
            pen_note = f"（穿入 {table_pen_mm:.1f} mm）" if table_pen_mm > 0.2 else ""
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="TABLE_COLLISION",
                    message=f"碰撞桌面警报：{', '.join(sorted(table_hit_links))}{pen_note}",
                )
            )
        return rep

    # ------------------------------------------------------------------
    # 5. 真机防乱飞指令消毒 + 零端速余弦平滑轨迹生成
    # ------------------------------------------------------------------
    def cosine_interpolate_joints(
        self,
        q_start_deg: Sequence[float],
        q_end_deg: Sequence[float],
        max_step_deg: Optional[float] = None,
    ) -> List[List[float]]:
        """零起止速度余弦插补：彻底杜绝真机单步大跳变导致猛甩/飞车"""
        q0 = np.asarray(q_start_deg, dtype=np.float64).ravel()[:6]
        q1 = np.clip(np.asarray(q_end_deg, dtype=np.float64).ravel()[:6], self.soft_min_deg, self.soft_max_deg)
        step_lim = float(max_step_deg or self.interp_step_deg)
        max_delta = float(np.max(np.abs(q1 - q0)))
        if max_delta <= step_lim:
            return [[round(float(x), 2) for x in q1]]
        n_steps = max(2, int(np.ceil(max_delta / step_lim)))
        traj: List[List[float]] = []
        for k in range(1, n_steps + 1):
            s = 0.5 * (1.0 - np.cos(np.pi * k / n_steps))
            qk = q0 + s * (q1 - q0)
            traj.append([round(float(x), 2) for x in qk])
        return traj

    def sanitize_real_command(
        self,
        q_current_deg: Sequence[float],
        q_target_deg: Optional[Sequence[float]],
        speed: float,
        kp: float,
        kd: float,
        fk_model: Any = None,
        fk_data: Any = None,
    ) -> Tuple[SafetyReport, List[List[float]], float, float, float]:
        """
        真机发令前终极安检（返回: SafetyReport, 安全插补路点序列, 安全speed, 安全kp, 安全kd）。
        """
        safe_speed = float(np.clip(speed, 5.0, self.real_max_speed))
        safe_kp = float(np.clip(kp, 20.0, self.mit_kp_max))
        safe_kd = float(np.clip(kd, self.mit_kd_min, 5.0))

        if q_target_deg is None:
            return SafetyReport(), [], safe_speed, safe_kp, safe_kd
        try:
            q_current_deg = finite_vector(q_current_deg, 6, "q_current_deg")
            q_target_deg = finite_vector(q_target_deg, 6, "q_target_deg")
        except (TypeError, ValueError, OverflowError):
            return _invalid("joints"), [], safe_speed, safe_kp, safe_kd
        if not self._valid_table():
            return _invalid("table_z_m / joints"), [], safe_speed, safe_kp, safe_kd

        current = self.check_and_clamp_joints_deg(q_current_deg)
        if current.blocked:
            return current, [], safe_speed, safe_kp, safe_kd
        rep = self.check_and_clamp_joints_deg(q_target_deg)
        if rep.blocked:
            return rep, [], safe_speed, safe_kp, safe_kd
        q_clamped = rep.clamped_joints_deg or list(q_current_deg)

        if speed > self.real_max_speed:
            rep.level = _bump_level(rep.level, "warn")
            rep.alerts.append(
                SafetyAlert("warn", "REAL_SPEED_CAP", f"真机速度已自动限幅至安全上限 {self.real_max_speed:.0f}")
            )

        # 用轻量 MuJoCo FK 预判该目标姿态是否会导致腕部/指尖撞桌！
        if fk_model is not None and fk_data is not None:
            fk_rep = self.check_fk_pose_safety(fk_model, fk_data, np.deg2rad(q_clamped))
            rep.level = _bump_level(rep.level, fk_rep.level)
            rep.min_clearance_mm = fk_rep.min_clearance_mm
            rep.alerts.extend(fk_rep.alerts)
            if fk_rep.blocked:
                rep.blocked = True
                return rep, [], safe_speed, safe_kp, safe_kd

        # 检查单步跳变：超过 max_single_step_deg 自动余弦分步平滑
        max_delta = float(np.max(np.abs(np.asarray(q_clamped) - np.asarray(q_current_deg))))
        if max_delta > self.max_single_step_deg:
            traj = self.cosine_interpolate_joints(q_current_deg, q_clamped, max_step_deg=self.interp_step_deg)
            rep.level = _bump_level(rep.level, "warn")
            rep.alerts.append(
                SafetyAlert(
                    "warn",
                    "STEP_INTERPOLATED",
                    f"目标跨度 {max_delta:.1f}° > {self.max_single_step_deg:.0f}°，已自动拆分为 {len(traj)} 步平滑过渡防乱飞",
                )
            )
        else:
            traj = [[round(float(x), 2) for x in q_clamped]]

        return rep, traj, safe_speed, safe_kp, safe_kd

    # ------------------------------------------------------------------
    # 6. 逐关节 MIT 增益安全限幅、YAML 保存 & 多工作区动态围栏联动
    # ------------------------------------------------------------------
    def sanitize_mit_gains(
        self,
        kp: Sequence[float],
        kd: Sequence[float],
    ) -> Tuple[List[float], List[float]]:
        """对 7 电机逐关节 Kp/Kd 做安全边界限幅（防止零阻尼飞车或过刚冲击）。"""
        kp_arr = list(kp)
        kd_arr = list(kd)
        while len(kp_arr) < 7:
            kp_arr.append(self.mit_kp_per_joint_default[len(kp_arr)])
        while len(kd_arr) < 7:
            kd_arr.append(self.mit_kd_per_joint_default[len(kd_arr)])

        safe_kp = [
            round(
                float(np.clip(kp_arr[i], 100.0 if i == 6 else 35.0, self.mit_kp_per_joint_max[i])),
                1,
            )
            for i in range(7)
        ]
        # 逐轴安全 Kd 下限：大关节 (J1-J3) 与夹爪严守 >= mit_kd_min (1.0)；轻型小腕部 (J4-J6) 允许下探至真实临界阻尼甜点
        per_j_kd_min = [
            self.mit_kd_min,
            self.mit_kd_min,
            self.mit_kd_min,
            min(self.mit_kd_min, 0.55),
            min(self.mit_kd_min, 0.65),
            min(self.mit_kd_min, 0.50),
            self.mit_kd_min,
        ]
        safe_kd = [
            round(float(np.clip(kd_arr[i], per_j_kd_min[i], self.mit_kd_per_joint_max[i])), 2)
            for i in range(7)
        ]
        return safe_kp, safe_kd

    def resolve_workspace_bounds(
        self,
        workspace_id: str,
        label: str,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        z_table_m: float,
        z_clearance_m: Optional[float] = None,
    ) -> WorkspaceBounds:
        """Validate and intersect a candidate workspace with global limits without mutating self."""
        vals = {}
        for name, value in (("x_min", x_min), ("x_max", x_max), ("y_min", y_min),
                            ("y_max", y_max), ("z_table_m", z_table_m)):
            vals[name] = finite_number(value, name)
        table = max(finite_number(self.global_table_z_m, "global_table_z_m"), vals["z_table_m"])
        clearance = self.global_grasp_z_min
        if z_clearance_m is not None:
            clearance = max(0.010, clearance, finite_number(z_clearance_m, "z_clearance_m"))
        if clearance >= self.z_max or not np.isfinite(table + self.z_max):
            raise ValueError("invalid z_table_m / z_clearance_m")
        nx0 = max(self.global_x_min, min(vals["x_min"], vals["x_max"]))
        nx1 = min(self.global_x_max, max(vals["x_min"], vals["x_max"]))
        ny0 = max(self.global_y_min, min(vals["y_min"], vals["y_max"]))
        ny1 = min(self.global_y_max, max(vals["y_min"], vals["y_max"]))
        if nx0 >= nx1 or ny0 >= ny1:
            raise ValueError("工作区与全局安全围栏无有效交集")
        return WorkspaceBounds(
            workspace_id=str(workspace_id),
            label=str(label),
            x_min=float(nx0),
            x_max=float(nx1),
            y_min=float(ny0),
            y_max=float(ny1),
            table_z_m=float(table),
            grasp_z_min=float(clearance),
        )

    def get_workspace_snapshot(self) -> Dict[str, Any]:
        """Return an immutable dictionary snapshot of the currently active workspace fence."""
        return {
            "workspace_id": str(self.active_workspace_id),
            "label": str(self.active_workspace_label),
            "x_min": float(self.x_min),
            "x_max": float(self.x_max),
            "y_min": float(self.y_min),
            "y_max": float(self.y_max),
            "z_table_m": float(self.table_z_m),
            "z_clearance_m": float(self.grasp_z_min),
        }

    def evaluate_pose_under_workspace(
        self,
        model: Any,
        fk_data: Any,
        q_rad: Sequence[float],
        bounds: WorkspaceBounds,
    ) -> Tuple[bool, str, Dict[str, Any]]:
        """Check raw joint feedback against candidate bounds without mutating active safety state."""
        import mujoco

        candidate = copy.copy(self)
        candidate.active_workspace_id = bounds.workspace_id
        candidate.active_workspace_label = bounds.label
        candidate.x_min = bounds.x_min
        candidate.x_max = bounds.x_max
        candidate.y_min = bounds.y_min
        candidate.y_max = bounds.y_max
        candidate.table_z_m = bounds.table_z_m
        candidate.grasp_z_min = bounds.grasp_z_min

        err = candidate.start_error(q_rad)
        if err:
            return False, err, {"stage": "start_error"}

        q_arr = finite_vector(q_rad, 6, "q_rad")
        for i, jname in enumerate(ARM_JOINTS):
            fk_data.joint(jname).qpos[0] = float(q_arr[i])
        mujoco.mj_forward(model, fk_data)

        table_rep = candidate.check_table_clearance(fk_data)
        if table_rep.blocked or table_rep.invalid_input:
            return False, table_rep.summary_text, {"stage": "table_clearance", "report": table_rep.to_dict()}

        grasp_pos = fk_data.site("grasp_center").xpos
        center_rep = candidate.check_cartesian_target(grasp_pos)
        if center_rep.blocked or center_rep.invalid_input or any(a.level == "danger" for a in center_rep.alerts):
            return False, center_rep.summary_text, {"stage": "cartesian_fence", "report": center_rep.to_dict()}

        return True, "", {
            "stage": "ok",
            "table_report": table_rep.to_dict(),
            "center_report": center_rep.to_dict(),
        }

    def apply_workspace_bounds(
        self,
        workspace_id: str,
        label: str,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        z_table_m: float,
        z_clearance_m: Optional[float] = None,
    ) -> None:
        """
        将当前激活工作区的 3D 范围与台面高度动态绑定至安全护栏（取全局安全范围与工作区的交集，
        且台面防撞底线绝不低于全局物理桌面）。
        """
        resolved = self.resolve_workspace_bounds(
            workspace_id, label, x_min, x_max, y_min, y_max, z_table_m, z_clearance_m
        )
        self.active_workspace_id = resolved.workspace_id
        self.active_workspace_label = resolved.label
        # 始终受全局物理硬边界约束
        self.x_min = resolved.x_min
        self.x_max = resolved.x_max
        self.y_min = resolved.y_min
        self.y_max = resolved.y_max
        self.table_z_m = resolved.table_z_m
        self.grasp_z_min = resolved.grasp_z_min

    def reset_to_global_fence(self) -> None:
        self.active_workspace_id = "global"
        self.active_workspace_label = "全局安全围栏"
        self.x_min = self.global_x_min
        self.x_max = self.global_x_max
        self.y_min = self.global_y_min
        self.y_max = self.global_y_max
        self.table_z_m = self.global_table_z_m
        self.grasp_z_min = self.global_grasp_z_min

    def get_speed_band_keys(self) -> List[str]:
        return list(self.mit_speed_table.keys())

    def lookup_mit_gains_for_speed(self, speed: float) -> Tuple[str, List[float], List[float], float, bool, float]:
        """
        根据目标运动速度自动查表返回对应的速度段 MIT 参数：
        返回 (band_key, kp7, kd7, gravity_scale, calibrated, score)。
        """
        spd = float(speed)
        items = list(self.mit_speed_table.items())
        if not items:
            return (
                "default",
                list(self.mit_kp_per_joint_default),
                list(self.mit_kd_per_joint_default),
                self.mit_gravity_comp_scale,
                False,
                0.0,
            )

        chosen_key, chosen = items[0]
        if spd <= items[0][1]["speed_min"]:
            chosen_key, chosen = items[0]
        elif spd >= items[-1][1]["speed_max"]:
            chosen_key, chosen = items[-1]
        else:
            best_dist = 1e9
            for k, entry in items:
                lo, hi = float(entry["speed_min"]), float(entry["speed_max"])
                if lo - 0.5 <= spd <= hi + 0.5:
                    chosen_key, chosen = k, entry
                    break
                mid = 0.5 * (lo + hi)
                if abs(spd - mid) < best_dist:
                    best_dist = abs(spd - mid)
                    chosen_key, chosen = k, entry

        kp_s, kd_s = self.sanitize_mit_gains(chosen["kp"], chosen["kd"])
        return (
            chosen_key,
            kp_s,
            kd_s,
            float(chosen.get("gravity_scale", self.mit_gravity_comp_scale)),
            bool(chosen.get("calibrated", False)),
            float(chosen.get("score", 0.0)),
        )
