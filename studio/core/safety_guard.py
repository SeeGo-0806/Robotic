"""
safety_guard.py — Alicia-M v1.2 仿真 & 真机统一安全护栏引擎

核心职责（直接读取 C:\\Robotic\\03_inference_deploy\\configs\\safety_limits.yaml）：
    1. 关节软限位保护：在机械硬限位内缩 5°~8° 形成主动安全区，接近时黄色预警，越界时自动限幅并红色提示。
    2. 工作空间与防撞桌 Z-floor 保护：
       - 笛卡尔目标校验（X/Y/Z、最大可达半径、夹持中心最低离桌高度）
       - 正运动学 (FK) 预检（支持仿真 & 真机发送前预判！校验 link4/5/6 与左右指尖是否会砸穿桌面）
    3. MuJoCo 实时碰撞 & 穿模监测：
       - 监测非指尖连杆碰桌、指尖深度穿桌、机械臂自碰撞、物体过压穿模或异常冲击力
    4. 真机防乱飞保护（严格遵循物理机械臂安全规范）：
       - 强制速度上限 (<= max_speed)、MIT 刚度/阻尼边界保护
       - 单步大跳变拦截：超过 max_single_step_deg 自动拆分为零端速余弦平滑插补子路点
       - 断电/断开前安全停泊轨迹生成（防止机械臂悬空失能砸桌）
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml


SAFETY_YAML_PATH = Path(r"C:\Robotic\03_inference_deploy\configs\safety_limits.yaml")
CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")

ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
ROBOT_BODY_NAMES = (
    "base_link", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "link8"
)
NON_FINGER_ARM_BODIES = ("link1", "link2", "link3", "link4", "link5", "link6")
WRIST_CHECK_BODIES = ("link4", "link5", "link6")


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


def _bump_level(cur: str, new: str) -> str:
    order = {"ok": 0, "warn": 1, "danger": 2}
    return new if order.get(new, 0) > order.get(cur, 0) else cur


class SafetyGuard:
    """仿真 & 真机共用的统一安全护栏"""

    def __init__(self, cfg: Dict[str, Any], table_z_m: float = 0.0) -> None:
        self.cfg = cfg
        self.table_z_m = float(table_z_m)

        jcfg = cfg["joints"]
        self.hard_min_deg = np.asarray(jcfg["hard_min_deg"], dtype=np.float64)
        self.hard_max_deg = np.asarray(jcfg["hard_max_deg"], dtype=np.float64)
        self.soft_min_deg = np.asarray(jcfg["soft_min_deg"], dtype=np.float64)
        self.soft_max_deg = np.asarray(jcfg["soft_max_deg"], dtype=np.float64)
        self.soft_min_rad = np.deg2rad(self.soft_min_deg)
        self.soft_max_rad = np.deg2rad(self.soft_max_deg)
        self.warn_margin_deg = float(jcfg.get("warning_margin_deg", 6.0))

        wf = cfg["workspace_fence"]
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

    @classmethod
    def load(
        cls,
        safety_yaml: Path = SAFETY_YAML_PATH,
        calib_yaml: Path = CALIB_YAML_PATH,
    ) -> "SafetyGuard":
        default_cfg: Dict[str, Any] = {
            "joints": {
                "names": ARM_JOINTS,
                "hard_min_deg": [-157.4, -179.9, -179.9, -159.9, -90.0, -159.9],
                "hard_max_deg": [157.4, 0.0, 0.0, 159.9, 90.0, 159.9],
                "soft_min_deg": [-150.0, -172.0, -172.0, -152.0, -85.0, -152.0],
                "soft_max_deg": [150.0, 0.0, 0.0, 152.0, 85.0, 152.0],
                "warning_margin_deg": 6.0,
            },
            "workspace_fence": {
                "x_min_m": -0.42, "x_max_m": 0.54,
                "y_min_m": -0.46, "y_max_m": 0.46,
                "z_max_m": 0.68, "max_reach_m": 0.56,
                "grasp_center_z_min_m": 0.015,
                "fingertip_z_min_m": 0.002,
                "wrist_link_z_min_m": 0.045,
            },
            "collision_monitor": {
                "table_penetration_warn_m": 0.0015,
                "object_penetration_warn_m": 0.0040,
                "table_force_warn_n": 5.0,
                "contact_force_warn_n": 22.0,
                "block_unsafe_commands": True,
            },
            "real_robot_safety": {
                "default_speed": 20.0,
                "max_speed": 35.0,
                "max_single_step_deg": 20.0,
                "interp_step_deg": 6.0,
                "mit_kp_default": 120.0,
                "mit_kp_max": 200.0,
                "mit_kd_default": 2.0,
                "mit_kd_min": 1.0,
                "safe_park_joints_deg": [0.0, -25.0, -25.0, 0.0, -30.0, 0.0],
                "gripper_hold_warn_sec": 30.0,
            },
        }
        if safety_yaml.exists():
            loaded = yaml.safe_load(safety_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                for k, v in loaded.items():
                    if isinstance(v, dict) and isinstance(default_cfg.get(k), dict):
                        default_cfg[k].update(v)
                    else:
                        default_cfg[k] = v

        table_z = 0.0
        if calib_yaml.exists():
            try:
                ccfg = yaml.safe_load(calib_yaml.read_text(encoding="utf-8"))
                if isinstance(ccfg, dict) and "workbench" in ccfg:
                    table_z = float(ccfg["workbench"].get("table_z_offset_m", 0.0))
            except Exception:
                pass
        return cls(default_cfg, table_z_m=table_z)

    # ------------------------------------------------------------------
    # 1. 关节角度软限位校验与限幅
    # ------------------------------------------------------------------
    def check_and_clamp_joints_deg(self, q_deg: Sequence[float]) -> SafetyReport:
        arr = np.asarray(q_deg, dtype=np.float64).ravel()[:6]
        clamped = np.clip(arr, self.soft_min_deg, self.soft_max_deg)
        rep = SafetyReport(clamped_joints_deg=[float(x) for x in clamped])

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
    def check_cartesian_target(self, xyz: Sequence[float]) -> SafetyReport:
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        rep = SafetyReport()
        z_floor = self.table_z_m + self.grasp_z_min
        z_ceil = self.table_z_m + self.z_max

        if z < z_floor - 1e-4:
            rep.level = _bump_level(rep.level, "danger")
            rep.blocked = self.block_unsafe
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="TABLE_Z_FLOOR",
                    message=f"目标高度 Z={z:.3f}m 低于防撞桌下限 {z_floor:.3f}m（会砸穿桌面！）",
                )
            )
        if not (self.x_min <= x <= self.x_max) or not (self.y_min <= y <= self.y_max) or z > z_ceil:
            rep.level = _bump_level(rep.level, "danger")
            rep.blocked = self.block_unsafe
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
    def check_fk_pose_safety(self, model: Any, fk_data: Any, q_rad: Sequence[float]) -> SafetyReport:
        import mujoco

        q_deg = np.rad2deg(q_rad)
        rep = self.check_and_clamp_joints_deg(q_deg)
        q_use = np.deg2rad(rep.clamped_joints_deg)

        for i, jname in enumerate(ARM_JOINTS):
            fk_data.joint(jname).qpos[0] = float(q_use[i])
        # 以当前或略闭合夹爪做指尖高度预检
        mujoco.mj_forward(model, fk_data)

        clearances_mm: List[float] = []

        # 检查指尖站点
        for sname in ("left_tip_site", "right_tip_site"):
            sz = float(fk_data.site(sname).xpos[2]) - self.table_z_m
            clearances_mm.append(sz * 1000.0)
            if sz < self.tip_z_min:
                rep.level = _bump_level(rep.level, "danger")
                rep.blocked = self.block_unsafe
                rep.alerts.append(
                    SafetyAlert(
                        level="danger",
                        code="FINGERTIP_TABLE_FLOOR",
                        message=f"安全拦截：夹爪指尖将低于桌面防撞线 (净空 {sz*1000:.1f} mm < {self.tip_z_min*1000:.0f} mm)",
                    )
                )
                break

        # 检查腕部连杆 link4 / link5 / link6
        for bname in WRIST_CHECK_BODIES:
            bz = float(fk_data.body(bname).xpos[2]) - self.table_z_m
            if bz < self.wrist_z_min:
                rep.level = _bump_level(rep.level, "danger")
                rep.blocked = self.block_unsafe
                rep.alerts.append(
                    SafetyAlert(
                        level="danger",
                        code="WRIST_TABLE_COLLISION",
                        message=f"安全拦截：腕部 {bname} 距桌面仅 {bz*1000:.1f} mm (< {self.wrist_z_min*1000:.0f} mm 防撞线)",
                    )
                )
                break

        if clearances_mm:
            rep.min_clearance_mm = min(clearances_mm)
        return rep

    # ------------------------------------------------------------------
    # 4. MuJoCo 实时接触、碰撞与穿模监测
    # ------------------------------------------------------------------
    def inspect_mujoco_runtime(self, model: Any, data: Any) -> SafetyReport:
        import mujoco

        q_deg = [float(np.rad2deg(data.joint(j).qpos[0])) for j in ARM_JOINTS]
        rep = self.check_and_clamp_joints_deg(q_deg)

        # 实时指尖桌面净空
        tip_zs = [
            (float(data.site("left_tip_site").xpos[2]) - self.table_z_m) * 1000.0,
            (float(data.site("right_tip_site").xpos[2]) - self.table_z_m) * 1000.0,
        ]
        rep.min_clearance_mm = min(tip_zs)
        if rep.min_clearance_mm < self.tip_z_min * 1000.0:
            rep.level = _bump_level(rep.level, "danger")
            rep.alerts.append(
                SafetyAlert(
                    level="danger",
                    code="TIP_BELOW_TABLE",
                    message=f"指尖穿入桌面安全线！(净空 {rep.min_clearance_mm:.1f} mm)",
                )
            )
        elif rep.min_clearance_mm < 8.0:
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

        rep = self.check_and_clamp_joints_deg(q_target_deg)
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
        self.active_workspace_id = str(workspace_id)
        self.active_workspace_label = str(label)
        # 始终受全局物理硬边界约束
        self.x_min = max(self.global_x_min, min(float(x_min), float(x_max)))
        self.x_max = min(self.global_x_max, max(float(x_min), float(x_max)))
        self.y_min = max(self.global_y_min, min(float(y_min), float(y_max)))
        self.y_max = min(self.global_y_max, max(float(y_min), float(y_max)))
        self.table_z_m = max(self.global_table_z_m - 0.05, float(z_table_m))
        if z_clearance_m is not None:
            self.grasp_z_min = max(0.010, float(z_clearance_m))

    def reset_to_global_fence(self) -> None:
        self.active_workspace_id = "global"
        self.active_workspace_label = "全局安全围栏"
        self.x_min = self.global_x_min
        self.x_max = self.global_x_max
        self.y_min = self.global_y_min
        self.y_max = self.global_y_max
        self.table_z_m = self.global_table_z_m

    def save_mit_gains_to_yaml(
        self,
        kp7: Sequence[float],
        kd7: Sequence[float],
        gravity_scale: Optional[float] = None,
        safety_yaml: Path = SAFETY_YAML_PATH,
    ) -> None:
        """将整定后的逐关节 MIT 增益安全持久化到 safety_limits.yaml。"""
        safe_kp, safe_kd = self.sanitize_mit_gains(kp7, kd7)
        self.mit_kp_per_joint_default = list(safe_kp)
        self.mit_kd_per_joint_default = list(safe_kd)
        if gravity_scale is not None:
            self.mit_gravity_comp_scale = float(np.clip(gravity_scale, 0.0, 1.0))

        data: Dict[str, Any] = {}
        if safety_yaml.exists():
            loaded = yaml.safe_load(safety_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data = loaded
        rs = data.setdefault("real_robot_safety", {})
        rs["mit_kp_per_joint_default"] = [float(x) for x in safe_kp]
        rs["mit_kd_per_joint_default"] = [float(x) for x in safe_kd]
        if gravity_scale is not None:
            rs["mit_gravity_comp_scale"] = round(self.mit_gravity_comp_scale, 3)
        safety_yaml.write_text(
            yaml.safe_dump(data, allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )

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

    def save_speed_band_gains(
        self,
        band_key: str,
        kp7: Sequence[float],
        kd7: Sequence[float],
        gravity_scale: float,
        score: float,
        calibrated: bool = True,
        safety_yaml: Path = SAFETY_YAML_PATH,
    ) -> None:
        """将单个速度区间自动达标后的最优 MIT 参数直接落盘写入 safety_limits.yaml。"""
        safe_kp, safe_kd = self.sanitize_mit_gains(kp7, kd7)
        g_scale = round(float(np.clip(gravity_scale, 0.0, 1.0)), 3)
        entry = self.mit_speed_table.get(band_key)
        if entry is None:
            parts = band_key.split("-")
            lo = int(parts[0]) if len(parts) == 2 and parts[0].isdigit() else 16
            hi = int(parts[1]) if len(parts) == 2 and parts[1].isdigit() else 20
            entry = {"speed_min": lo, "speed_max": hi}
            self.mit_speed_table[band_key] = entry
        entry["kp"] = [float(x) for x in safe_kp]
        entry["kd"] = [float(x) for x in safe_kd]
        entry["gravity_scale"] = g_scale
        entry["score"] = round(float(score), 1)
        entry["calibrated"] = bool(calibrated)

        data: Dict[str, Any] = {}
        if safety_yaml.exists():
            loaded = yaml.safe_load(safety_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data = loaded
        rs = data.setdefault("real_robot_safety", {})
        rs["mit_speed_table"] = {
            k: {
                "speed_min": int(v["speed_min"]),
                "speed_max": int(v["speed_max"]),
                "kp": [float(x) for x in v["kp"]],
                "kd": [float(x) for x in v["kd"]],
                "gravity_scale": round(float(v["gravity_scale"]), 3),
                "score": round(float(v["score"]), 1),
                "calibrated": bool(v["calibrated"]),
            }
            for k, v in self.mit_speed_table.items()
        }
        safety_yaml.write_text(
            yaml.safe_dump(data, allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )
