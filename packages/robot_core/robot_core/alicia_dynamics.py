"""Alicia-M profile data and feedforward math. The caller supplies paths and model state."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from robot_core.safety_guard import ARM_JOINTS, SafetyGuard

GRAVITY_ACCEL = 9.81

# 各轴安全前馈力矩硬上限 (N·m)
FF_TORQUE_HARD_LIMITS = np.array([12.0, 15.0, 12.0, 4.5, 4.5, 3.0], dtype=np.float64)


@dataclass
class DynamicsProfile:
    """单个命名动力学与摩擦辨识档案（如 with_d405_tactile）。"""

    profile_id: str = "with_d405_tactile"
    label: str = "腕部 D405 + 支架 + 60点触觉皮肤"
    calibrated: bool = False
    updated_at: str = ""

    # 逐关节重力比例（相对官方 URDF qfrc_bias）
    gravity_scale_per_joint: List[float] = field(default_factory=lambda: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    # link6 坐标系下额外末端负载质量 (kg) 与质心 (m)
    payload_mass_kg: float = 0.0
    payload_com_link6_m: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])

    # 逐关节摩擦与等效反射惯量
    coulomb_nm: List[float] = field(default_factory=lambda: [0.0] * 6)
    viscous_nms_rad: List[float] = field(default_factory=lambda: [0.0] * 6)
    inertia_kgm2: List[float] = field(default_factory=lambda: [0.03, 0.06, 0.045, 0.015, 0.012, 0.008])
    bias_nm: List[float] = field(default_factory=lambda: [0.0] * 6)

    # 无源保守前馈启用系数（保证零极限环振荡）
    ff_gravity_ratio: float = 0.92
    ff_friction_ratio: float = 0.72
    ff_inertia_ratio: float = 0.75
    tanh_eps_rad_s: float = 0.06

    # 辨识拟合质量指标
    r2_overall: float = 0.0
    r2_per_joint: List[float] = field(default_factory=lambda: [0.0] * 6)
    residual_rms_nm: List[float] = field(default_factory=lambda: [0.0] * 6)
    urdf_only_rms_nm: List[float] = field(default_factory=lambda: [0.0] * 6)

    @property
    def payload_theta(self) -> np.ndarray:
        """返回线性化末端负载 4 参 [m_p, m_p*rx, m_p*ry, m_p*rz]。"""
        m = float(self.payload_mass_kg)
        c = self.payload_com_link6_m
        return np.array([m, m * float(c[0]), m * float(c[1]), m * float(c[2])], dtype=np.float64)

    def to_yaml_dict(self) -> Dict[str, Any]:
        return {
            "label": str(self.label),
            "calibrated": bool(self.calibrated),
            "updated_at": str(self.updated_at),
            "gravity_scale_per_joint": [round(float(x), 4) for x in self.gravity_scale_per_joint[:6]],
            "payload_mass_kg": round(float(self.payload_mass_kg), 4),
            "payload_com_link6_m": [round(float(x), 4) for x in self.payload_com_link6_m[:3]],
            "coulomb_nm": [round(float(x), 4) for x in self.coulomb_nm[:6]],
            "viscous_nms_rad": [round(float(x), 4) for x in self.viscous_nms_rad[:6]],
            "inertia_kgm2": [round(float(x), 5) for x in self.inertia_kgm2[:6]],
            "bias_nm": [round(float(x), 4) for x in self.bias_nm[:6]],
            "ff_ratios": {
                "gravity": round(float(np.clip(self.ff_gravity_ratio, 0.0, 1.0)), 3),
                "friction": round(float(np.clip(self.ff_friction_ratio, 0.0, 0.80)), 3),
                "inertia": round(float(np.clip(self.ff_inertia_ratio, 0.0, 0.85)), 3),
                "tanh_eps_rad_s": round(float(max(0.02, self.tanh_eps_rad_s)), 4),
            },
            "metrics": {
                "r2_overall": round(float(self.r2_overall), 4),
                "r2_per_joint": [round(float(x), 4) for x in self.r2_per_joint[:6]],
                "residual_rms_nm": [round(float(x), 4) for x in self.residual_rms_nm[:6]],
                "urdf_only_rms_nm": [round(float(x), 4) for x in self.urdf_only_rms_nm[:6]],
            },
        }

    @classmethod
    def from_yaml_dict(cls, profile_id: str, d: Dict[str, Any]) -> "DynamicsProfile":
        ff = d.get("ff_ratios", {}) if isinstance(d.get("ff_ratios"), dict) else {}
        met = d.get("metrics", {}) if isinstance(d.get("metrics"), dict) else {}
        return cls(
            profile_id=str(profile_id),
            label=str(d.get("label", profile_id)),
            calibrated=bool(d.get("calibrated", False)),
            updated_at=str(d.get("updated_at", "")),
            gravity_scale_per_joint=[float(x) for x in d.get("gravity_scale_per_joint", [1.0] * 6)][:6],
            payload_mass_kg=float(d.get("payload_mass_kg", 0.0)),
            payload_com_link6_m=[float(x) for x in d.get("payload_com_link6_m", [0.0, 0.0, 0.0])][:3],
            coulomb_nm=[float(x) for x in d.get("coulomb_nm", [0.0] * 6)][:6],
            viscous_nms_rad=[float(x) for x in d.get("viscous_nms_rad", [0.0] * 6)][:6],
            inertia_kgm2=[float(x) for x in d.get("inertia_kgm2", [0.03, 0.06, 0.045, 0.015, 0.012, 0.008])][:6],
            bias_nm=[float(x) for x in d.get("bias_nm", [0.0] * 6)][:6],
            ff_gravity_ratio=float(np.clip(ff.get("gravity", 0.92), 0.0, 1.0)),
            ff_friction_ratio=float(np.clip(ff.get("friction", 0.72), 0.0, 0.80)),
            ff_inertia_ratio=float(np.clip(ff.get("inertia", 0.75), 0.0, 0.85)),
            tanh_eps_rad_s=float(max(0.02, ff.get("tanh_eps_rad_s", 0.06))),
            r2_overall=float(met.get("r2_overall", 0.0)),
            r2_per_joint=[float(x) for x in met.get("r2_per_joint", [0.0] * 6)][:6],
            residual_rms_nm=[float(x) for x in met.get("residual_rms_nm", [0.0] * 6)][:6],
            urdf_only_rms_nm=[float(x) for x in met.get("urdf_only_rms_nm", [0.0] * 6)][:6],
        )

    def compute_feedforward_torque_7(
        self,
        model: Any,
        data: Any,
        arm_dof_cols: Sequence[int],
        q_rad: Sequence[float],
        dq_ref_rad: Optional[Sequence[float]] = None,
        ddq_ref_rad: Optional[Sequence[float]] = None,
        gravity_enabled: bool = True,
        gravity_scale_override: Optional[float] = None,
        friction_enabled: bool = True,
        inertia_enabled: bool = True,
    ) -> List[float]:
        """
        实时计算严格无源安全的全物理前馈力矩 [tau_J1..tau_J6, 0.0] (N·m)：
            tau_ff = alpha_g * (g_scale * tau_g_urdf(q) + Y_payload(q) @ theta_p)
                   + alpha_f * (fc * tanh(dq_ref / eps) + fv * dq_ref)
                   + alpha_I * (I_eff * ddq_ref)
        """
        tau = np.zeros(6, dtype=np.float64)

        if gravity_enabled:
            tau_urdf, Y_pay = compute_urdf_gravity_and_payload_regressor(model, data, arm_dof_cols, q_rad)
            g_scale = np.asarray(self.gravity_scale_per_joint, dtype=np.float64)
            # 仅注入纯物理重力 + 末端负载重力，不注入驱动器遥测零偏 bias_nm（防止零偏反推关节）
            tau_g_full = g_scale * tau_urdf + Y_pay @ self.payload_theta
            alpha_g = (
                float(np.clip(gravity_scale_override, 0.0, 1.0))
                if gravity_scale_override is not None
                else float(np.clip(self.ff_gravity_ratio, 0.0, 1.0))
            )
            tau += alpha_g * tau_g_full

        if friction_enabled and self.calibrated and dq_ref_rad is not None:
            dq = np.asarray(dq_ref_rad, dtype=np.float64).ravel()[:6]
            fc = np.asarray(self.coulomb_nm, dtype=np.float64)
            fv = np.asarray(self.viscous_nms_rad, dtype=np.float64)
            eps = max(0.02, float(self.tanh_eps_rad_s))
            alpha_f = float(np.clip(self.ff_friction_ratio, 0.0, 0.80))
            # 严格以平滑参考速度驱动：静止时 tanh(0)=0，杜绝零速蜂鸣与过补偿振荡
            tau += alpha_f * (fc * np.tanh(dq / eps) + fv * dq)

        if inertia_enabled and self.calibrated and ddq_ref_rad is not None:
            ddq = np.clip(np.asarray(ddq_ref_rad, dtype=np.float64).ravel()[:6], -8.0, 8.0)
            I_eff = np.asarray(self.inertia_kgm2, dtype=np.float64)
            alpha_i = float(np.clip(self.ff_inertia_ratio, 0.0, 0.85))
            tau += alpha_i * (I_eff * ddq)

        tau_clamped = np.clip(tau, -FF_TORQUE_HARD_LIMITS, FF_TORQUE_HARD_LIMITS)
        return [float(x) for x in tau_clamped] + [0.0]

    def suggest_physics_pd_priors(
        self,
        speed_setting: float,
        safety: SafetyGuard,
    ) -> Tuple[List[float], List[float]]:
        """
        基于辨识出的等效反射惯量 I_j 与未补偿粘性阻尼，给出速度自适应的临界阻尼 PD 物理先验：
            Kp_prior ~ I_j * wn(speed)^2
            Kd_prior ~ 2 * zeta * sqrt(Kp_prior * I_j) - (1 - alpha_f) * fv_j
        再与安全基线融合并严格限幅，为贝叶斯寻优提供极佳热启动点！
        """
        _, base_kp, base_kd, _, _, _ = safety.lookup_mit_gains_for_speed(speed_setting)
        if not self.calibrated:
            return list(base_kp), list(base_kd)

        # 目标闭环带宽随速度档平滑抬升（匹配实测 J2/J3 0.24~0.38 kg·m² 大惯量与 J4-J6 轻腕惯量）
        spd_norm = float(np.clip((float(speed_setting) - 10.0) / 40.0, 0.0, 1.0))
        wn_base = np.array([34.0, 22.0, 26.0, 48.0, 44.0, 52.0], dtype=np.float64) * (0.88 + 0.28 * spd_norm)
        zeta = 0.82  # 精密平稳平衡型阻尼比（接近临界阻尼、零超调）
        uncomp_f = 1.0 - float(np.clip(self.ff_friction_ratio, 0.0, 0.80))
        kd_floors = [safety.mit_kd_min, safety.mit_kd_min, safety.mit_kd_min, 0.55, 0.65, 0.50]

        kp_out = list(base_kp)
        kd_out = list(base_kd)
        for j in range(6):
            I_j = float(np.clip(self.inertia_kgm2[j], 0.004, 0.45))
            fv_j = float(max(0.0, self.viscous_nms_rad[j]))
            kp_phys = I_j * (wn_base[j] ** 2)
            # 融合 45% 物理先验 + 55% 已知安全基线，防止极端辨识值跳脱安全带
            kp_blend = 0.45 * kp_phys + 0.55 * float(base_kp[j])
            kd_phys = 2.0 * zeta * float(np.sqrt(max(1e-4, kp_blend * I_j))) - uncomp_f * fv_j
            kd_blend = 0.50 * max(kd_floors[j], kd_phys) + 0.50 * float(base_kd[j])
            kp_out[j] = kp_blend
            kd_out[j] = kd_blend

        return safety.sanitize_mit_gains(kp_out, kd_out)


class DynamicsProfileManager:
    """按调用方提供的 YAML 路径管理命名动力学档案。"""

    def __init__(self, yaml_path: Path) -> None:
        self.yaml_path = Path(yaml_path)
        self.active_profile_id: str = "with_d405_tactile"
        self.profiles: Dict[str, DynamicsProfile] = {}
        self.load()

    def load(self) -> None:
        self.profiles = {}
        if self.yaml_path.exists():
            try:
                raw = yaml.safe_load(self.yaml_path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    self.active_profile_id = str(raw.get("active_profile", "with_d405_tactile"))
                    profs = raw.get("profiles", {})
                    if isinstance(profs, dict):
                        for pid, pdata in profs.items():
                            if isinstance(pdata, dict):
                                self.profiles[str(pid)] = DynamicsProfile.from_yaml_dict(str(pid), pdata)
            except Exception:
                pass
        if not self.profiles:
            self.profiles["with_d405_tactile"] = DynamicsProfile(
                profile_id="with_d405_tactile",
                label="腕部 D405 + 支架 + 60点触觉皮肤 (待辨识)",
                calibrated=False,
            )
            self.active_profile_id = "with_d405_tactile"
        elif self.active_profile_id not in self.profiles:
            self.active_profile_id = next(iter(self.profiles.keys()))

    def save(self) -> None:
        self.yaml_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "active_profile": self.active_profile_id,
            "profiles": {pid: prof.to_yaml_dict() for pid, prof in self.profiles.items()},
        }
        self.yaml_path.write_text(
            yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )

    def get_active(self) -> DynamicsProfile:
        return self.profiles[self.active_profile_id]

    def set_active(self, profile_id: str, save_yaml: bool = True) -> bool:
        if profile_id not in self.profiles:
            return False
        self.active_profile_id = str(profile_id)
        if save_yaml:
            self.save()
        return True

    def upsert_profile(self, profile: DynamicsProfile, activate: bool = True, save_yaml: bool = True) -> None:
        self.profiles[profile.profile_id] = profile
        if activate:
            self.active_profile_id = profile.profile_id
        if save_yaml:
            self.save()


# ----------------------------------------------------------------------
# 精确物理回归基：URDF 重力 + link6 腕部负载 4 参重力回归矩阵
# ----------------------------------------------------------------------
def compute_urdf_gravity_and_payload_regressor(
    model: Any,
    data: Any,
    arm_dof_cols: Sequence[int],
    q_rad: Sequence[float],
) -> Tuple[np.ndarray, np.ndarray]:
    """
    计算关节角 q_rad 处的：
        1. tau_urdf (6,): 官方 Alicia_M_v1_2 URDF 在 MuJoCo 中的静态重力力矩 (N·m)
        2. Y_payload (6, 4): 附着在 link6 上的未知刚体负载 [m_p, m_p*rx, m_p*ry, m_p*rz]
           对 6 个关节产生的精确重力力矩回归矩阵 (满足 tau_payload = Y_payload @ theta_p)。
    """
    import mujoco

    data.qvel[:] = 0.0
    data.qacc[:] = 0.0
    for i, jname in enumerate(ARM_JOINTS):
        data.joint(jname).qpos[0] = float(q_rad[i])
    mujoco.mj_forward(model, data)

    tau_urdf = np.array([float(data.qfrc_bias[dof]) for dof in arm_dof_cols], dtype=np.float64)

    body_id = int(model.body("link6").id)
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    jacr = np.zeros((3, model.nv), dtype=np.float64)
    mujoco.mj_jacBody(model, data, jacp, jacr, body_id)

    Jp = jacp[:, arm_dof_cols]  # (3, 6)
    Jr = jacr[:, arm_dof_cols]  # (3, 6)
    R_l6 = data.body("link6").xmat.reshape(3, 3)  # world <- link6
    e_z = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    Y = np.zeros((6, 4), dtype=np.float64)
    # U_p = +g * (m_p * p_z + sum_a (m_p * r_a) * (R_l6[:, a])_z)
    Y[:, 0] = GRAVITY_ACCEL * Jp[2, :]
    for a in range(3):
        u_a = R_l6[:, a]
        Y[:, 1 + a] = GRAVITY_ACCEL * (Jr.T @ np.cross(u_a, e_z))
    return tau_urdf, Y
