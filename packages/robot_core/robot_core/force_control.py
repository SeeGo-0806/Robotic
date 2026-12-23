"""
robot_core.force_control — 跨机器 50 Hz 最小充分力压触自适应夹爪力控引擎（V5.4 物理升级版）

核心第一性原理（结合真实多材质压触实测升级）：
    「柔触起步 · 按接触面温和定初力 · 刚度管稳定与防压扁 · 滑移按需补力」
    1. 彻底摒弃「刚度越大→目标力越大」的错误单调假设：
       - 真实物理中，轻质刚体（如轻木块/硬塑料盒/笔）接触面积小、局部压强高，所需总 mN 往往反而比大面积包络的软海绵更小！
       - 初始目标力由「有效接触面积 (active_taxels) × 温和单点基准面压 + 单点峰值防过压保护」连续决定：
         * 轻硬物（少量接触点、集中度略高）→ 自动给出极轻巧的最小稳定初力（~400–600 mN），绝不盲目大力硬挤；
         * 软弹性体（大面积多点包络、低局部压强）→ 自动给出柔和均匀面压（~550–1050 mN），稳贴不压瘪；
         * 易形变薄壁（空纸杯/薄瓶，微压期检测到刚度屈服衰减 rho_yield < 0.75）→ 自动降力并收紧形变硬底线 g_min_guard，绝不捏扁！
    2. 在线辨识刚度 K_eff 的真正物理职责：
       - 刚度归一化导纳增益 K_adm = alpha / (K_eff + K_0)，保持跨 100 倍刚度闭环一致临界阻尼、零振荡；
       - 动态夹爪阻抗刚度 Kp7(K_eff) 与形变压缩硬上限 Δg_max(K_eff, rho_yield)；
       - 决定滑移补力允许触达的安全天花板 max_safe_force_mn（硬物可按需升力扛重物，薄壁/脆物严格限力护形变）。
    3. 搬运/抬升按需补力（不滑绝不多加力）：
       - 仅当抬升或搬运中监测到压力中心 CoP 突变漂移或接触力骤降（真实滑移征兆）时，才在安全上限内逐步增加夹持力，
         直到重物不再滑移为止！
"""

from __future__ import annotations

import datetime
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml


_PACKAGE = Path(__file__).resolve().parent
_ROOT = _PACKAGE.parent.parent.parent
DEFAULT_TACTILE_PROFILE_YAML = (
    _ROOT / "hardware" / "calibration" / "tactile_grasp_profile.yaml"
    if _PACKAGE == _ROOT / "packages" / "robot_core" / "robot_core" and (_ROOT / "hardware").is_dir()
    else None
)
TACTILE_PROFILE_YAML = DEFAULT_TACTILE_PROFILE_YAML


@dataclass
class TactileFeatures:
    """统一封装单帧压触物理特征（兼容任意多点压触阵列与 MuJoCo 接触点列表）。"""

    left_force_mn: float = 0.0
    right_force_mn: float = 0.0
    effective_force_mn: float = 0.0     # 用于闭环控制的有效夹持力 (mN)
    peak_taxel_mn: float = 0.0          # 单点最大压强/力 (mN)
    active_taxels: int = 0              # 有效受力点数量 (0..120)
    stress_conc: float = 0.0            # 应力集中度 peak / total ∈ [0, 1]
    cop_left_mm: Optional[Tuple[float, float]] = None
    cop_right_mm: Optional[Tuple[float, float]] = None
    connected_left: bool = False
    connected_right: bool = False
    timestamp: float = 0.0
    valid: bool = False


@dataclass
class AdaptiveGraspStrategy:
    """在线微压辨识出的连续物理策略参数（全部 C¹ 平滑映射，最小充分力原则）。"""

    g_contact: float
    k_eff_mn_per_u: float               # 有效接触刚度 (mN / gripper-unit)
    k_early_mn_per_u: float
    k_late_mn_per_u: float
    yield_ratio: float                  # K_late / K_early (<0.72 表明薄壁屈服/易形变)
    relax_ratio: float                  # (F_peak - F_hold) / F_peak (粘弹性松弛)
    stress_conc: float                  # 峰值应力集中度
    stiffness_index: float              # 归一化连续刚度指数 s_K ∈ [0, 1]
    active_taxels: int = 0              # 辨识末段有效接触点数

    target_force_mn: float = 500.0      # 最小充分初始恒力 (mN) — 不滑就不多加力！
    max_safe_force_mn: float = 2000.0   # 滑移按需补力允许触达的最高安全力天花板 (mN)
    max_squeeze_units: float = 40.0     # 相对 g_contact 允许的最大内压行程 (夹爪单位)
    g_min_guard: float = 0.0            # 硬形变保护底线 (= max(0, g_contact - max_squeeze_units))
    adaptive_kp7: float = 160.0         # 动态夹爪阻抗刚度 Kp ∈ [105, 225]
    adaptive_k_adm: float = 0.005       # 刚度归一化导纳增益 (gripper-unit / mN)
    descriptor: str = ""                # 人眼可读的连续物理描述标签


@dataclass
class GripperForceStatus:
    """50 Hz 力控器实时状态快照。"""

    state: str = "IDLE"                 # IDLE | APPROACHING | PROBING | HOLDING | RELEASING | EMPTY | SAFETY_STOP
    g_cmd: float = 950.0
    g_actual: float = 950.0
    kp7_cmd: float = 180.0
    force_mn: float = 0.0
    target_force_mn: float = 0.0
    slip_boost_mn: float = 0.0
    slip_events: int = 0
    hold_duration_s: float = 0.0
    strategy: Optional[AdaptiveGraspStrategy] = None
    message: str = "压触力控待机"


@dataclass
class TactileGraspProfile:
    """最小充分力 + 指尖早停压触标定参数表（由 27 组真机多材质实测标定，持久化至 tactile_grasp_profile.yaml）。"""

    calibrated: bool = False
    updated_at: str = ""

    # 1. 轻触探知参数（真机 COM8 底噪 0.0 mN，门槛下调至 55 mN / 单点 28 mN 避免漏检纸杯与软纸）
    contact_force_thresh_mn: float = 55.0       # 判定首次接触的总力门槛 (mN)
    contact_peak_thresh_mn: float = 28.0        # 判定首次接触的单点峰值门槛 (mN，专治尖端单点轻触)
    approach_rate_u_per_s: float = 155.0        # 轻触闭合速度 (units/s)
    empty_grasp_g_min: float = 35.0             # 低于此开合度仍无力则判空抓

    # 2. 微压辨识与「已夹住即早停」三重硬停压门槛（绝不允许夹住后继续狂加 mN！）
    probe_max_delta_g: float = 28.0             # 微压最大试探行程 (units, ≈1.4 mm/指，防捏扁薄壁)
    probe_max_force_mn: float = 360.0           # 微压试探力封顶 (mN，远低于笔/石/杯过压红线)
    probe_rate_u_per_s: float = 105.0           # 微压缓慢推进速度 (units/s)
    probe_relax_hold_s: float = 0.14            # 微压末尾静置测松弛时间 (s)
    peak_stop_mn: float = 105.0                 # 指尖单点饱和早停门槛 (mN，真机笔/石/手机稳抓均在 108~124 mN)
    stall_lag_stop_u: float = 13.5              # 电机阻力滞后早停门槛 g_actual - g_cmd (u，过压前必跨 13.5 u)
    stall_torque_stop_nm: float = 0.35          # M7 电机阻力矩早停门槛 |tau7| (N·m，过压前必跨 0.35 N·m)

    # 3. 最小充分力初值与安全天花板参数（对齐 27 组真机 GRASPED 区间）
    k_soft_ref: float = 7.5                     # 极软弹性参考刚度 (mN/u, 真机海绵实测 7.34)
    k_rigid_ref: float = 110.0                  # 高刚性参考刚度 (mN/u)
    base_contact_floor_mn: float = 90.0         # 最小稳定接触底力 (mN)
    target_force_per_taxel_mn: float = 16.0     # 单有效测点温和目标面压 (mN/taxel)
    init_force_min_mn: float = 140.0            # 初始恒力安全下限 (mN，匹配纸杯/纸巾 110~176 mN)
    init_force_max_mn: float = 950.0            # 初始恒力温和上限 (mN，大面积重物初力温和，滑移再补)
    ceiling_soft_mn: float = 750.0              # 软物/薄壁滑移补力最高天花板 (mN，低于海绵/纸杯过压线)
    ceiling_rigid_mn: float = 2600.0            # 刚性非屈服物体（重硬物如手机）滑移按需补力天花板 (mN)
    max_squeeze_soft_u: float = 75.0            # 软弹性体允许最大包络压缩行程 (units)
    max_squeeze_rigid_u: float = 24.0           # 硬物最大行程保护余量 (units)
    kp7_soft: float = 110.0                     # 软/易形变物体 M7 柔顺刚度
    kp7_rigid: float = 220.0                    # 刚性物体 M7 稳固刚度

    # 4. 50 Hz 导纳闭环与滑移按需补力参数
    admittance_alpha: float = 0.24              # 归一化环路增益 (临界阻尼无振荡)
    admittance_k0: float = 14.0                 # 防除零正则刚度基底 (mN/u)
    force_deadband_ratio: float = 0.10          # 恒力死区比例 (±10%，适配真机 M7 12u 量化零微跳)
    force_deadband_min_mn: float = 45.0         # 恒力死区下限 (mN)
    max_step_u_per_tick: float = 4.0            # 单帧 20ms 最大夹爪调节步长
    slip_cop_thresh_mm: float = 2.5             # CoP 漂移滑移判定阈值 (mm)
    slip_force_drop_ratio: float = 0.18         # 接触力突降比例判定阈值
    slip_boost_step_mn: float = 180.0           # 单次滑移按需补力增量 (mN)

    # 5. 安全护栏（物理热保护与过载保护）
    hard_force_limit_mn: float = 5500.0         # 绝对防过载硬力红线 (mN)
    max_temp_c: float = 65.0                    # 夹爪电机线圈最高允许温度 (°C)
    max_hold_warn_s: float = 30.0               # 连续大力夹持热告警时长 (s)

    # 6. 实测材料标定记录
    material_samples: List[Dict[str, Any]] = field(default_factory=list)

    def to_yaml_dict(self) -> Dict[str, Any]:
        return {
            "policy": "fingertip_grasp_stop_v3",
            "calibrated": bool(self.calibrated),
            "updated_at": str(self.updated_at),
            "approach": {
                "contact_force_thresh_mn": round(float(self.contact_force_thresh_mn), 1),
                "contact_peak_thresh_mn": round(float(self.contact_peak_thresh_mn), 1),
                "approach_rate_u_per_s": round(float(self.approach_rate_u_per_s), 1),
                "empty_grasp_g_min": round(float(self.empty_grasp_g_min), 1),
            },
            "probe": {
                "probe_max_delta_g": round(float(self.probe_max_delta_g), 1),
                "probe_max_force_mn": round(float(self.probe_max_force_mn), 1),
                "probe_rate_u_per_s": round(float(self.probe_rate_u_per_s), 1),
                "probe_relax_hold_s": round(float(self.probe_relax_hold_s), 3),
                "peak_stop_mn": round(float(self.peak_stop_mn), 1),
                "stall_lag_stop_u": round(float(self.stall_lag_stop_u), 1),
                "stall_torque_stop_nm": round(float(self.stall_torque_stop_nm), 3),
            },
            "minimum_sufficient_mapping": {
                "k_soft_ref": round(float(self.k_soft_ref), 2),
                "k_rigid_ref": round(float(self.k_rigid_ref), 2),
                "base_contact_floor_mn": round(float(self.base_contact_floor_mn), 1),
                "target_force_per_taxel_mn": round(float(self.target_force_per_taxel_mn), 1),
                "init_force_min_mn": round(float(self.init_force_min_mn), 1),
                "init_force_max_mn": round(float(self.init_force_max_mn), 1),
                "ceiling_soft_mn": round(float(self.ceiling_soft_mn), 1),
                "ceiling_rigid_mn": round(float(self.ceiling_rigid_mn), 1),
                "max_squeeze_soft_u": round(float(self.max_squeeze_soft_u), 1),
                "max_squeeze_rigid_u": round(float(self.max_squeeze_rigid_u), 1),
                "kp7_soft": round(float(self.kp7_soft), 1),
                "kp7_rigid": round(float(self.kp7_rigid), 1),
            },
            "admittance_and_slip": {
                "admittance_alpha": round(float(self.admittance_alpha), 3),
                "admittance_k0": round(float(self.admittance_k0), 2),
                "force_deadband_ratio": round(float(self.force_deadband_ratio), 3),
                "force_deadband_min_mn": round(float(self.force_deadband_min_mn), 1),
                "max_step_u_per_tick": round(float(self.max_step_u_per_tick), 2),
                "slip_cop_thresh_mm": round(float(self.slip_cop_thresh_mm), 2),
                "slip_force_drop_ratio": round(float(self.slip_force_drop_ratio), 3),
                "slip_boost_step_mn": round(float(self.slip_boost_step_mn), 1),
            },
            "safety": {
                "hard_force_limit_mn": round(float(self.hard_force_limit_mn), 1),
                "max_temp_c": round(float(self.max_temp_c), 1),
                "max_hold_warn_s": round(float(self.max_hold_warn_s), 1),
            },
            "material_samples": list(self.material_samples),
        }

    @classmethod
    def from_yaml_dict(cls, d: Dict[str, Any]) -> "TactileGraspProfile":
        if not isinstance(d, dict):
            return cls()
        ap = d.get("approach", {}) or {}
        pr = d.get("probe", {}) or {}
        cm = d.get("minimum_sufficient_mapping") or d.get("continuous_mapping") or {}
        ad = d.get("admittance_and_slip", {}) or {}
        sf = d.get("safety", {}) or {}
        return cls(
            calibrated=bool(d.get("calibrated", False)),
            updated_at=str(d.get("updated_at", "")),
            contact_force_thresh_mn=float(ap.get("contact_force_thresh_mn", 55.0)),
            contact_peak_thresh_mn=float(ap.get("contact_peak_thresh_mn", 28.0)),
            approach_rate_u_per_s=float(ap.get("approach_rate_u_per_s", 155.0)),
            empty_grasp_g_min=float(ap.get("empty_grasp_g_min", 35.0)),
            probe_max_delta_g=float(pr.get("probe_max_delta_g", 28.0)),
            probe_max_force_mn=float(pr.get("probe_max_force_mn", 360.0)),
            probe_rate_u_per_s=float(pr.get("probe_rate_u_per_s", 105.0)),
            probe_relax_hold_s=float(pr.get("probe_relax_hold_s", 0.14)),
            peak_stop_mn=float(pr.get("peak_stop_mn", 105.0)),
            stall_lag_stop_u=float(pr.get("stall_lag_stop_u", 13.5)),
            stall_torque_stop_nm=float(pr.get("stall_torque_stop_nm", 0.35)),
            k_soft_ref=float(cm.get("k_soft_ref", 7.5)),
            k_rigid_ref=float(cm.get("k_rigid_ref", 110.0)),
            base_contact_floor_mn=float(cm.get("base_contact_floor_mn", 90.0)),
            target_force_per_taxel_mn=float(cm.get("target_force_per_taxel_mn", 16.0)),
            init_force_min_mn=float(cm.get("init_force_min_mn", 140.0)),
            init_force_max_mn=float(cm.get("init_force_max_mn", 950.0)),
            ceiling_soft_mn=float(cm.get("ceiling_soft_mn", 750.0)),
            ceiling_rigid_mn=float(cm.get("ceiling_rigid_mn", 2600.0)),
            max_squeeze_soft_u=float(cm.get("max_squeeze_soft_u", 75.0)),
            max_squeeze_rigid_u=float(cm.get("max_squeeze_rigid_u", 24.0)),
            kp7_soft=float(cm.get("kp7_soft", 110.0)),
            kp7_rigid=float(cm.get("kp7_rigid", 220.0)),
            admittance_alpha=float(ad.get("admittance_alpha", 0.24)),
            admittance_k0=float(ad.get("admittance_k0", 14.0)),
            force_deadband_ratio=float(ad.get("force_deadband_ratio", 0.10)),
            force_deadband_min_mn=float(ad.get("force_deadband_min_mn", 45.0)),
            max_step_u_per_tick=float(ad.get("max_step_u_per_tick", 4.0)),
            slip_cop_thresh_mm=float(ad.get("slip_cop_thresh_mm", 2.5)),
            slip_force_drop_ratio=float(ad.get("slip_force_drop_ratio", 0.18)),
            slip_boost_step_mn=float(ad.get("slip_boost_step_mn", 180.0)),
            hard_force_limit_mn=float(sf.get("hard_force_limit_mn", 5500.0)),
            max_temp_c=float(sf.get("max_temp_c", 65.0)),
            max_hold_warn_s=float(sf.get("max_hold_warn_s", 30.0)),
            material_samples=list(d.get("material_samples", []) or []),
        )


class TactileGraspProfileManager:
    """持久化管理 `hardware/calibration/tactile_grasp_profile.yaml`。"""

    def __init__(self, yaml_path: Optional[Path] = DEFAULT_TACTILE_PROFILE_YAML) -> None:
        self.yaml_path = Path(yaml_path) if yaml_path is not None else None
        self.profile = self.load()

    def load(self) -> TactileGraspProfile:
        if self.yaml_path is not None and self.yaml_path.exists():
            try:
                raw = yaml.safe_load(self.yaml_path.read_text(encoding="utf-8"))
                if isinstance(raw, dict):
                    return TactileGraspProfile.from_yaml_dict(raw)
            except Exception:
                pass
        return TactileGraspProfile()

    def save(self, profile: Optional[TactileGraspProfile] = None) -> Path:
        if self.yaml_path is None:
            raise ValueError("独立安装保存触觉标定时必须显式提供 yaml_path")
        if profile is not None:
            self.profile = profile
        self.profile.updated_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.yaml_path.parent.mkdir(parents=True, exist_ok=True)
        self.yaml_path.write_text(
            yaml.safe_dump(self.profile.to_yaml_dict(), allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )
        return self.yaml_path


# ----------------------------------------------------------------------
# 压触特征提取（统一兼容真机多点 mN 数组与 MuJoCo 接触点列表）
# ----------------------------------------------------------------------
def _cop_from_array(vals: np.ndarray, taxel_xy_mm: Optional[np.ndarray]) -> Optional[Tuple[float, float]]:
    w = np.maximum(0.0, np.asarray(vals, dtype=np.float64).ravel())
    total = float(np.sum(w))
    if total < 40.0 or taxel_xy_mm is None or len(taxel_xy_mm) < w.size:
        return None
    xy = np.asarray(taxel_xy_mm[: w.size], dtype=np.float64)
    return (float(np.sum(w * xy[:, 0]) / total), float(np.sum(w * xy[:, 1]) / total))


def extract_features_from_real_60pt(
    left_60_mn: np.ndarray,
    right_60_mn: np.ndarray,
    connected_left: bool,
    connected_right: bool,
    taxels_left_mm: Optional[np.ndarray] = None,
    taxels_right_mm: Optional[np.ndarray] = None,
    timestamp: float = 0.0,
) -> TactileFeatures:
    """从压触阵列（如 Synria 60 点 mN 数组）提取统一闭环特征。"""
    l_arr = np.maximum(0.0, np.asarray(left_60_mn, dtype=np.float64).ravel()) if connected_left else np.zeros(1)
    r_arr = np.maximum(0.0, np.asarray(right_60_mn, dtype=np.float64).ravel()) if connected_right else np.zeros(1)
    fl = float(np.sum(l_arr)) if connected_left else 0.0
    fr = float(np.sum(r_arr)) if connected_right else 0.0
    peak = float(max(np.max(l_arr) if connected_left else 0.0, np.max(r_arr) if connected_right else 0.0))
    active = int((np.sum(l_arr > 12.0) if connected_left else 0) + (np.sum(r_arr > 12.0) if connected_right else 0))

    if connected_left and connected_right:
        eff = max(0.5 * (fl + fr), 0.72 * max(fl, fr))
    elif connected_left:
        eff = fl
    elif connected_right:
        eff = fr
    else:
        eff = 0.0

    denom = max(1.0, fl + fr)
    conc = float(np.clip(peak / denom, 0.0, 1.0)) if (fl + fr) > 30.0 else 0.0

    return TactileFeatures(
        left_force_mn=fl,
        right_force_mn=fr,
        effective_force_mn=eff,
        peak_taxel_mn=peak,
        active_taxels=active,
        stress_conc=conc,
        cop_left_mm=_cop_from_array(l_arr, taxels_left_mm) if connected_left else None,
        cop_right_mm=_cop_from_array(r_arr, taxels_right_mm) if connected_right else None,
        connected_left=connected_left,
        connected_right=connected_right,
        timestamp=timestamp or time.perf_counter(),
        valid=bool(connected_left or connected_right),
    )


def extract_features_from_sim_contacts(
    left_contacts: Sequence[Tuple[float, float, float]],
    right_contacts: Sequence[Tuple[float, float, float]],
    timestamp: float = 0.0,
) -> TactileFeatures:
    """从 MuJoCo 接触点列表 [(x_mm, y_mm, force_mn), ...] 提取与真机同构的闭环特征。"""

    def _agg(pts: Sequence[Tuple[float, float, float]]):
        if not pts:
            return 0.0, 0.0, 0, None
        fs = np.array([max(0.0, float(p[2])) for p in pts], dtype=np.float64)
        tot = float(np.sum(fs))
        pk = float(np.max(fs))
        cnt = int(np.sum(fs > 12.0))
        if tot < 20.0:
            return tot, pk, cnt, None
        xs = np.array([float(p[0]) for p in pts], dtype=np.float64)
        ys = np.array([float(p[1]) for p in pts], dtype=np.float64)
        return tot, pk, cnt, (float(np.sum(fs * xs) / tot), float(np.sum(fs * ys) / tot))

    fl, pkl, cntl, copl = _agg(left_contacts)
    fr, pkr, cntr, copr = _agg(right_contacts)
    eff = max(0.5 * (fl + fr), 0.72 * max(fl, fr))
    peak = max(pkl, pkr)
    denom = max(1.0, fl + fr)
    conc = float(np.clip(0.35 * peak / denom, 0.0, 1.0)) if (fl + fr) > 30.0 else 0.0
    # 仿真单个几何接触点对应约 4 个真实压触微元
    approx_taxels = max(0, (cntl + cntr) * 4)
    return TactileFeatures(
        left_force_mn=fl,
        right_force_mn=fr,
        effective_force_mn=eff,
        peak_taxel_mn=peak,
        active_taxels=approx_taxels,
        stress_conc=conc,
        cop_left_mm=copl,
        cop_right_mm=copr,
        connected_left=True,
        connected_right=True,
        timestamp=timestamp or time.perf_counter(),
        valid=True,
    )


# ----------------------------------------------------------------------
# 最小充分力连续映射函数（柔触定初力 + 刚度管稳定与安全天花板）
# ----------------------------------------------------------------------
def compute_continuous_strategy(
    g_contact: float,
    probe_dg: Sequence[float],
    probe_f_mn: Sequence[float],
    f_peak_mn: float,
    f_hold_mn: float,
    stress_conc: float,
    profile: TactileGraspProfile,
    active_taxels: int = 12,
) -> AdaptiveGraspStrategy:
    """
    依据「最小充分力」第一性原理，由微压探知曲线与接触面特征连续计算最优控制策略：
      1. 初始恒力 `target_force_mn` 由「有效接触面积 × 温和单点面压 × 应力集中保护 × 屈服保护」决定，
         不随刚度单调增大——轻硬物自然只需极小总 mN，软弹性体自然按大面积温和包络；
      2. 刚度指数 `s_K` 与屈服衰减 `yield_ratio` 负责：
         - 刚度归一化导纳增益 `adaptive_k_adm`（跨 100× 刚度零振荡）；
         - 动态阻抗刚度 `adaptive_kp7` 与压缩形变硬底线 `g_min_guard`；
         - 滑移按需补力的安全天花板 `max_safe_force_mn`（重硬物可按需加力防滑，薄壁/脆物严守低天花板防压溃）。
    """
    dg = np.asarray(probe_dg, dtype=np.float64)
    ff = np.asarray(probe_f_mn, dtype=np.float64)

    def _slope(x: np.ndarray, y: np.ndarray) -> float:
        if x.size < 2 or float(np.ptp(x)) < 1.5:
            return max(1.0, float((y[-1] - y[0]) / max(1.5, float(x[-1] - x[0])))) if x.size >= 2 else 20.0
        xm, ym = float(np.mean(x)), float(np.mean(y))
        denom = float(np.sum((x - xm) ** 2))
        if denom < 1e-6:
            return 20.0
        return float(max(0.5, np.sum((x - xm) * (y - ym)) / denom))

    k_eff = _slope(dg, ff)
    mid = max(2, len(dg) // 2)
    k_early = _slope(dg[:mid], ff[:mid]) if len(dg) >= 4 else k_eff
    k_late = _slope(dg[mid - 1 :], ff[mid - 1 :]) if len(dg) >= 4 else k_eff
    yield_ratio = float(np.clip(k_late / max(1.0, k_early), 0.05, 2.0))
    relax_ratio = float(np.clip((f_peak_mn - f_hold_mn) / max(50.0, f_peak_mn), 0.0, 0.9))

    # 1. 对数刚度指数 s_K ∈ [0, 1]（仅用于导纳稳定、Kp7、形变底线与滑移天花板）
    lo_l = math.log(max(1.0, profile.k_soft_ref) + 1.0)
    hi_l = math.log(max(profile.k_soft_ref + 2.0, profile.k_rigid_ref) + 1.0)
    s_k = float(np.clip((math.log(max(0.5, k_eff) + 1.0) - lo_l) / max(1e-6, hi_l - lo_l), 0.0, 1.0))
    h_k = s_k * s_k * (3.0 - 2.0 * s_k)

    # 2. 屈服/压溃连续保护因子 beta_yield ∈ [0.48, 1.0]
    y_pen = float(np.clip((0.76 - yield_ratio) / 0.42, 0.0, 1.0))
    r_pen = float(np.clip((relax_ratio - 0.18) / 0.35, 0.0, 1.0))
    deform_severity = float(np.clip(max(y_pen, 0.70 * r_pen), 0.0, 1.0))
    beta_yield = 1.0 - 0.52 * deform_severity

    # 3. 应力集中连续保护因子 beta_conc ∈ [0.62, 1.0]（单点越集中、越锐利，总力越克制！）
    c_pen = float(np.clip((stress_conc - 0.20) / 0.40, 0.0, 1.0))
    beta_conc = 1.0 - 0.38 * c_pen

    # 4. 最小充分初始恒力：基于接触面积 (active_taxels) × 温和单点面压，完全解除“刚度→大力”的错误绑定！
    n_eff = float(np.clip(active_taxels if active_taxels > 0 else 10, 4, 42))
    area_gentle_force = profile.base_contact_floor_mn + profile.target_force_per_taxel_mn * n_eff
    target_force = float(
        np.clip(
            area_gentle_force * beta_yield * beta_conc,
            profile.init_force_min_mn,
            profile.init_force_max_mn,
        )
    )

    # 5. 滑移按需补力安全天花板：非屈服刚体允许抬升重物时按需补到较高力，软物/屈服薄壁严格封顶！
    base_ceiling = profile.ceiling_soft_mn + h_k * (profile.ceiling_rigid_mn - profile.ceiling_soft_mn)
    max_safe_force = float(
        np.clip(
            base_ceiling * (1.0 - 0.65 * deform_severity) * (0.85 + 0.15 * beta_conc),
            target_force + 180.0,
            profile.hard_force_limit_mn * 0.85,
        )
    )

    # 6. 最大允许压缩形变底线（防压溃薄壁/硬脆物）
    base_squeeze = profile.max_squeeze_soft_u - h_k * (profile.max_squeeze_soft_u - profile.max_squeeze_rigid_u)
    probe_used = float(dg[-1]) if dg.size > 0 else 18.0
    max_squeeze = float(
        np.clip(
            base_squeeze * (1.0 - 0.62 * deform_severity),
            max(14.0, probe_used + 8.0),
            profile.max_squeeze_soft_u,
        )
    )
    g_min_guard = float(max(0.0, g_contact - max_squeeze))

    # 7. 动态阻抗 Kp7 & 刚度归一化导纳增益（跨 100× 刚度保持一致阻尼零振荡）
    kp_raw = profile.kp7_soft + h_k * (profile.kp7_rigid - profile.kp7_soft)
    adaptive_kp7 = round(float(np.clip(kp_raw * (1.0 - 0.25 * deform_severity), 100.0, 235.0)), 1)
    adaptive_k_adm = float(profile.admittance_alpha / (max(1.0, k_eff) + profile.admittance_k0))

    if deform_severity >= 0.45:
        tag = f"易形变护形 (屈服比={yield_ratio:.2f})"
    elif s_k >= 0.65:
        tag = f"刚体轻握 (接触{int(n_eff)}点)"
    elif s_k <= 0.35:
        tag = f"柔弹包络 (接触{int(n_eff)}点)"
    else:
        tag = f"中柔自适应 (接触{int(n_eff)}点)"
    descriptor = f"K={k_eff:.1f} mN/u · {tag}"

    return AdaptiveGraspStrategy(
        g_contact=round(float(g_contact), 1),
        k_eff_mn_per_u=round(k_eff, 2),
        k_early_mn_per_u=round(k_early, 2),
        k_late_mn_per_u=round(k_late, 2),
        yield_ratio=round(yield_ratio, 3),
        relax_ratio=round(relax_ratio, 3),
        stress_conc=round(float(stress_conc), 3),
        stiffness_index=round(s_k, 3),
        active_taxels=int(active_taxels),
        target_force_mn=round(target_force, 1),
        max_safe_force_mn=round(max_safe_force, 1),
        max_squeeze_units=round(max_squeeze, 1),
        g_min_guard=round(g_min_guard, 1),
        adaptive_kp7=adaptive_kp7,
        adaptive_k_adm=adaptive_k_adm,
        descriptor=descriptor,
    )


# ----------------------------------------------------------------------
# 50 Hz 最小充分力压触状态机（真机 / 仿真 / 跨机器 100% 共用）
# ----------------------------------------------------------------------
class AdaptiveTactileGripperController:
    """
    50 Hz 最小充分力压触夹爪控制器：
        IDLE -> APPROACHING -> PROBING (微压+松弛辨识) -> HOLDING (温和初力 + 滑移按需补力) -> RELEASING
    完全解耦底层硬件通信，任何夹爪/压触适配器每帧调用 `step(dt, g_actual, features, m7_temp_c)` 即可复用。
    """

    def __init__(self, profile: Optional[TactileGraspProfile] = None) -> None:
        self.profile = profile or TactileGraspProfileManager().profile
        self.state: str = "IDLE"
        self.g_cmd: float = 950.0
        self.kp7_cmd: float = 180.0
        self.strategy: Optional[AdaptiveGraspStrategy] = None

        self._g_contact: float = 950.0
        self._probe_dg: List[float] = []
        self._probe_f: List[float] = []
        self._probe_peak_f: float = 0.0
        self._probe_conc_max: float = 0.0
        self._probe_active_max: int = 0
        self._probe_relax_elapsed: float = 0.0
        self._probe_in_relax: bool = False

        self._f_ema: float = 0.0
        self._hold_f_ref: float = 0.0
        self._hold_t: float = 0.0
        self._cop_ref_l: Optional[Tuple[float, float]] = None
        self._cop_ref_r: Optional[Tuple[float, float]] = None
        self._slip_boost_mn: float = 0.0
        self._slip_events: int = 0
        self._slip_cooldown_s: float = 0.0
        self._last_tactile_ts: Optional[float] = None
        self._last_overload_ts: Optional[float] = None
        self._g_release_target: float = 950.0
        self._last_status = GripperForceStatus()

    @property
    def is_active(self) -> bool:
        return self.state in ("APPROACHING", "PROBING", "HOLDING", "RELEASING")

    def start_grasp(self, g_current: float) -> GripperForceStatus:
        """启动一次全自动最小充分力压触抓取。"""
        self.state = "APPROACHING"
        self.g_cmd = float(np.clip(g_current, 0.0, 1000.0))
        self.kp7_cmd = float(self.profile.kp7_soft + 30.0)
        self.strategy = None
        self._probe_dg.clear()
        self._probe_f.clear()
        self._probe_peak_f = 0.0
        self._probe_conc_max = 0.0
        self._probe_active_max = 0
        self._probe_relax_elapsed = 0.0
        self._probe_in_relax = False
        self._f_ema = 0.0
        self._hold_f_ref = 0.0
        self._hold_t = 0.0
        self._cop_ref_l = None
        self._cop_ref_r = None
        self._slip_boost_mn = 0.0
        self._slip_events = 0
        self._slip_cooldown_s = 0.0
        self._last_tactile_ts = None
        self._last_overload_ts = None
        self._last_status = GripperForceStatus(
            state=self.state,
            g_cmd=self.g_cmd,
            g_actual=self.g_cmd,
            kp7_cmd=self.kp7_cmd,
            message="正在轻柔闭合探知物体接触...",
        )
        return self._last_status

    def start_release(self, g_current: float, g_open: float = 950.0) -> GripperForceStatus:
        """平稳张开松开物体并退出恒力保持。"""
        self.state = "RELEASING"
        self.g_cmd = float(np.clip(g_current, 0.0, 1000.0))
        self._g_release_target = float(np.clip(g_open, 0.0, 1000.0))
        self.kp7_cmd = 160.0
        self._last_tactile_ts = None
        self._last_overload_ts = None
        self._last_status = GripperForceStatus(
            state=self.state,
            g_cmd=self.g_cmd,
            g_actual=self.g_cmd,
            kp7_cmd=self.kp7_cmd,
            message="正在平稳松开夹爪...",
        )
        return self._last_status

    def stop(self) -> None:
        self.state = "IDLE"
        self._last_tactile_ts = None
        self._last_overload_ts = None
        self._last_status = GripperForceStatus(
            state="IDLE",
            g_cmd=self.g_cmd,
            g_actual=self.g_cmd,
            kp7_cmd=self.kp7_cmd,
            strategy=self.strategy,
            message="压触力控已停止",
        )

    def get_status(self) -> GripperForceStatus:
        return self._last_status

    def step(
        self,
        dt: float,
        g_actual: float,
        features: TactileFeatures,
        m7_temp_c: float = 0.0,
        m7_torque_nm: float = 0.0,
        g_sent: Optional[float] = None,
    ) -> Tuple[float, float, GripperForceStatus]:
        dt = float(np.clip(dt, 0.002, 0.10))
        p = self.profile
        f_now = float(features.effective_force_mn)
        pk_now = float(features.peak_taxel_mn)
        g_ref_for_lag = float(g_sent) if g_sent is not None else float(self.g_cmd)
        motor_lag = float(g_actual) - g_ref_for_lag
        bilateral_ok = (
            (features.left_force_mn >= 25.0 and features.right_force_mn >= 25.0)
            if (features.connected_left and features.connected_right)
            else (f_now >= p.contact_force_thresh_mn)
        )
        # 三重「已物理夹稳」早停判据（27 组真机实测标定，绝不允许夹住后继续加 mN！）
        peak_saturated = bilateral_ok and (pk_now >= p.peak_stop_mn)
        mech_stalled = (f_now >= p.contact_force_thresh_mn) and (
            (motor_lag >= p.stall_lag_stop_u) or (abs(float(m7_torque_nm)) >= p.stall_torque_stop_nm)
        )

        ts = float(features.timestamp)
        has_pos_ts = math.isfinite(ts) and ts > 0.0

        # 全局硬安全护栏（电机过温独立于压触帧时间戳，重复帧下仍须立即泄压停机）
        if m7_temp_c > p.max_temp_c and self.state in ("APPROACHING", "PROBING", "HOLDING"):
            self.g_cmd = min(1000.0, float(g_actual) + 40.0)
            self.state = "SAFETY_STOP"
            return self._emit(g_actual, f_now, f"⚠ 夹爪过温保护 ({m7_temp_c:.1f}°C > {p.max_temp_c:.0f}°C)，已自动泄压")

        # 压触超载硬护栏：单独追踪已处理的超载正时间戳 _last_overload_ts，
        # 同一正时间戳先低力后首次超载仍响应一次（不更新滤波），同一/倒退正时间戳绝不反复累计泄压
        if f_now > p.hard_force_limit_mn and self.state in ("APPROACHING", "PROBING", "HOLDING"):
            overload_is_stale = has_pos_ts and (self._last_overload_ts is not None) and (ts <= self._last_overload_ts)
            if not overload_is_stale:
                if has_pos_ts:
                    self._last_overload_ts = ts
                self.g_cmd = min(1000.0, self.g_cmd + 15.0)
                if self.state != "HOLDING":
                    self.state = "SAFETY_STOP"
                    return self._emit(g_actual, f_now, f"⚠ 压触超载保护 ({f_now:.0f} mN > {p.hard_force_limit_mn:.0f} mN)，已立即回退")

        if self.state in ("IDLE", "EMPTY", "SAFETY_STOP"):
            return self._emit(g_actual, f_now, self._last_status.message)

        if self.state == "RELEASING":
            step_open = 380.0 * dt
            if self.g_cmd < self._g_release_target - step_open:
                self.g_cmd += step_open
                return self._emit(g_actual, f_now, f"平稳松开夹爪 ({self.g_cmd:.0f} → {self._g_release_target:.0f})")
            self.g_cmd = self._g_release_target
            self.state = "IDLE"
            self.strategy = None
            self._last_tactile_ts = None
            self._last_overload_ts = None
            return self._emit(g_actual, f_now, "已平稳松开，压触力控待机")

        if not features.valid:
            self.state = "SAFETY_STOP"
            return self._emit(g_actual, f_now, "⚠ 未检测到有效压触数据，已安全暂停夹持以防压坏物体")

        # 样本新鲜度门控：相同或倒退的正时间戳不得反复推进抓取、滤波、计数或探测（保留 timestamp<=0 合成输入兼容）
        if has_pos_ts:
            if self._last_tactile_ts is not None and ts <= self._last_tactile_ts:
                f_disp = self._f_ema if (self.state == "HOLDING" and self._f_ema > 1e-3) else f_now
                stale_msg = self._last_status.message
                if "[重复帧保持]" not in stale_msg:
                    stale_msg = f"{stale_msg} [重复帧保持]" if stale_msg else "[重复帧保持]"
                return self._emit(g_actual, f_disp, stale_msg)
            self._last_tactile_ts = ts

        self._f_ema = f_now if self._f_ema <= 1e-3 else (0.55 * self._f_ema + 0.45 * f_now)

        if self.state == "APPROACHING":
            touched = (f_now >= p.contact_force_thresh_mn) or (pk_now >= p.contact_peak_thresh_mn)
            if touched:
                self._g_contact = float(g_actual)
                self.g_cmd = float(g_actual)
                self._probe_dg = [0.0]
                self._probe_f = [f_now]
                self._probe_peak_f = f_now
                self._probe_conc_max = features.stress_conc
                self._probe_active_max = int(features.active_taxels)
                self._probe_relax_elapsed = 0.0
                self._probe_in_relax = False
                self.state = "PROBING"
                return self._emit(g_actual, f_now, f"检测到指尖轻触 (g={self._g_contact:.0f}, F={f_now:.0f}mN, 峰={pk_now:.0f}mN)，开始柔顺辨识...")

            self.g_cmd = max(0.0, self.g_cmd - p.approach_rate_u_per_s * dt)
            if g_actual <= p.empty_grasp_g_min and self.g_cmd <= p.empty_grasp_g_min:
                self.state = "EMPTY"
                return self._emit(g_actual, f_now, "未夹到物体（空抓保护已触发）")
            return self._emit(g_actual, f_now, f"轻柔闭合探知中 (g={g_actual:.0f}, F={f_now:.0f}mN)...")

        if self.state == "PROBING":
            dg_now = max(0.0, self._g_contact - float(g_actual))
            if not self._probe_in_relax:
                self._probe_dg.append(dg_now)
                self._probe_f.append(f_now)
                self._probe_peak_f = max(self._probe_peak_f, f_now)
                self._probe_conc_max = max(self._probe_conc_max, features.stress_conc)
                self._probe_active_max = max(self._probe_active_max, int(features.active_taxels))

                buckled_early = len(self._probe_f) >= 6 and (self._probe_peak_f > 150.0) and (f_now < self._probe_peak_f * 0.88)
                reached_cap = (
                    (dg_now >= p.probe_max_delta_g)
                    or (f_now >= p.probe_max_force_mn)
                    or peak_saturated
                    or mech_stalled
                    or buckled_early
                )

                if reached_cap:
                    # 立刻锁在当前实际开合度，绝不继续内压！
                    self.g_cmd = float(g_actual)
                    self._probe_in_relax = True
                    self._probe_relax_elapsed = 0.0
                else:
                    self.g_cmd = max(0.0, self.g_cmd - p.probe_rate_u_per_s * dt)
                return self._emit(g_actual, f_now, f"微压辨识中 (Δg={dg_now:.1f}, F={f_now:.0f}mN, 峰={pk_now:.0f}mN, 点数={features.active_taxels})...")
            else:
                self._probe_relax_elapsed += dt
                if self._probe_relax_elapsed < p.probe_relax_hold_s:
                    return self._emit(g_actual, f_now, f"静置测算形变松弛 ({self._probe_relax_elapsed*1000:.0f}ms)...")

                strat = compute_continuous_strategy(
                    g_contact=self._g_contact,
                    probe_dg=self._probe_dg,
                    probe_f_mn=self._probe_f,
                    f_peak_mn=self._probe_peak_f,
                    f_hold_mn=f_now,
                    stress_conc=self._probe_conc_max,
                    profile=p,
                    active_taxels=max(self._probe_active_max, int(features.active_taxels)),
                )
                # 若微压期已触发指尖峰值饱和或机械阻力锁停，则当前实测力本身即已稳抓——直接将初力封顶在当前实测力，绝不继续加 mN！
                if (peak_saturated or mech_stalled) and f_now >= p.contact_force_thresh_mn:
                    strat.target_force_mn = round(min(strat.target_force_mn, max(p.init_force_min_mn, f_now)), 1)
                self.strategy = strat
                self.kp7_cmd = strat.adaptive_kp7
                self._hold_t = 0.0
                self._hold_f_ref = self._f_ema if self._f_ema > 1e-3 else f_now
                self._cop_ref_l = features.cop_left_mm
                self._cop_ref_r = features.cop_right_mm
                self._slip_boost_mn = 0.0
                self._slip_events = 0
                self.state = "HOLDING"
                return self._emit(
                    g_actual,
                    f_now,
                    f"✓ 指尖稳抓锁定 [{strat.descriptor}] → 初力={strat.target_force_mn:.0f}mN (防滑上限 {strat.max_safe_force_mn:.0f}mN)",
                )

        if self.state == "HOLDING" and self.strategy is not None:
            strat = self.strategy
            self._hold_t += dt
            self._slip_cooldown_s = max(0.0, self._slip_cooldown_s - dt)

            if self._hold_f_ref <= 1e-3:
                self._hold_f_ref = self._f_ema

            cop_drift_mm = 0.0
            if self._cop_ref_l is not None and features.cop_left_mm is not None:
                cop_drift_mm = max(
                    cop_drift_mm,
                    math.hypot(features.cop_left_mm[0] - self._cop_ref_l[0], features.cop_left_mm[1] - self._cop_ref_l[1]),
                )
            if self._cop_ref_r is not None and features.cop_right_mm is not None:
                cop_drift_mm = max(
                    cop_drift_mm,
                    math.hypot(features.cop_right_mm[0] - self._cop_ref_r[0], features.cop_right_mm[1] - self._cop_ref_r[1]),
                )

            # 硬防过压锁停最高优先级：任何滑移判定绝不得覆盖单点饱和或机械堵转，且锁停期间绝不积攒防滑补力！
            hard_lock = peak_saturated or mech_stalled
            cur_target = min(strat.max_safe_force_mn, strat.target_force_mn + self._slip_boost_mn)

            if hard_lock:
                # 锁停期间同步重置滤波状态与历史力/CoP 基线，消除 1~2 帧短锁解除后的 EMA 残差误判
                self._f_ema = f_now
                self._hold_f_ref = f_now
                if features.cop_left_mm is not None:
                    self._cop_ref_l = features.cop_left_mm
                if features.cop_right_mm is not None:
                    self._cop_ref_r = features.cop_right_mm
            else:
                if self._hold_t > 0.35 and self._slip_cooldown_s <= 0.0:
                    # 仅依据历史实测保持力基线 _hold_f_ref 计算真实力降，绝不把目标差 (cur_target - _f_ema) 当作力降！
                    hist_force_drop = (self._hold_f_ref - self._f_ema) / max(100.0, self._hold_f_ref)
                    slip_detected = (cop_drift_mm >= p.slip_cop_thresh_mm) or (
                        hist_force_drop >= p.slip_force_drop_ratio and f_now > p.contact_force_thresh_mn
                    )
                    if slip_detected and (cur_target < strat.max_safe_force_mn - 20.0):
                        self._slip_boost_mn = min(
                            strat.max_safe_force_mn - strat.target_force_mn,
                            self._slip_boost_mn + p.slip_boost_step_mn,
                        )
                        self._slip_events += 1
                        self._slip_cooldown_s = 0.25
                        self._hold_f_ref = self._f_ema
                        self._cop_ref_l = features.cop_left_mm
                        self._cop_ref_r = features.cop_right_mm
                        cur_target = min(strat.max_safe_force_mn, strat.target_force_mn + self._slip_boost_mn)
                # 正常保持期平滑更新历史力基线（上升跟踪稍快、下降保持惯性以保留突降辨识度）
                if self._f_ema >= self._hold_f_ref:
                    self._hold_f_ref = 0.85 * self._hold_f_ref + 0.15 * self._f_ema
                else:
                    self._hold_f_ref = 0.96 * self._hold_f_ref + 0.04 * self._f_ema

            err_f = cur_target - self._f_ema
            deadband = max(p.force_deadband_min_mn, cur_target * p.force_deadband_ratio)
            if hard_lock:
                if err_f > deadband:
                    # 严禁收紧：保持不低于当前 g_cmd（若有显著滞后则温和泄滞，绝不减小 g_cmd）
                    self.g_cmd = max(self.g_cmd, float(g_actual) - 8.0)
                elif err_f < -deadband:
                    # 实测力高于目标时允许单向放松 (delta_g > 0)
                    delta_g = -float(np.clip(strat.adaptive_k_adm * err_f, -p.max_step_u_per_tick, 0.0))
                    self.g_cmd = float(np.clip(self.g_cmd + delta_g, strat.g_min_guard, 1000.0))
            elif abs(err_f) > deadband:
                delta_g = -float(np.clip(strat.adaptive_k_adm * err_f, -p.max_step_u_per_tick, p.max_step_u_per_tick))
                self.g_cmd = float(np.clip(self.g_cmd + delta_g, strat.g_min_guard, 1000.0))

            warn_tag = " [⚠长时夹持注意散热]" if self._hold_t > p.max_hold_warn_s else ""
            slip_tag = f" | 防滑补力+{self._slip_boost_mn:.0f}mN({self._slip_events}次)" if self._slip_events > 0 else ""
            lock_tag = " [✓已锁停防过压]" if hard_lock else ""
            msg = f"恒力保持 F={self._f_ema:.0f}/{cur_target:.0f}mN | {strat.descriptor} | Kp7={self.kp7_cmd:.0f}{lock_tag}{slip_tag}{warn_tag}"
            return self._emit(g_actual, self._f_ema, msg)

        return self._emit(g_actual, f_now, "压触力控运行中")

    def _emit(self, g_actual: float, force_mn: float, message: str) -> Tuple[float, float, GripperForceStatus]:
        cur_tgt = 0.0
        if self.strategy is not None:
            cur_tgt = min(self.strategy.max_safe_force_mn, self.strategy.target_force_mn + self._slip_boost_mn)
        st = GripperForceStatus(
            state=self.state,
            g_cmd=round(float(self.g_cmd), 1),
            g_actual=round(float(g_actual), 1),
            kp7_cmd=round(float(self.kp7_cmd), 1),
            force_mn=round(float(force_mn), 1),
            target_force_mn=round(float(cur_tgt), 1),
            slip_boost_mn=round(float(self._slip_boost_mn), 1),
            slip_events=int(self._slip_events),
            hold_duration_s=round(float(self._hold_t), 1),
            strategy=self.strategy,
            message=message,
        )
        self._last_status = st
        return float(self.g_cmd), float(self.kp7_cmd), st
