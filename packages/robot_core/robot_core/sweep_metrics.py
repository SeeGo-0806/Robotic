"""Offline trajectory response metrics. No gain updates or device access."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np


@dataclass
class SweepMetrics:
    """单关节平滑往复扫频评估指标（直接量化“准不准”和“卡不卡”）"""
    joint_idx: int
    kp_tested: float
    kd_tested: float
    amp_deg: float
    track_rms_deg: float          # 动态跟踪均方根误差 (deg)
    max_err_deg: float            # 最大跟踪滞后 (deg)
    vel_ripple_deg_s: float       # 高频速度顿挫度 (deg/s) — 越小越丝滑！
    torque_ripple_nm: float       # 高频力矩抖动纹波 (N·m)
    peak_torque_nm: float
    smoothness_score: float       # 0 ~ 100 精密平稳综合评分 (丝滑45% + 精度40% + 零超调15%)
    overshoot_deg: float = 0.0    # 换向/稳态超调峰值 (deg)
    diagnosis: str = ""
    advice: str = ""

    # 兼容旧字段名（便于 UI 表格平滑过渡）
    @property
    def steady_err_deg(self) -> float:
        return self.track_rms_deg

    @property
    def overshoot_pct(self) -> float:
        return self.vel_ripple_deg_s

    @property
    def settling_rms_deg(self) -> float:
        return self.torque_ripple_nm


# 兼容旧符号名
StepMetrics = SweepMetrics


def _high_pass_rms(signal_arr: np.ndarray) -> float:
    """用二阶差分提取高频抖动/顿挫分量 RMS（自动消除低频平滑运动趋势，专测“卡卡的”）。"""
    arr = np.asarray(signal_arr, dtype=np.float64)
    if arr.size < 6:
        return 0.0
    # 5 点移动平均作为低频平滑趋势，残差即为高频顿挫/齿槽抖动
    kernel = np.ones(5, dtype=np.float64) / 5.0
    smooth = np.convolve(arr, kernel, mode="valid")
    resid = arr[2:-2] - smooth
    return float(np.sqrt(np.mean(resid * resid)))


def evaluate_sweep_response(
    times_s: Sequence[float],
    q_target_deg: Sequence[float],
    q_actual_deg: Sequence[float],
    vel_target_deg_s: Sequence[float],
    vel_actual_deg_s: Sequence[float],
    torques_nm: Sequence[float],
    joint_idx: int,
    kp: float,
    kd: float,
    amp_deg: float = 12.0,
) -> SweepMetrics:
    """评估平滑轨迹跟踪的精度与丝滑度（同时给出 0~100 评分与中文调参建议）。"""
    qt = np.asarray(q_target_deg, dtype=np.float64)
    qa = np.asarray(q_actual_deg, dtype=np.float64)
    vt = np.asarray(vel_target_deg_s, dtype=np.float64)
    va = np.asarray(vel_actual_deg_s, dtype=np.float64)
    tau = np.asarray(torques_nm, dtype=np.float64) if len(torques_nm) > 0 else np.zeros_like(qa)

    err = qt - qa
    track_rms = float(np.sqrt(np.mean(err * err))) if err.size > 0 else 0.0
    max_err = float(np.max(np.abs(err))) if err.size > 0 else 0.0

    # 若驱动未返回有效速度，则由角度数值微分估算
    if va.size == qa.size and np.max(np.abs(va)) > 1e-3:
        vel_err = va - vt
        vel_ripple = _high_pass_rms(vel_err)
    elif qa.size >= 6:
        dt = float(np.median(np.diff(times_s))) if len(times_s) >= 2 else 0.01
        va_num = np.gradient(qa, max(1e-4, dt))
        vel_ripple = _high_pass_rms(va_num - vt)
    else:
        vel_ripple = 0.0

    torque_ripple = _high_pass_rms(tau)
    peak_tau = float(np.max(np.abs(tau))) if tau.size > 0 else 0.0

    # 换向与稳态超调量化 (deg)：检测轨迹超出目标包络或静置段震荡尖峰
    if qt.size >= 6:
        env_over = max(
            0.0,
            float(np.max(qa) - np.max(qt)),
            float(np.min(qt) - np.min(qa)),
        )
        rest_mask = np.abs(vt) < 2.0
        if np.any(rest_mask):
            ring_over = max(0.0, float(np.percentile(np.abs(err[rest_mask]), 95)) - track_rms)
        else:
            ring_over = 0.0
        spike_over = max(0.0, max_err - 2.2 * track_rms) * 0.5
        overshoot_deg = float(max(env_over, 0.5 * ring_over, spike_over))
    else:
        overshoot_deg = 0.0

    # 精密平稳平衡型目标函数 (100 分制 — 严格对应：丝滑 45% + 跟踪精度 40% + 零超调 15%)：
    #   1. 丝滑无抖动 (45 分)：速度顿挫 (最多扣 28) + 力矩纹波 (最多扣 17)
    #   2. 精准低滞后 (40 分)：动态 RMS 误差每 1° 扣 14 分 (最多扣 40)
    #   3. 零超调抑制 (15 分)：超调峰值 > 0.25° 每 1° 扣 6 分 (最多扣 15)
    penalty_vel = min(28.0, max(0.0, vel_ripple - 1.2) * 3.0)
    penalty_tau = min(17.0, max(0.0, torque_ripple - 0.06) * 32.0)
    penalty_smooth = min(45.0, penalty_vel + penalty_tau)
    penalty_err = min(40.0, track_rms * 14.0)
    penalty_over = min(15.0, max(0.0, overshoot_deg - 0.25) * 6.0)
    score = float(np.clip(100.0 - penalty_smooth - penalty_err - penalty_over, 0.0, 100.0))

    # 诊断与明确调参建议
    diag_list = []
    advice_list = []
    if vel_ripple > 6.0 or torque_ripple > 0.55:
        diag_list.append("明显顿挫/齿槽抖动")
        advice_list.append("降 Kd 0.25~0.4、微降 Kp")
    elif vel_ripple > 3.8 or torque_ripple > 0.35:
        diag_list.append("轻微发涩/细抖")
        advice_list.append("略降 Kd 0.15~0.2")

    if track_rms > 2.2:
        diag_list.append(f"滞后偏大({track_rms:.2f}°)")
        advice_list.append("温和提升 Kp +15%")
    elif track_rms > 1.25:
        diag_list.append(f"轻微静差({track_rms:.2f}°)")
        advice_list.append("微升 Kp +8%")

    if overshoot_deg > 1.2:
        diag_list.append(f"轻微超调({overshoot_deg:.2f}°)")
        advice_list.append("微调阻尼比")

    if not diag_list:
        diag_list.append("丝滑精准")
        advice_list.append("保持当前参数")

    return SweepMetrics(
        joint_idx=joint_idx,
        kp_tested=round(float(kp), 1),
        kd_tested=round(float(kd), 2),
        amp_deg=round(float(amp_deg), 1),
        track_rms_deg=round(track_rms, 3),
        max_err_deg=round(max_err, 3),
        vel_ripple_deg_s=round(vel_ripple, 2),
        torque_ripple_nm=round(torque_ripple, 3),
        peak_torque_nm=round(peak_tau, 2),
        smoothness_score=round(score, 1),
        overshoot_deg=round(overshoot_deg, 3),
        diagnosis="，".join(diag_list),
        advice="；".join(advice_list),
    )
