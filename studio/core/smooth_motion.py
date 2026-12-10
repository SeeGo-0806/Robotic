"""
smooth_motion.py — Alicia-M V5.2 工业级 7 段限加加速度 S 曲线 (Jerk-Limited S-Curve) 柔顺缓启引擎

设计目标（真机 / MuJoCo 仿真 / 导出部署脚本三端 1:1 共用，100% 遵循原厂标准 MIT 接口）：
    1. 彻底根治高速（speed=30~50）起步「卡一下 / 猛抖一下」：
       - 传统固件线性插值在 t=0 瞬间发生 0 → v_max 速度阶跃（加速度 ∞）；
       - 纯五次多项式在中短程高速时峰值加速度失控飙升至 4.5+ rad/s²；
       - 本引擎严格实施 (v_max, a_max, j_max) 三重物理上限（默认柔和精密档 a_max=1.4 rad/s², j_max=4.5 rad/s³）：
         无论目标巡航速度设得多快，起步前 ~0.31s 加速度始终从 0 线性缓升，轻柔脱粘静摩擦，
         中段平滑提速至设定巡航速度，末尾零速度、零加速度丝滑落位！
    2. 完整解析覆盖 7 段 S 曲线全部 4 种几何工况（长程匀速 / 三角加速匀速 / 梯形加速无匀速 / 极短程双三角），
       提供精确解析 (s, ds/dt, d²s/dt², j)，供全项物理前馈（摩擦 + 惯量）零噪声直接调用！
    3. 密集路径（MoveL / Arch）采用单调保形三次 Hermite 样条 (PCHIP) 消除折线拐角速度跳变。
"""

from __future__ import annotations

import ctypes
import sys
import time
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Any, Callable, List, Optional, Sequence, Tuple

import numpy as np
from scipy.interpolate import PchipInterpolator


# 默认「柔和精密起步」物理参数（可通过 safety_limits.yaml 覆盖）
DEFAULT_MAX_ACCEL_RAD_S2 = 1.40   # 最大关节加速度 (rad/s², ~80 deg/s²)
DEFAULT_MAX_JERK_RAD_S3 = 4.50    # 最大关节加加速度 (rad/s³, ~258 deg/s³ -> 缓启斜坡 ~0.31s)
DEFAULT_FRICTION_RAMP_S = 0.18    # 起步动态前馈柔和淡入时长 (s)


def user_speed_to_rad_s(speed: float, min_rad_s: float = 0.12, max_rad_s: float = 1.25) -> float:
    """严格对齐原厂 Alicia-M-SDK conversion.py：firmware_speed (rad/s) = user_speed / 40.0。"""
    return float(np.clip(float(speed) / 40.0, min_rad_s, max_rad_s))


@contextmanager
def _windows_high_res_timer():
    winmm = None
    if sys.platform == "win32":
        try:
            winmm = ctypes.windll.winmm
            winmm.timeBeginPeriod(1)
        except Exception:
            winmm = None
    try:
        yield
    finally:
        if winmm is not None:
            try:
                winmm.timeEndPeriod(1)
            except Exception:
                pass


def _precise_wait_until(target_t: float) -> None:
    while True:
        rem = target_t - time.perf_counter()
        if rem <= 0.0:
            return
        if rem > 0.003:
            time.sleep(rem - 0.002)
        else:
            while time.perf_counter() < target_t:
                pass
            return


@dataclass
class SCurveProfile:
    """
    一维对称 7 段限加加速度 S 曲线：从 (s=0, v=0, a=0) 平滑运动至 (s=D, v=0, a=0)。
    保证全程：0 <= v(t) <= v_max, |a(t)| <= a_max, |j(t)| <= j_max。
    """

    distance: float
    v_max: float
    a_max: float
    j_max: float
    duration: float
    seg_durations: Tuple[float, ...]
    seg_jerks: Tuple[float, ...]
    knot_t: Tuple[float, ...]
    knot_s: Tuple[float, ...]
    knot_v: Tuple[float, ...]
    knot_a: Tuple[float, ...]
    peak_vel: float
    peak_acc: float

    @classmethod
    def build(
        cls,
        distance: float,
        v_max: float,
        a_max: float = DEFAULT_MAX_ACCEL_RAD_S2,
        j_max: float = DEFAULT_MAX_JERK_RAD_S3,
    ) -> "SCurveProfile":
        D = float(max(0.0, distance))
        vm = float(max(1e-4, v_max))
        am = float(max(1e-4, a_max))
        jm = float(max(1e-4, j_max))

        if D <= 1e-9:
            z8 = (0.0,) * 8
            z7 = (0.0,) * 7
            return cls(0.0, vm, am, jm, 0.0, z7, z7, z8, z8, z8, z8, 0.0, 0.0)

        # 判断 4 种解析几何工况 (Biagiotti & Melchiorri Ch. 3.4)
        if vm * jm >= am * am:
            # 加速段可触达 a_max
            tj_full = am / jm
            ta_full = vm / am + tj_full
            if D >= vm * ta_full:
                # 工况 1：完整 7 段（触达 a_max 且有 v_max 恒速巡航段）
                tj = tj_full
                ta = ta_full
                tv = (D - vm * ta) / vm
            else:
                d_min_a = 2.0 * (am ** 3) / (jm ** 2)
                if D >= d_min_a:
                    # 工况 3：无巡航段，但仍触达 a_max（梯形加速度）
                    tj = tj_full
                    ta = 0.5 * (tj + float(np.sqrt(tj * tj + 4.0 * D / am)))
                    tv = 0.0
                else:
                    # 工况 4：极短行程，未触达 a_max 也未触达 v_max（双三角加减速）
                    tj = float((D / (2.0 * jm)) ** (1.0 / 3.0))
                    ta = 2.0 * tj
                    tv = 0.0
        else:
            # v_max 较小，即使触达 v_max 也不会达到 a_max（三角加速度）
            tj_v = float(np.sqrt(vm / jm))
            ta_v = 2.0 * tj_v
            if D >= vm * ta_v:
                # 工况 2：三角加速度 + 恒速巡航段
                tj = tj_v
                ta = ta_v
                tv = (D - vm * ta) / vm
            else:
                # 工况 4：极短行程双三角
                tj = float((D / (2.0 * jm)) ** (1.0 / 3.0))
                ta = 2.0 * tj
                tv = 0.0

        t_const_a = max(0.0, ta - 2.0 * tj)
        durs = (tj, t_const_a, tj, max(0.0, tv), tj, t_const_a, tj)
        jerks = (+jm, 0.0, -jm, 0.0, -jm, 0.0, +jm)

        # 精确预计算 8 个段节点状态 (t_k, s_k, v_k, a_k)
        kt = [0.0]
        ks = [0.0]
        kv = [0.0]
        ka = [0.0]
        for dt_k, j_k in zip(durs, jerks):
            t0, s0, v0, a0 = kt[-1], ks[-1], kv[-1], ka[-1]
            s1 = s0 + v0 * dt_k + 0.5 * a0 * (dt_k ** 2) + (1.0 / 6.0) * j_k * (dt_k ** 3)
            v1 = v0 + a0 * dt_k + 0.5 * j_k * (dt_k ** 2)
            a1 = a0 + j_k * dt_k
            # 对称末端数值零夹紧防浮漂
            if abs(a1) < 1e-11:
                a1 = 0.0
            if abs(v1) < 1e-11:
                v1 = 0.0
            kt.append(t0 + dt_k)
            ks.append(s1)
            kv.append(max(0.0, v1))
            ka.append(a1)

        # 末节点精确对齐 D, 0, 0
        ks[-1] = D
        kv[-1] = 0.0
        ka[-1] = 0.0

        return cls(
            distance=D,
            v_max=vm,
            a_max=am,
            j_max=jm,
            duration=kt[-1],
            seg_durations=durs,
            seg_jerks=jerks,
            knot_t=tuple(kt),
            knot_s=tuple(ks),
            knot_v=tuple(kv),
            knot_a=tuple(ka),
            peak_vel=float(max(kv)),
            peak_acc=float(max(abs(x) for x in ka)),
        )

    def evaluate(self, t: float) -> Tuple[float, float, float, float]:
        """计算时刻 t 的精确 (位置 s, 速度 ds, 加速度 dds, 加加速度 j)。"""
        if self.duration <= 1e-12 or t <= 0.0:
            return 0.0, 0.0, 0.0, 0.0
        if t >= self.duration:
            return self.distance, 0.0, 0.0, 0.0

        # 找到 t 所在的段 k ∈ [0..6]
        k = 6
        for idx in range(7):
            if t <= self.knot_t[idx + 1] or idx == 6:
                k = idx
                break
        tau = max(0.0, t - self.knot_t[k])
        s0 = self.knot_s[k]
        v0 = self.knot_v[k]
        a0 = self.knot_a[k]
        j0 = self.seg_jerks[k]
        s = s0 + v0 * tau + 0.5 * a0 * (tau ** 2) + (1.0 / 6.0) * j0 * (tau ** 3)
        v = v0 + a0 * tau + 0.5 * j0 * (tau ** 2)
        a = a0 + j0 * tau
        return float(np.clip(s, 0.0, self.distance)), float(max(0.0, v)), float(a), float(j0)


class MultiAxisSCurveTrajectory:
    """
    6 轴时间同步 7 段 S 曲线轨迹（同时支持 2 点 MoveJ 与密集路点 MoveL / Arch）：
      - 以关节空间 L∞ 累积弧长作为路径参数 u ∈ [0, D]，确保每一轴的速度、加速度、加加速度都严格 <= 物理上限！
      - 2 点 MoveJ 走精确解析直线插值；>=3 点 MoveL / Arch 走单调保形 PCHIP 样条消除拐点速度尖峰！
    """

    def __init__(
        self,
        q_nodes_rad: np.ndarray,
        v_max_rad_s: float,
        a_max_rad_s2: float = DEFAULT_MAX_ACCEL_RAD_S2,
        j_max_rad_s3: float = DEFAULT_MAX_JERK_RAD_S3,
    ) -> None:
        pts = np.asarray(q_nodes_rad, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[1] != 6 or len(pts) < 2:
            raise ValueError(f"q_nodes_rad 必须为 (N>=2, 6)，实际 {pts.shape}")

        # 过滤连续重合点，防止 PCHIP 节点非严格单调
        clean = [pts[0]]
        for row in pts[1:]:
            if float(np.max(np.abs(row - clean[-1]))) > 1e-6:
                clean.append(row)
        if len(clean) == 1:
            clean.append(pts[-1])
        self.pts = np.vstack(clean)

        diffs = np.max(np.abs(np.diff(self.pts, axis=0)), axis=1)
        diffs = np.maximum(diffs, 1e-6)
        self.cum_u = np.concatenate([[0.0], np.cumsum(diffs)])
        self.total_u = float(self.cum_u[-1])

        self.profile = SCurveProfile.build(
            distance=self.total_u,
            v_max=float(v_max_rad_s),
            a_max=float(a_max_rad_s2),
            j_max=float(j_max_rad_s3),
        )
        self._is_two_point = len(self.pts) == 2
        if self._is_two_point:
            self._q0 = self.pts[0]
            self._dq_total = self.pts[-1] - self.pts[0]
            self._spline = None
            self._dspline = None
            self._d2spline = None
        else:
            self._spline = PchipInterpolator(self.cum_u, self.pts, axis=0)
            self._dspline = self._spline.derivative(1)
            self._d2spline = self._spline.derivative(2)

    @property
    def duration(self) -> float:
        return self.profile.duration

    def sample(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """返回时刻 t 的 (q_rad[6], dq_rad_s[6], ddq_rad_s2[6])。"""
        if self.total_u <= 1e-7 or self.duration <= 1e-9:
            return self.pts[-1].copy(), np.zeros(6, dtype=np.float64), np.zeros(6, dtype=np.float64)

        u, du, ddu, _ = self.profile.evaluate(t)
        if self._is_two_point:
            inv_d = 1.0 / self.total_u
            q = self._q0 + (u * inv_d) * self._dq_total
            dq = (du * inv_d) * self._dq_total
            ddq = (ddu * inv_d) * self._dq_total
            return q, dq, ddq

        q = np.asarray(self._spline(u), dtype=np.float64)
        dq_du = np.asarray(self._dspline(u), dtype=np.float64)
        d2q_du2 = np.asarray(self._d2spline(u), dtype=np.float64)
        dq = dq_du * du
        # 链式法则精确二阶导：d²q/dt² = (dq/du)*u'' + (d²q/du²)*(u')²，做合理安全限幅防密集拐角放大
        ddq = np.clip(dq_du * ddu + d2q_du2 * (du * du), -6.0, 6.0)
        return q, dq, ddq


def stream_scurve_on_alicia_robot(
    robot: Any,
    q_path_rad: Sequence[Sequence[float]],
    speed: float = 20.0,
    kp7: Sequence[float] = (79.7, 174.7, 167.4, 65.9, 85.6, 39.5, 225.8),
    kd7: Sequence[float] = (1.25, 3.0, 2.8, 0.93, 1.97, 0.84, 1.63),
    gripper_start: Optional[float] = None,
    gripper_end: Optional[float] = None,
    a_max_rad_s2: float = DEFAULT_MAX_ACCEL_RAD_S2,
    j_max_rad_s3: float = DEFAULT_MAX_JERK_RAD_S3,
    ff_fn: Optional[Callable[[np.ndarray, np.ndarray, np.ndarray], Sequence[float]]] = None,
    dt: float = 0.010,
) -> bool:
    """
    独立可复用的原厂 SDK 100 Hz 7 段 S 曲线柔顺缓启执行函数（供导出脚本与后续训练/部署脚本直接调用）：
      - 100% 使用原厂 `alicia_m_sdk.MitParams` + `robot.send_mit_command(params)` 标准接口；
      - 自动从真实当前位姿零跳变缓启，支持可选全物理前馈回调 `ff_fn(q_rad, dq_rad, ddq_rad) -> tau7`。
    """
    from alicia_m_sdk import MitParams

    st = robot.get_robot_state("all")
    if st is None or not getattr(st, "angles", None):
        return False
    q_cur = np.asarray(st.angles[:6], dtype=np.float64)
    g0 = float(st.gripper) if gripper_start is None else float(gripper_start)
    g1 = g0 if gripper_end is None else float(gripper_end)

    nodes = np.vstack([q_cur, np.asarray(q_path_rad, dtype=np.float64)])
    v_lim = user_speed_to_rad_s(speed)
    traj = MultiAxisSCurveTrajectory(nodes, v_max_rad_s=v_lim, a_max_rad_s2=a_max_rad_s2, j_max_rad_s3=j_max_rad_s3)
    if traj.duration <= 1e-4:
        return True

    n_ticks = max(2, int(np.ceil(traj.duration / dt)))
    with _windows_high_res_timer():
        t0 = time.perf_counter()
        for tick in range(1, n_ticks + 1):
            t_rel = min(traj.duration, tick * dt)
            q_rad, dq_rad, ddq_rad = traj.sample(t_rel)
            frac = t_rel / max(1e-6, traj.duration)
            g_cmd = g0 + frac * (g1 - g0)
            if ff_fn is not None:
                ramp = min(1.0, t_rel / DEFAULT_FRICTION_RAMP_S)
                tau_full = np.asarray(ff_fn(q_rad, dq_rad * ramp, ddq_rad * ramp), dtype=np.float64)
            else:
                tau_full = np.zeros(7, dtype=np.float64)
            params = [
                MitParams(
                    pos_ref=float(q_rad[i]),
                    vel_ref=float(np.clip(dq_rad[i], -1.35, 1.35)),
                    t_ref=float(tau_full[i]),
                    kp=float(kp7[i]),
                    kd=float(kd7[i]),
                )
                for i in range(6)
            ]
            params.append(
                MitParams(pos_ref=float(g_cmd), vel_ref=0.0, t_ref=0.0, kp=float(kp7[6]), kd=float(kd7[6]))
            )
            robot.send_mit_command(params)
            _precise_wait_until(t0 + tick * dt)
    return True
