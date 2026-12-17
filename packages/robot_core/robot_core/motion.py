"""
robot_core.motion — 跨平台 / 任意自由度 7 段限加加速度 S 曲线柔顺缓启引擎（纯数值，零 UI / 零硬件 SDK 依赖）

特性：
    - 完整解析求解 Biagiotti & Melchiorri 7 段 S 曲线全部 4 种几何工况，严格保证
      |v(t)| <= v_max、|a(t)| <= a_max、|j(t)| <= j_max；
    - 支持任意 N 自由度（6-DOF Alicia-M / 7-DOF Franka / 其它机械臂）时间同步轨迹；
    - 2 点 MoveJ 走解析直线，>=3 点 MoveL/Arch 走单调保形三次 Hermite 样条 (PCHIP) 消除折角尖峰。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

import numpy as np
from scipy.interpolate import PchipInterpolator


DEFAULT_MAX_ACCEL_RAD_S2 = 1.40
DEFAULT_MAX_JERK_RAD_S3 = 4.50
DEFAULT_FRICTION_RAMP_S = 0.18


def user_speed_to_rad_s(speed: float, min_rad_s: float = 0.12, max_rad_s: float = 1.25) -> float:
    """将通用无量纲速度值映射为关节峰值角速度 (rad/s)。"""
    return float(np.clip(float(speed) / 40.0, min_rad_s, max_rad_s))


@dataclass
class SCurveProfile:
    """一维对称 7 段限加加速度 S 曲线：从 (s=0, v=0, a=0) 平滑运动至 (s=D, v=0, a=0)。"""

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

        if vm * jm >= am * am:
            tj_full = am / jm
            ta_full = vm / am + tj_full
            if D >= vm * ta_full:
                tj = tj_full
                ta = ta_full
                tv = (D - vm * ta) / vm
            else:
                d_min_a = 2.0 * (am ** 3) / (jm ** 2)
                if D >= d_min_a:
                    tj = tj_full
                    ta = 0.5 * (tj + float(np.sqrt(tj * tj + 4.0 * D / am)))
                    tv = 0.0
                else:
                    tj = float((D / (2.0 * jm)) ** (1.0 / 3.0))
                    ta = 2.0 * tj
                    tv = 0.0
        else:
            tj_v = float(np.sqrt(vm / jm))
            ta_v = 2.0 * tj_v
            if D >= vm * ta_v:
                tj = tj_v
                ta = ta_v
                tv = (D - vm * ta) / vm
            else:
                tj = float((D / (2.0 * jm)) ** (1.0 / 3.0))
                ta = 2.0 * tj
                tv = 0.0

        t_const_a = max(0.0, ta - 2.0 * tj)
        durs = (tj, t_const_a, tj, max(0.0, tv), tj, t_const_a, tj)
        jerks = (+jm, 0.0, -jm, 0.0, -jm, 0.0, +jm)

        kt, ks, kv, ka = [0.0], [0.0], [0.0], [0.0]
        for dt_k, j_k in zip(durs, jerks):
            t0, s0, v0, a0 = kt[-1], ks[-1], kv[-1], ka[-1]
            s1 = s0 + v0 * dt_k + 0.5 * a0 * (dt_k ** 2) + (1.0 / 6.0) * j_k * (dt_k ** 3)
            v1 = v0 + a0 * dt_k + 0.5 * j_k * (dt_k ** 2)
            a1 = a0 + j_k * dt_k
            if abs(a1) < 1e-11:
                a1 = 0.0
            if abs(v1) < 1e-11:
                v1 = 0.0
            kt.append(t0 + dt_k)
            ks.append(s1)
            kv.append(max(0.0, v1))
            ka.append(a1)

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

        k = 6
        for idx in range(7):
            if t <= self.knot_t[idx + 1] or idx == 6:
                k = idx
                break
        tau = max(0.0, t - self.knot_t[k])
        s0, v0, a0, j0 = self.knot_s[k], self.knot_v[k], self.knot_a[k], self.seg_jerks[k]
        s = s0 + v0 * tau + 0.5 * a0 * (tau ** 2) + (1.0 / 6.0) * j0 * (tau ** 3)
        v = v0 + a0 * tau + 0.5 * j0 * (tau ** 2)
        a = a0 + j0 * tau
        return float(np.clip(s, 0.0, self.distance)), float(max(0.0, v)), float(a), float(j0)


class MultiAxisSCurveTrajectory:
    """任意 N 自由度时间同步 7 段 S 曲线轨迹（2 点走直线，>=3 点走单调保形 PCHIP 样条）。"""

    def __init__(
        self,
        q_nodes_rad: np.ndarray,
        v_max_rad_s: float,
        a_max_rad_s2: float = DEFAULT_MAX_ACCEL_RAD_S2,
        j_max_rad_s3: float = DEFAULT_MAX_JERK_RAD_S3,
    ) -> None:
        pts = np.asarray(q_nodes_rad, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[1] < 1 or len(pts) < 2:
            raise ValueError(f"q_nodes_rad 必须为 (N>=2, DOF>=1)，实际 {pts.shape}")

        clean = [pts[0]]
        for row in pts[1:]:
            if float(np.max(np.abs(row - clean[-1]))) > 1e-6:
                clean.append(row)
        if len(clean) == 1:
            clean.append(pts[-1])
        self.pts = np.vstack(clean)
        self.dof = int(self.pts.shape[1])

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
        """返回时刻 t 的 (q_rad[DOF], dq_rad_s[DOF], ddq_rad_s2[DOF])。"""
        if self.duration <= 1e-9 or self.total_u <= 1e-9:
            z = np.zeros(self.dof, dtype=np.float64)
            return self.pts[-1].copy(), z, z.copy()
        s, ds, dds, _ = self.profile.evaluate(t)
        if self._is_two_point:
            frac = s / self.total_u
            q = self._q0 + frac * self._dq_total
            dq = (ds / self.total_u) * self._dq_total
            ddq = (dds / self.total_u) * self._dq_total
            return q, dq, ddq
        u = float(np.clip(s, 0.0, self.total_u))
        q = np.asarray(self._spline(u), dtype=np.float64)
        dq_du = np.asarray(self._dspline(u), dtype=np.float64)
        d2q_du2 = np.asarray(self._d2spline(u), dtype=np.float64)
        dq = dq_du * ds
        ddq = d2q_du2 * (ds * ds) + dq_du * dds
        return q, dq, ddq
