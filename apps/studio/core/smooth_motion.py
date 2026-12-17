"""
smooth_motion.py — Alicia-M 7 段 S 曲线柔顺缓启引擎（核心数值引擎已下沉至 Layer 1 `robot_core.motion`）

- 数值曲线 `SCurveProfile` / `MultiAxisSCurveTrajectory` / `user_speed_to_rad_s` 统一复用 `robot_core.motion`；
- 本模块保留面向 Alicia-M 原厂 SDK 的 `stream_scurve_on_alicia_robot(...)` 实时流控执行器，100% 向后兼容。
"""

from __future__ import annotations

import ctypes
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Callable, Optional, Sequence

import numpy as np

_CORE_DIR = str(Path(__file__).resolve().parents[3] / "packages" / "robot_core")
if _CORE_DIR not in sys.path:
    sys.path.insert(0, _CORE_DIR)

from robot_core.motion import (  # noqa: E402, F401
    DEFAULT_FRICTION_RAMP_S,
    DEFAULT_MAX_ACCEL_RAD_S2,
    DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory,
    SCurveProfile,
    user_speed_to_rad_s,
)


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
    """独立可复用的原厂 SDK 100 Hz 7 段 S 曲线柔顺缓启执行函数（100% 标准 MitParams 接口）。"""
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
