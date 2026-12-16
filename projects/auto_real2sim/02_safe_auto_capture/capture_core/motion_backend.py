"""
capture_core/motion_backend.py — 与上位机 UI 完全解耦的薄运动后端适配器

架构边界（遵循用户要求与 M2 复审 §4）：
    1. `auto_real2sim` 的相机抽象、标定、3D 建模与自动标注与 `apps/studio` 完全独立；
    2. 仅在「关节空间运动规划与执行」这一单一边界上，复用已经过真机验证稳定的上位机
       运动控制底座：
       - `StudioSCurveDryRunBackend`（离线预演默认使用）：仅导入纯数学模块
         `studio.core.smooth_motion` (`MultiAxisSCurveTrajectory` + `user_speed_to_rad_s`)，
         零 Qt、零串口依赖，确保离线预演采样轨迹、速度/加速度/加加速度约束与上位机真机
         100 Hz 7 段 S 曲线流控完全同型；
       - `StudioRealRobotMotionAdapter`（未来真机执行槽）：仅封装
         `studio.drivers.real_robot_worker.RealRobotController`（`stream_joint_path` +
         `disconnect(park_first=True)`，零 Qt/UI 依赖），默认硬锁定 `allow_real_robot=False`，
         必须待真机准入单独评审通过后才允许解锁。
"""

from __future__ import annotations

import abc
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from studio.core.smooth_motion import (
    DEFAULT_MAX_ACCEL_RAD_S2,
    DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory,
    user_speed_to_rad_s,
)

# 离线离散预检强制上限，防止外部配置把采样步长改得过大而漏掉中间碰撞
HARD_MAX_SAMPLING_STEP_DEG = 2.0


@dataclass
class SegmentMotionPlan:
    """单段关节过渡的完整运动规划与自适应采样信息（轨迹与上位机 100 Hz 7 段 S 曲线同型）。"""

    from_id: str
    to_id: str
    q_start_deg: List[float]
    q_end_deg: List[float]
    max_joint_span_deg: float
    max_single_step_deg: float
    command_waypoints_deg: List[List[float]]       # 满足 <= max_single_step_deg 的显式子命令序列
    sample_points_rad: List[np.ndarray]            # 沿 S 曲线自适应密集采样的校验关节序列 (rad)
    sampling_step_deg: float                       # 离线采样允许步长上限 (deg, <= 2.0°)
    max_actual_sample_step_deg: float              # 包含起终点在内的实际最大相邻关节步长 (deg)
    interpolation_model: str
    duration_s: float
    speed_param: float                             # 上位机速度控制参数 (无量纲, 经 user_speed_to_rad_s 映射)
    v_max_rad_s: float                             # 映射后的最大关节角速度 (rad/s)
    v_max_deg_s: float                             # 映射后的最大关节角速度 (deg/s)
    a_max_rad_s2: float
    j_max_rad_s3: float

    def to_spec_dict(self) -> Dict[str, Any]:
        return {
            "from_id": self.from_id,
            "to_id": self.to_id,
            "q_start_deg": [round(float(x), 3) for x in self.q_start_deg],
            "q_end_deg": [round(float(x), 3) for x in self.q_end_deg],
            "max_joint_span_deg": round(float(self.max_joint_span_deg), 3),
            "max_single_step_deg": round(float(self.max_single_step_deg), 3),
            "command_waypoints_count": len(self.command_waypoints_deg),
            "command_waypoints_deg": [
                [round(float(v), 3) for v in wp] for wp in self.command_waypoints_deg
            ],
            "sampling_step_deg": round(float(self.sampling_step_deg), 3),
            "max_actual_sample_step_deg": round(float(self.max_actual_sample_step_deg), 4),
            "samples_planned": len(self.sample_points_rad),
            "interpolation_model": self.interpolation_model,
            "duration_s": round(float(self.duration_s), 3),
            "speed_param": round(float(self.speed_param), 2),
            "v_max_rad_s": round(float(self.v_max_rad_s), 4),
            "v_max_deg_s": round(float(self.v_max_deg_s), 2),
            "a_max_rad_s2": round(float(self.a_max_rad_s2), 4),
            "j_max_rad_s3": round(float(self.j_max_rad_s3), 4),
        }


class BaseMotionBackend(abc.ABC):
    """M2 巡拍运动后端抽象基类（实现运动控制复用与上层业务解耦）。"""

    BACKEND_NAME: str = "base"

    @abc.abstractmethod
    def plan_segment(
        self,
        from_id: str,
        to_id: str,
        q_start_deg: Sequence[float],
        q_end_deg: Sequence[float],
        *,
        speed: float,
        max_single_step_deg: float,
        sampling_step_deg: float = 2.0,
    ) -> SegmentMotionPlan:
        """规划单段关节过渡，返回命令序列、密集校验点与动力学约束参数。"""

    @abc.abstractmethod
    def execute_segment(self, plan: SegmentMotionPlan) -> bool:
        """执行单段过渡（离线 dry-run 后端严禁下发真机）。"""


class StudioSCurveDryRunBackend(BaseMotionBackend):
    """
    复用上位机 `studio.core.smooth_motion.MultiAxisSCurveTrajectory` 的纯离线运动规划后端。
    与 `RealRobotController._execute_stream_path` 采用完全相同的 7 段 S 曲线加加速度受限轨迹，
    零 Qt / 零串口依赖。
    """

    BACKEND_NAME = "studio_scurve_dry_run"

    def __init__(
        self,
        *,
        a_max_rad_s2: float = DEFAULT_MAX_ACCEL_RAD_S2,
        j_max_rad_s3: float = DEFAULT_MAX_JERK_RAD_S3,
    ) -> None:
        self.a_max_rad_s2 = float(a_max_rad_s2)
        self.j_max_rad_s3 = float(j_max_rad_s3)

    def get_interpolation_metadata(self, speed: float, max_single_step_deg: float, sampling_step_deg: float) -> Dict[str, Any]:
        eff_step = min(float(sampling_step_deg), HARD_MAX_SAMPLING_STEP_DEG)
        v_max = user_speed_to_rad_s(float(speed), min_rad_s=0.12, max_rad_s=1.25)
        return {
            "backend_name": self.BACKEND_NAME,
            "controller_source": "studio.core.smooth_motion.MultiAxisSCurveTrajectory",
            "interpolation_model": "studio_7seg_scurve_adaptive_offline",
            "controller_tick_hz": 100,
            "offline_sampling_policy": "adaptive_joint_step_bisection",
            "speed_param": round(float(speed), 2),
            "v_max_rad_s": round(float(v_max), 4),
            "v_max_deg_s": round(float(math.degrees(v_max)), 2),
            "a_max_rad_s2": round(float(self.a_max_rad_s2), 4),
            "j_max_rad_s3": round(float(self.j_max_rad_s3), 4),
            "max_single_step_deg": round(float(max_single_step_deg), 3),
            "effective_sampling_step_deg": round(float(eff_step), 3),
        }

    def plan_segment(
        self,
        from_id: str,
        to_id: str,
        q_start_deg: Sequence[float],
        q_end_deg: Sequence[float],
        *,
        speed: float,
        max_single_step_deg: float,
        sampling_step_deg: float = 2.0,
    ) -> SegmentMotionPlan:
        q0_deg = np.asarray(q_start_deg, dtype=np.float64).ravel()[:6]
        q1_deg = np.asarray(q_end_deg, dtype=np.float64).ravel()[:6]
        span_deg = float(np.max(np.abs(q1_deg - q0_deg)))

        eff_sample_step = min(max(0.25, float(sampling_step_deg)), HARD_MAX_SAMPLING_STEP_DEG)
        step_limit = max(1.0, float(max_single_step_deg))

        # 1. 按 <= max_single_step_deg 显式拆分逻辑命令路点（确保单条子步不越过单步上限）
        n_cmd = max(1, int(math.ceil(span_deg / step_limit)))
        cmd_wps = [
            ((1.0 - k / n_cmd) * q0_deg + (k / n_cmd) * q1_deg).tolist()
            for k in range(1, n_cmd + 1)
        ]

        # 2. 用上位机同源 7 段 S 曲线（基于 [q_start, *command_waypoints]）生成精确时间轨迹
        v_max_rad = user_speed_to_rad_s(float(speed), min_rad_s=0.12, max_rad_s=1.25)
        v_max_deg = math.degrees(v_max_rad)
        pts_rad = np.deg2rad(np.vstack([q0_deg, np.asarray(cmd_wps, dtype=np.float64)]))
        traj = MultiAxisSCurveTrajectory(
            pts_rad,
            v_max_rad_s=v_max_rad,
            a_max_rad_s2=self.a_max_rad_s2,
            j_max_rad_s3=self.j_max_rad_s3,
        )
        duration_s = float(max(0.0, traj.duration))

        # 3. 按实际相邻关节差自适应二分加密，确保包括首尾点在内的每一对相邻采样间隔严格 <= eff_sample_step
        q0_rad = np.deg2rad(q0_deg)
        q1_rad = np.deg2rad(q1_deg)
        if duration_s <= 1e-6:
            sample_points: List[np.ndarray] = [q1_rad.copy()]
            max_actual_step_deg = span_deg
        else:
            n_init = max(
                2,
                int(math.ceil(span_deg / eff_sample_step)),
                int(math.ceil(duration_s / 0.05)),
            )
            t_nodes: List[float] = [(k / n_init) * duration_s for k in range(0, n_init + 1)]
            q_nodes: List[np.ndarray] = [q0_rad.copy()]
            for t_rel in t_nodes[1:-1]:
                q_mid, _, _ = traj.sample(t_rel)
                q_nodes.append(np.asarray(q_mid, dtype=np.float64))
            q_nodes.append(q1_rad.copy())

            # 自适应二分直到每一相邻间隔 max(|Δq_deg|) <= eff_sample_step（保留 1e-4 数值裕度）
            step_target = eff_sample_step - 1e-4
            for _ in range(16):
                new_t: List[float] = [t_nodes[0]]
                new_q: List[np.ndarray] = [q_nodes[0]]
                subdivided = False
                for idx in range(len(t_nodes) - 1):
                    t_a, t_b = t_nodes[idx], t_nodes[idx + 1]
                    q_a, q_b = q_nodes[idx], q_nodes[idx + 1]
                    step_deg = float(np.max(np.abs(np.rad2deg(q_b - q_a))))
                    if step_deg > step_target and (t_b - t_a) > 1e-6:
                        t_mid = 0.5 * (t_a + t_b)
                        q_mid, _, _ = traj.sample(t_mid)
                        new_t.append(t_mid)
                        new_q.append(np.asarray(q_mid, dtype=np.float64))
                        subdivided = True
                    new_t.append(t_b)
                    new_q.append(q_b)
                t_nodes, q_nodes = new_t, new_q
                if not subdivided:
                    break

            sample_points = q_nodes[1:]
            full_seq = np.vstack(q_nodes)
            max_actual_step_deg = float(np.max(np.abs(np.rad2deg(np.diff(full_seq, axis=0)))))

        return SegmentMotionPlan(
            from_id=from_id,
            to_id=to_id,
            q_start_deg=q0_deg.tolist(),
            q_end_deg=q1_deg.tolist(),
            max_joint_span_deg=span_deg,
            max_single_step_deg=step_limit,
            command_waypoints_deg=cmd_wps,
            sample_points_rad=sample_points,
            sampling_step_deg=eff_sample_step,
            max_actual_sample_step_deg=max_actual_step_deg,
            interpolation_model="studio_7seg_scurve_adaptive_offline",
            duration_s=duration_s,
            speed_param=float(speed),
            v_max_rad_s=float(v_max_rad),
            v_max_deg_s=float(v_max_deg),
            a_max_rad_s2=self.a_max_rad_s2,
            j_max_rad_s3=self.j_max_rad_s3,
        )

    def execute_segment(self, plan: SegmentMotionPlan) -> bool:
        raise RuntimeError("StudioSCurveDryRunBackend 仅限离线预演，禁止下发真机运动！")


class StudioRealRobotMotionAdapter(StudioSCurveDryRunBackend):
    """
    复用上位机已验证运动控制底座 (`studio.drivers.real_robot_worker.RealRobotController`) 的受控真机桥接槽。
    设计原则：
      - 零 Qt / 零 UI 导入，仅通过 `stream_joint_path` + `get_telemetry` + `disconnect(park_first=True)` 控臂；
      - 默认 `allow_real_robot=False` 硬锁止，防止在未完成真机准入评审前误触发真机运动！
    """

    BACKEND_NAME = "studio_real_robot_adapter"

    def __init__(
        self,
        *,
        allow_real_robot: bool = False,
        controller: Any = None,
    ) -> None:
        super().__init__()
        self._allow_real_robot = bool(allow_real_robot)
        self._controller = controller

    def execute_segment(self, plan: SegmentMotionPlan) -> bool:
        if not self._allow_real_robot:
            raise RuntimeError(
                "StudioRealRobotMotionAdapter 处于真机准入锁定状态 (allow_real_robot=False)；"
                "必须先完成 M2 离线与真机准入评审后方可解锁执行。"
            )
        if self._controller is None or not getattr(self._controller, "is_connected", False):
            raise RuntimeError("未接入已连接的 studio RealRobotController 实例")

        import threading

        done_evt = threading.Event()
        result_box = {"ok": False}

        def _on_done(ok: bool) -> None:
            result_box["ok"] = bool(ok)
            done_evt.set()

        self._controller.stream_joint_path(
            plan.command_waypoints_deg,
            speed=plan.speed_param,
            on_done=_on_done,
        )
        timeout_s = max(10.0, plan.duration_s * 3.0 + 5.0)
        if not done_evt.wait(timeout=timeout_s):
            self._controller.cancel_motion()
            raise TimeoutError(f"上位机运动段 {plan.from_id} -> {plan.to_id} 执行超时 ({timeout_s:.1f}s)")
        return result_box["ok"]
