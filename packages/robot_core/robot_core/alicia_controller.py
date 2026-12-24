"""Alicia-M controller with explicit model factory and optional dynamics provider."""
from __future__ import annotations

import ctypes
import os
import queue
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from robot_core.safety_config import finite_number
from robot_core.safety_guard import ARM_JOINTS, SafetyGuard
from robot_core.motion import (
    DEFAULT_FRICTION_RAMP_S,
    DEFAULT_MAX_ACCEL_RAD_S2,
    DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory,
    user_speed_to_rad_s,
)
from robot_core.alicia_fk import arm_dof_columns, update_fk_fields
from robot_core.command_queue import MOTION_COMMAND_TYPES, DriverCommandQueue, QueuedCommand
from robot_core.force_control import (
    AdaptiveTactileGripperController,
    GripperForceStatus,
    TactileFeatures,
    TactileGraspProfile,
    TactileGraspProfileManager,
)
from robot_core.workspace_transition import (
    FeedbackSample,
    WorkspaceBounds,
    WorkspaceSwitchResult,
    validate_post_switch_feedback,
)


def _coerce_finite_scalar(val: Any) -> Optional[float]:
    """Parse a finite real scalar; reject bool/np.bool_/str/non-finite/non-real."""
    if isinstance(val, (bool, np.bool_)) or not isinstance(val, (int, float, np.integer, np.floating)):
        return None
    try:
        fv = float(val)
    except (TypeError, ValueError, OverflowError):
        return None
    if not np.isfinite(fv):
        return None
    return fv


def _coerce_finite_joints6(seq: Any) -> Optional[List[float]]:
    """Parse a raw 6-DOF joint sequence without clipping; reject bool/non-finite/wrong shape."""
    if not isinstance(seq, (list, tuple, np.ndarray)):
        return None
    if isinstance(seq, np.ndarray):
        if seq.dtype == bool or seq.shape != (6,):
            return None
    elif len(seq) != 6:
        return None
    out: List[float] = []
    for v in seq:
        fv = _coerce_finite_scalar(v)
        if fv is None:
            return None
        out.append(fv)
    return out


def _coerce_finite_path_deg(q_path_deg: Any) -> Optional[List[List[float]]]:
    """Parse a raw N x 6 joint path without clipping; reject bool/non-finite/wrong shape."""
    if not isinstance(q_path_deg, (list, tuple, np.ndarray)):
        return None
    if isinstance(q_path_deg, np.ndarray):
        if q_path_deg.dtype == bool or q_path_deg.ndim != 2 or q_path_deg.shape[1] != 6:
            return None
    out: List[List[float]] = []
    for row in q_path_deg:
        q_row = _coerce_finite_joints6(row)
        if q_row is None:
            return None
        out.append(q_row)
    return out


@contextmanager
def windows_high_res_timer():
    """在 Windows 下临时把系统定时器分辨率提升至 1 ms（消除 15.6 ms sleep 抖动导致 MIT 卡顿）。"""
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


def precise_wait_until(target_perf_counter: float) -> None:
    """亚毫秒高精度定时等待：剩余 > 3ms 时短暂 sleep 让出 CPU，末尾微对齐阶段释放 GIL 避免饿死相机与渲染线程。"""
    while True:
        rem = target_perf_counter - time.perf_counter()
        if rem <= 0.0:
            return
        if rem > 0.003:
            time.sleep(rem - 0.002)
        else:
            while time.perf_counter() < target_perf_counter:
                time.sleep(0)
            return


@dataclass
class RobotTelemetry:
    connected: bool = False
    enabled: bool = True
    control_mode: str = "MIT"
    port: str = "COM9"
    serial_number: str = ""
    hw_version: str = ""
    fw_version: str = ""

    angles_deg: List[float] = field(default_factory=lambda: [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])
    target_angles_deg: List[float] = field(default_factory=lambda: [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])
    velocities_deg_s: List[float] = field(default_factory=lambda: [0.0] * 6)
    torques_nm: List[float] = field(default_factory=lambda: [0.0] * 6)
    kps: List[float] = field(default_factory=lambda: [160.0, 220.0, 200.0, 140.0, 120.0, 100.0, 150.0])
    kds: List[float] = field(default_factory=lambda: [2.2, 2.8, 2.5, 1.8, 1.6, 1.4, 2.0])
    temperatures_c: List[float] = field(default_factory=lambda: [0.0] * 7)
    gripper: float = 1000.0

    tool_pos: List[float] = field(default_factory=lambda: [0.35, 0.0, 0.21])
    tool_rpy_deg: List[float] = field(default_factory=lambda: [0.0, 40.0, 0.0])
    grasp_pos: List[float] = field(default_factory=lambda: [0.33, 0.0, 0.23])
    link6_pos: List[float] = field(default_factory=lambda: [0.30, 0.0, 0.30])
    link6_xmat: List[float] = field(default_factory=lambda: [1, 0, 0, 0, 1, 0, 0, 0, 1])

    traj_busy: bool = False
    gravity_comp_enabled: bool = True
    gravity_comp_scale: float = 0.65
    friction_ff_enabled: bool = True
    inertia_ff_enabled: bool = True
    dynamics_calibrated: bool = False
    dynamics_profile_id: str = ""
    gripper_force_state: str = "IDLE"
    gripper_force_mn: float = 0.0
    gripper_target_force_mn: float = 0.0
    gripper_force_msg: str = "压触力控待机"
    poll_hz: float = 0.0
    timestamp: float = 0.0
    status_msg: str = "真机未连接"


class RealRobotController:
    """Alicia-M V4.1 真机独立后台控制器（双通道丝滑控制 + 目标角锁存防下坠 + 有界优先级队列）。"""

    supports_action_id: bool = True
    stops_force_in_gripper_target: bool = True

    def __init__(self, safety: SafetyGuard, queue_maxsize: int = 64, *,
                 scene_factory: Callable[[], Tuple[Any, Any]], dynamics_manager: Any = None,
                 wall_clock: Optional[Callable[[], float]] = None,
                 mono_clock: Optional[Callable[[], float]] = None) -> None:
        if not callable(scene_factory):
            raise TypeError("scene_factory must supply (model, data)")
        self.safety = safety
        self._scene_factory = scene_factory
        self._scene_lock = threading.Lock()
        self._lock = threading.Lock()
        # Only final command admission + one SDK call. No planning or completion callbacks.
        self._send_gate = threading.Lock()
        self._ws_switch_lock = threading.Lock()
        self._ws_switch_cond = threading.Condition(self._ws_switch_lock)
        self._ws_switch_active: bool = False
        self._ws_switch_owner_tid: Optional[int] = None
        self._motion_exec_idle_evt = threading.Event()
        self._motion_exec_idle_evt.set()
        self._wall_clock: Callable[[], float] = wall_clock if callable(wall_clock) else time.time
        self._mono_clock: Callable[[], float] = mono_clock if callable(mono_clock) else time.perf_counter
        self._cmd_queue = DriverCommandQueue(maxsize=queue_maxsize)
        self._cmd_q = self._cmd_queue
        self._stop_evt = threading.Event()
        self._cancel_traj_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._workspace_state: str = "DISCONNECTED"
        self._workspace_fault: str = ""
        self._workspace_fault_latched: bool = False
        self._online_workspace_fault: bool = False
        self._last_workspace_result: Optional[WorkspaceSwitchResult] = None
        self._last_feedback: Optional[FeedbackSample] = None
        self._feedback_seq: int = 0
        self._latest_valid_dev_ts: Optional[float] = None
        self._post_switch_pre_dev_ts: Optional[float] = None
        self._post_switch_confirmed_dev_ts: Optional[float] = None
        self._post_switch_feedback_max_age_s: float = 0.25
        self._fast_read_tls = threading.local()
        self._firmware_move_in_flight: bool = False
        self._pending_sync_events: List[threading.Event] = []

        self._robot: Any = None
        self._fk_model: Any = None
        self._fk_data: Any = None
        self._arm_dof_cols: List[int] = []

        self._kp7: List[float] = list(safety.mit_kp_per_joint_default)
        self._kd7: List[float] = list(safety.mit_kd_per_joint_default)
        self._speed: float = float(safety.real_default_speed)
        self._gripper_speed: float = 120.0
        self._active_speed_band: str = ""
        self._auto_schedule_mit: bool = True
        self._gravity_comp: bool = True
        self._friction_ff_enabled: bool = True
        self._inertia_ff_enabled: bool = True
        self._soft_start_a_max: float = DEFAULT_MAX_ACCEL_RAD_S2
        self._soft_start_j_max: float = DEFAULT_MAX_JERK_RAD_S3
        self._gravity_scale: float = float(safety.mit_gravity_comp_scale)
        self._dynamics_profile: Any = None
        self._dyn_mgr = dynamics_manager
        if dynamics_manager is not None:
            prof0 = dynamics_manager.get_active()
            if prof0 is not None and prof0.calibrated:
                self._dynamics_profile = prof0

        # 启动即按默认速度自动查表加载对应速度段 MIT 参数
        bkey0, kp0, kd0, gs0, _, _ = safety.lookup_mit_gains_for_speed(self._speed)
        self._active_speed_band = bkey0
        self._kp7 = list(kp0)
        self._kd7 = list(kd0)
        self._gravity_scale = float(
            self._dynamics_profile.ff_gravity_ratio
            if (self._dynamics_profile is not None and self._dynamics_profile.calibrated and gs0 < 0.80)
            else gs0
        )
        # 锁存的期望目标关节角（解决调夹爪时用已下垂的实际角覆盖目标导致 -Z 棘轮下坠！）
        self._latched_target_deg: Optional[List[float]] = None

        # V5.3 50 Hz 连续自适应压触力控器（真机空闲保持与 MoveL/Arch 搬运中同步保力防滑）
        self._tactile_source: Optional[Callable[[], TactileFeatures]] = None
        self._force_ctrl = AdaptiveTactileGripperController(TactileGraspProfileManager().profile)
        self._force_on_done: Optional[Callable[[GripperForceStatus], None]] = None
        self._active_force_cmd: Optional[QueuedCommand] = None
        self._active_release_cmd: Optional[QueuedCommand] = None
        self._force_stop_gen: int = 0
        self._session_id: int = 0
        self._shutdown_incomplete: bool = False
        self._last_park_executed: bool = False
        self._last_park_confirmed: bool = False
        self._last_disconnect_errors: List[str] = []
        self._last_disconnect_info: Dict[str, Any] = {}
        self._last_force_tick_t: float = 0.0
        # Alicia-M FW108 实测特性：M7 夹爪存在 ~10 units 帧间变化死区，
        # 仅当累计变化 |g_cmd - _m7_last_sent_g| >= 12.0 时下发新目标，保证每步 100% 稳定触发不失步！
        self._m7_last_sent_g: Optional[float] = None
        self._m7_min_step_u: float = 12.0

        self._telemetry = RobotTelemetry(
            kps=list(self._kp7),
            kds=list(self._kd7),
            gravity_comp_enabled=self._gravity_comp,
            gravity_comp_scale=self._gravity_scale,
            friction_ff_enabled=self._friction_ff_enabled,
            inertia_ff_enabled=self._inertia_ff_enabled,
            dynamics_calibrated=bool(self._dynamics_profile is not None and self._dynamics_profile.calibrated),
            dynamics_profile_id=str(self._dynamics_profile.profile_id) if self._dynamics_profile is not None else "",
        )
        self._connect_done_evt = threading.Event()
        self._connect_err: Optional[str] = None

    def _ensure_fk(self) -> None:
        with self._scene_lock:
            if self._fk_model is not None:
                return
            model, data = self._scene_factory()
            if model is None or data is None or getattr(data, "model", model) is not model:
                raise ValueError("FK requires matching model and data")
            columns = arm_dof_columns(model)
            if len(set(columns)) != 6 or any(i < 0 or i >= model.nv for i in columns):
                raise ValueError("invalid arm DOF mapping")
            for name in ARM_JOINTS:
                data.joint(name)
            data.site("grasp_center")
            data.body("link6")
            self._arm_dof_cols = columns
            self._fk_data = data
            self._fk_model = model

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._telemetry.connected

    @property
    def robot_api(self) -> Any:
        return self._robot

    def get_latched_target_deg(self) -> List[float]:
        with self._lock:
            if self._latched_target_deg is not None:
                return list(self._latched_target_deg)
            return list(self._telemetry.angles_deg)

    def get_telemetry(self) -> RobotTelemetry:
        with self._lock:
            t = self._telemetry
            return RobotTelemetry(
                connected=t.connected,
                enabled=t.enabled,
                control_mode=t.control_mode,
                port=t.port,
                serial_number=t.serial_number,
                hw_version=t.hw_version,
                fw_version=t.fw_version,
                angles_deg=list(t.angles_deg),
                target_angles_deg=list(t.target_angles_deg),
                velocities_deg_s=list(t.velocities_deg_s),
                torques_nm=list(t.torques_nm),
                kps=list(t.kps),
                kds=list(t.kds),
                temperatures_c=list(t.temperatures_c),
                gripper=t.gripper,
                tool_pos=list(t.tool_pos),
                tool_rpy_deg=list(t.tool_rpy_deg),
                grasp_pos=list(t.grasp_pos),
                link6_pos=list(t.link6_pos),
                link6_xmat=list(t.link6_xmat),
                traj_busy=t.traj_busy,
                gravity_comp_enabled=t.gravity_comp_enabled,
                gravity_comp_scale=t.gravity_comp_scale,
                friction_ff_enabled=t.friction_ff_enabled,
                inertia_ff_enabled=t.inertia_ff_enabled,
                dynamics_calibrated=t.dynamics_calibrated,
                dynamics_profile_id=t.dynamics_profile_id,
                gripper_force_state=t.gripper_force_state,
                gripper_force_mn=t.gripper_force_mn,
                gripper_target_force_mn=t.gripper_target_force_mn,
                gripper_force_msg=t.gripper_force_msg,
                poll_hz=t.poll_hz,
                timestamp=t.timestamp,
                status_msg=t.status_msg,
            )

    # ------------------------------------------------------------------
    # V5.3 连续自适应压触力控接口（供上位机、AliciaControlPack 与标定脚本共用）
    # ------------------------------------------------------------------
    def attach_tactile_source(self, source_fn: Optional[Callable[[], TactileFeatures]]) -> None:
        """注入实时压触特征读取回调（线程安全），供 50 Hz 闭环力控与搬运防滑实时读取。"""
        with self._lock:
            self._tactile_source = source_fn

    def reload_tactile_profile(self, profile: Optional[TactileGraspProfile] = None) -> TactileGraspProfile:
        """热重载压触自适应力控标定表（hardware/calibration/tactile_grasp_profile.yaml）。"""
        prof = profile if profile is not None else TactileGraspProfileManager().load()
        with self._lock:
            self._force_ctrl.profile = prof
        return prof

    def get_gripper_force_status(self) -> GripperForceStatus:
        with self._lock:
            return self._force_ctrl.get_status()

    @property
    def last_reject_reason(self) -> Optional[str]:
        return self._cmd_queue.last_reject_reason

    def can_accept_command(self) -> bool:
        return self._cmd_queue.can_accept_normal()

    @property
    def workspace_gen(self) -> int:
        return self._cmd_queue.workspace_gen

    @property
    def workspace_state(self) -> str:
        with self._lock:
            return self._workspace_state

    @property
    def workspace_fault(self) -> str:
        with self._lock:
            return self._workspace_fault

    @property
    def last_workspace_result(self) -> Optional[WorkspaceSwitchResult]:
        with self._lock:
            return self._last_workspace_result

    @property
    def active_workspace_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return self.safety.get_workspace_snapshot()

    def _wake_pending_sync_events(self) -> None:
        with self._lock:
            events = list(self._pending_sync_events)
            self._pending_sync_events.clear()
        for evt in events:
            evt.set()

    def get_command_trace(self) -> List[Dict[str, Any]]:
        return self._cmd_queue.get_trace()

    @property
    def shutdown_incomplete(self) -> bool:
        with self._lock:
            thr = self._thread
            return bool(self._shutdown_incomplete or (thr is not None and thr.is_alive() and self._stop_evt.is_set()))

    @property
    def last_disconnect_info(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self._last_disconnect_info)

    def _settle_active_force_cmd(
        self,
        status: GripperForceStatus,
        *,
        succeeded: bool,
        reason: str = "",
    ) -> None:
        with self._lock:
            cmd = self._active_force_cmd
            self._active_force_cmd = None
            self._force_on_done = None
        if cmd is not None:
            self._cmd_queue.complete_command(cmd, status, succeeded=succeeded, reason=reason)

    def _settle_active_release_cmd(self, ok: bool, *, reason: str = "") -> None:
        with self._lock:
            cmd = self._active_release_cmd
            self._active_release_cmd = None
        if cmd is not None:
            self._cmd_queue.complete_command(cmd, bool(ok), succeeded=bool(ok), reason=reason)

    def _takeover_gripper_control(
        self,
        cmd: Optional[QueuedCommand],
        *,
        reason: str,
        force_msg: str,
        stop_force_ctrl: bool = True,
    ) -> bool:
        """
        统一夹爪控制权接管：
          1. 锁外唯一结算旧活跃自适应抓取与自动释放命令（允许回调重入 cancel_motion/estop）。
          2. 停止底层力控状态机并同步遥测，确保旧动作不能继续推进覆盖新目标。
          3. 复查当前命令是否在外部回调或并发取消期间已失效；若已失效返回 False，调用方不得发帧。
        """
        if self._is_motion_aborted(cmd):
            return False
        self._settle_active_force_cmd(
            GripperForceStatus(state="SAFETY_STOP", message=force_msg),
            succeeded=False,
            reason=reason,
        )
        self._settle_active_release_cmd(False, reason=reason)
        if stop_force_ctrl and self._force_ctrl.is_active:
            self._force_ctrl.stop()
            self._sync_force_telemetry(self._force_ctrl.get_status())
        return not self._is_motion_aborted(cmd)

    def start_adaptive_grasp(
        self,
        on_done: Optional[Callable[[GripperForceStatus], None]] = None,
        *,
        action_id: Optional[str] = None,
        workspace_gen: Optional[int] = None,
    ) -> bool:
        """启动全自动连续自适应压触抓取（返回是否被队列受理）。"""
        ok, _ = self._cmd_queue.enqueue_normal(
            "adaptive_grasp_start",
            {},
            on_done=on_done,
            cancel_value=GripperForceStatus(state="SAFETY_STOP", message="自适应抓取未执行或已取消"),
            action_id=action_id,
            expected_workspace_gen=workspace_gen,
        )
        return ok

    def release_adaptive_grasp(
        self,
        g_open: float = 950.0,
        on_done: Optional[Callable[[bool], None]] = None,
        *,
        action_id: Optional[str] = None,
        workspace_gen: Optional[int] = None,
    ) -> bool:
        """平稳松开物体并退出压触恒力保持（返回是否被队列受理；可选 on_done 关联本次释放完成）。"""
        g_open_f = _coerce_finite_scalar(g_open)
        if g_open_f is None:
            return False
        ok, _ = self._cmd_queue.enqueue_normal(
            "adaptive_grasp_release",
            {"g_open": float(np.clip(g_open_f, 0.0, 1000.0))},
            on_done=on_done,
            cancel_value=False,
            action_id=action_id,
            expected_workspace_gen=workspace_gen,
        )
        return ok

    def stop_adaptive_grasp(self) -> bool:
        """立即退出压触恒力闭环（先推进停止代际并清退队列中尚未消费的旧抓取/释放，再结算活跃项）。"""
        with self._lock:
            self._force_stop_gen += 1
        self._cmd_queue.enqueue_control(
            "adaptive_grasp_stop",
            cancel_types=frozenset({"adaptive_grasp_start", "adaptive_grasp_release"}),
            reason="stop_adaptive_grasp",
        )
        self._settle_active_force_cmd(
            GripperForceStatus(state="SAFETY_STOP", message="已停止压触自适应抓取"),
            succeeded=False,
            reason="stop_adaptive_grasp",
        )
        self._settle_active_release_cmd(False, reason="stop_adaptive_grasp")
        with self._lock:
            stop_fc = self._force_ctrl.is_active
        if stop_fc:
            self._force_ctrl.stop()
            self._sync_force_telemetry(self._force_ctrl.get_status())
        return True

    def _sync_force_telemetry(self, st: GripperForceStatus) -> None:
        with self._lock:
            self._telemetry.gripper_force_state = st.state
            self._telemetry.gripper_force_mn = float(st.force_mn)
            self._telemetry.gripper_target_force_mn = float(st.target_force_mn)
            self._telemetry.gripper_force_msg = st.message

    def _step_adaptive_gripper_once(
        self,
        dt: float,
        send_frame: bool = True,
    ) -> Optional[Tuple[float, float, GripperForceStatus]]:
        """执行单步 50 Hz 压触导纳闭环；send_frame=True 时随锁存 6 轴重力前馈同帧下发，零 -Z 下坠。"""
        with self._lock:
            ws_blocked = self._workspace_state in ("SWITCHING", "FAULT")
        if ws_blocked or not self._force_ctrl.is_active or not self._telemetry.enabled or self._robot is None:
            return None
        with self._lock:
            active_cmd = self._active_release_cmd or self._active_force_cmd
            stop_gen_0 = self._force_stop_gen
            # Cancellation detaches ownership before notifying its callback.
            if active_cmd is None and self._force_ctrl.state != "HOLDING":
                return None
        if active_cmd is not None and self._is_motion_aborted(active_cmd):
            return None

        fast = self.read_fast_cached_state()
        if not self._force_ctrl.is_active or self._force_stop_gen != stop_gen_0 or (
            active_cmd is not None and self._is_motion_aborted(active_cmd)
        ):
            return None
        if fast is not None:
            g_actual = float(fast[4])
            m7_temp = float(fast[3][6]) if len(fast[3]) > 6 else 0.0
        else:
            tel = self.get_telemetry()
            g_actual = float(tel.gripper)
            m7_temp = float(tel.temperatures_c[6]) if len(tel.temperatures_c) > 6 else 0.0

        with self._lock:
            src_fn = self._tactile_source
        if src_fn is not None:
            try:
                feat = src_fn()
            except Exception:
                feat = TactileFeatures(valid=False)
        else:
            feat = TactileFeatures(valid=False)

        m7_tau = 0.0
        try:
            dev = getattr(self._robot, "_device", None)
            js = getattr(dev, "joint_state", None) if dev is not None else None
            if js is not None and getattr(js, "torques", None) and len(js.torques) > 6:
                m7_tau = float(js.torques[6])
        except Exception:
            m7_tau = 0.0

        prev_state = self._force_ctrl.state
        g_cmd, kp7_cmd, st = self._force_ctrl.step(
            dt,
            g_actual,
            feat,
            m7_temp_c=m7_temp,
            m7_torque_nm=m7_tau,
            g_sent=self._m7_last_sent_g,
        )

        with self._lock:
            self._kp7[6] = float(np.clip(kp7_cmd, 100.0, 240.0))
            self._telemetry.kps = list(self._kp7)
            self._telemetry.gripper_force_state = st.state
            self._telemetry.gripper_force_mn = float(st.force_mn)
            self._telemetry.gripper_target_force_mn = float(st.target_force_mn)
            self._telemetry.gripper_force_msg = st.message
            kp7 = list(self._kp7)
            kd7 = list(self._kd7)

        g_cmd_clamped = float(np.clip(g_cmd, 0.0, 1000.0))
        if self._m7_last_sent_g is None:
            self._m7_last_sent_g = float(g_actual)
        delta_wire = abs(g_cmd_clamped - self._m7_last_sent_g)
        force_fire = (
            (delta_wire >= self._m7_min_step_u)
            or (st.state == "SAFETY_STOP" and delta_wire >= 1.0)
            or (prev_state == "RELEASING" and st.state == "IDLE" and delta_wire >= 1.0)
        )
        if force_fire and not send_frame:
            self._m7_last_sent_g = g_cmd_clamped

        send_ok = True
        if send_frame and force_fire:
            if self._force_stop_gen != stop_gen_0 or (
                active_cmd is not None and self._is_motion_aborted(active_cmd)
            ):
                return None
            # 实测 FW108 M7：使用带平滑插值速度的 6 地址 MIT 帧（附带锁存 6 轴目标角 + SysID 重力前馈）
            # 在 12u 步进下 10/10 精确跟踪且 6 轴零 -Z 下坠！
            q_hold_deg = self.get_latched_target_deg()
            tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_hold_deg))
            g_spd_use = 150.0 if st.state in ("RELEASING", "IDLE", "SAFETY_STOP") else 80.0
            try:
                send_res = self._dispatch_motion(
                    active_cmd, self._robot.set_robot_state, force_gen=stop_gen_0,
                    target_joints=q_hold_deg,
                    gripper_value=g_cmd_clamped,
                    joint_format="deg",
                    speed=20.0,
                    gripper_speed=g_spd_use,
                    wait_for_completion=False,
                    use_interpolation=True,
                    kp=kp7,
                    kd=kd7,
                    torque=tau_ff,
                    vel_ref=[0.0] * 7,
                )
            except Exception as exc:
                self._force_ctrl.stop()
                self._sync_force_telemetry(self._force_ctrl.get_status())
                self._settle_active_force_cmd(
                    GripperForceStatus(state="SAFETY_STOP", message=f"压触发帧异常: {exc}"),
                    succeeded=False,
                    reason="send_exception",
                )
                self._settle_active_release_cmd(False, reason="send_exception")
                raise
            if self._force_stop_gen != stop_gen_0 or (
                active_cmd is not None and self._is_motion_aborted(active_cmd)
            ):
                return None
            if send_res is False:
                send_ok = False
            else:
                self._m7_last_sent_g = g_cmd_clamped

        if not send_ok:
            self._force_ctrl.stop()
            self._sync_force_telemetry(self._force_ctrl.get_status())
            self._settle_active_force_cmd(
                GripperForceStatus(state="SAFETY_STOP", message="压触发帧被底层拒绝"),
                succeeded=False,
                reason="send_rejected",
            )
            self._settle_active_release_cmd(False, reason="send_rejected")
            return float(self._m7_last_sent_g), kp7_cmd, st

        with self._lock:
            force_done_cmd = (
                self._active_force_cmd
                if (prev_state != st.state and st.state in ("HOLDING", "EMPTY", "SAFETY_STOP"))
                else None
            )
            if force_done_cmd is not None:
                self._active_force_cmd = None
                self._force_on_done = None
            release_done_cmd = (
                self._active_release_cmd
                if (prev_state == "RELEASING" and st.state in ("IDLE", "SAFETY_STOP"))
                else None
            )
            if release_done_cmd is not None:
                self._active_release_cmd = None

        if force_done_cmd is not None:
            self._cmd_queue.complete_command(
                force_done_cmd,
                st,
                succeeded=(st.state == "HOLDING"),
                reason=f"force_state:{st.state}",
            )
        if release_done_cmd is not None:
            rel_ok = st.state == "IDLE"
            self._cmd_queue.complete_command(
                release_done_cmd,
                rel_ok,
                succeeded=rel_ok,
                reason=f"release_state:{st.state}",
            )
        return float(self._m7_last_sent_g), kp7_cmd, st

    def get_dynamics_profile(self) -> Any:
        with self._lock:
            return self._dynamics_profile

    def set_dynamics_profile(self, profile: Any) -> None:
        """热更新已辨识的动力学/摩擦档案，并立刻刷新静态重力前馈。"""
        with self._lock:
            self._dynamics_profile = profile
            cal = bool(profile is not None and getattr(profile, "calibrated", False))
            self._telemetry.dynamics_calibrated = cal
            self._telemetry.dynamics_profile_id = str(getattr(profile, "profile_id", "")) if profile is not None else ""
            if cal:
                self._gravity_scale = float(getattr(profile, "ff_gravity_ratio", 0.92))
                self._telemetry.gravity_comp_scale = self._gravity_scale
        if self.is_connected:
            self._enqueue({"type": "refresh_hold"})

    def set_feedforward_flags(
        self,
        friction_enabled: Optional[bool] = None,
        inertia_enabled: Optional[bool] = None,
    ) -> None:
        with self._lock:
            if friction_enabled is not None:
                self._friction_ff_enabled = bool(friction_enabled)
                self._telemetry.friction_ff_enabled = self._friction_ff_enabled
            if inertia_enabled is not None:
                self._inertia_ff_enabled = bool(inertia_enabled)
                self._telemetry.inertia_ff_enabled = self._inertia_ff_enabled

    def compute_full_feedforward_torque_7(
        self,
        q_rad: Sequence[float],
        dq_ref_rad: Optional[Sequence[float]] = None,
        ddq_ref_rad: Optional[Sequence[float]] = None,
    ) -> List[float]:
        """
        计算全项物理前馈力矩 [J1..J6, 0.0] (N·m)：
          - 若已加载实机辨识的 DynamicsProfile：输出「真实重力 + 末端 D405/触觉负载 + 参考速度库仑/粘性摩擦 + 惯量前馈」；
          - 若尚未做 SysID：自动回退至官方 URDF 静态重力前馈。
        """
        prof = self._dynamics_profile
        if prof is not None and getattr(prof, "calibrated", False):
            self._ensure_fk()
            return prof.compute_feedforward_torque_7(
                self._fk_model,
                self._fk_data,
                self._arm_dof_cols,
                q_rad=q_rad,
                dq_ref_rad=dq_ref_rad,
                ddq_ref_rad=ddq_ref_rad,
                gravity_enabled=self._gravity_comp,
                gravity_scale_override=self._gravity_scale,
                friction_enabled=self._friction_ff_enabled,
                inertia_enabled=self._inertia_ff_enabled,
            )

        if not self._gravity_comp or self._gravity_scale <= 1e-4:
            return [0.0] * 7
        import mujoco

        self._ensure_fk()
        self._fk_data.qvel[:] = 0.0
        self._fk_data.qacc[:] = 0.0
        for i, jname in enumerate(ARM_JOINTS):
            self._fk_data.joint(jname).qpos[0] = float(q_rad[i])
        mujoco.mj_forward(self._fk_model, self._fk_data)
        max_ff = [12.0, 15.0, 12.0, 4.5, 4.5, 3.0]
        tau = []
        scale = float(np.clip(self._gravity_scale, 0.0, 1.0))
        for i, dof in enumerate(self._arm_dof_cols):
            val = float(self._fk_data.qfrc_bias[dof]) * scale
            tau.append(float(np.clip(val, -max_ff[i], max_ff[i])))
        tau.append(0.0)
        return tau

    def compute_gravity_torque_7(self, q_rad: Sequence[float]) -> List[float]:
        """计算静态重力前馈力矩 (N·m)，若已辨识 DynamicsProfile 则自动含末端 D405/触觉负载与重力比例修正。"""
        return self.compute_full_feedforward_torque_7(q_rad, dq_ref_rad=None, ddq_ref_rad=None)

    def connect(self, port: str, version: str = "auto", timeout_sec: float = 10.0) -> Tuple[bool, str]:
        with self._lock:
            stale_thr = self._thread
            stale_incomplete = self._shutdown_incomplete
        if stale_thr is not None and stale_thr.is_alive():
            if stale_incomplete:
                return False, "上一次断开清理尚未完成：旧工作线程仍在阻塞中，禁止重连或覆盖会话"
            self.disconnect(park_first=False)
            with self._lock:
                if self._thread is not None and self._thread.is_alive():
                    return False, "旧工作线程未在超时内退出，禁止重连或覆盖会话"
        elif self._thread is not None:
            self.disconnect(park_first=False)

        with self._lock:
            self._session_id += 1
            sid = self._session_id
            self._shutdown_incomplete = False
            self._last_park_executed = False
            self._last_park_confirmed = False
            self._last_disconnect_errors = []
            self._last_disconnect_info = {}
            keep_fault = bool(
                self._workspace_state in ("FAULT", "SWITCHING")
                or self._workspace_fault_latched
                or self._workspace_fault
                or self._cmd_queue.motion_blocked
            )
            if keep_fault:
                self._workspace_state = "FAULT"
                self._workspace_fault_latched = True
                self._online_workspace_fault = True
                if not self._workspace_fault:
                    self._workspace_fault = "重连前存在未清除的工作区故障，保持运动阻断"
            else:
                self._workspace_state = "ACTIVE"
                self._workspace_fault = ""
                self._workspace_fault_latched = False
                self._online_workspace_fault = False
                self._firmware_move_in_flight = False
            self._last_feedback = None
            self._feedback_seq = 0
            self._latest_valid_dev_ts = None
            self._post_switch_pre_dev_ts = None
            self._post_switch_confirmed_dev_ts = None
            self._post_switch_feedback_max_age_s = 0.25

        self._motion_exec_idle_evt.set()
        self._cmd_queue.reset_for_connect(preserve_motion_block=keep_fault)
        if keep_fault:
            self._cmd_queue.set_motion_blocked(True, "workspace_fault_persisted")
        self._stop_evt.clear()
        self._cancel_traj_evt.clear()
        self._connect_done_evt.clear()
        self._connect_err = None

        self._thread = threading.Thread(
            target=self._worker_loop,
            args=(str(port).strip(), str(version).strip(), sid),
            name=f"RealRobotController-{sid}",
            daemon=True,
        )
        self._thread.start()
        self._connect_done_evt.wait(timeout=timeout_sec)

        if self._connect_err:
            self.disconnect(park_first=False)
            return False, self._connect_err
        if not self.is_connected:
            self.disconnect(park_first=False)
            return False, f"连接串口 {port} 超时（请确认 24V 电源已开、已关闭 Synria Desk）"
        return True, self.get_telemetry().status_msg

    def _preserve_fault_on_disconnect_locked(self, default_reason: str) -> None:
        """Preserve any active workspace fault/switch block across disconnect & reconnect."""
        if (
            self._workspace_state in ("FAULT", "SWITCHING")
            or self._workspace_fault_latched
            or bool(self._workspace_fault)
            or self._cmd_queue.motion_blocked
        ):
            self._workspace_state = "DISCONNECTED"
            self._workspace_fault_latched = True
            self._online_workspace_fault = True
            if not self._workspace_fault:
                self._workspace_fault = default_reason
            self._cmd_queue.set_motion_blocked(True, "workspace_fault_disconnected")
        else:
            self._workspace_state = "DISCONNECTED"
            self._firmware_move_in_flight = False

    def disconnect(self, park_first: bool = True, join_timeout_s: Optional[float] = None) -> None:
        """
        安全关闭工作线程与串口连接（P0-03C）：
          - 先关闭普通业务队列入口并推进取消代际；
          - 回调重入（在工作线程内调用 disconnect）时禁止自等待 join，直接排入关闭并置停止位；
          - 有界等待工作线程退出：若超时仍存活，保留可追踪 `_thread` 句柄、标记 `_shutdown_incomplete=True`，
            禁止误报“已断开”并禁止后续 `connect()` 覆盖旧会话。
        """
        with self._lock:
            self._last_park_executed = False
            self._last_park_confirmed = False
            thr = self._thread
            sid = self._session_id

        self._cancel_traj_evt.set()
        self._cmd_queue.cancel_motion(reason="disconnect")
        self._wake_pending_sync_events()
        self._settle_active_force_cmd(
            GripperForceStatus(state="SAFETY_STOP", message="控制器断开连接，中止自适应抓取"),
            succeeded=False,
            reason="disconnect",
        )
        self._settle_active_release_cmd(False, reason="disconnect")

        if thr is None or not thr.is_alive():
            self._cmd_queue.fail_all_pending(reason="disconnect", close_normal=True)
            self._wake_pending_sync_events()
            with self._lock:
                if self._thread is thr:
                    self._thread = None
                self._shutdown_incomplete = False
                self._telemetry.connected = False
                self._telemetry.traj_busy = False
                self._preserve_fault_on_disconnect_locked("工作区处于故障或切换中时断开，重连后保持故障阻断")
                prev_errs = list(self._last_disconnect_errors)
                if prev_errs:
                    self._telemetry.status_msg = f"工作线程已退出，但底层 SDK 断开存在异常: {prev_errs[0]}"
                    self._last_disconnect_info = {
                        "completed": False,
                        "thread_still_alive": False,
                        "self_reentrant": False,
                        "park_requested": bool(park_first),
                        "park_executed": bool(self._last_park_executed),
                        "park_confirmed": bool(self._last_park_confirmed),
                        "errors": prev_errs,
                    }
                else:
                    self._telemetry.status_msg = "真机已断开"
                    self._last_disconnect_info = {
                        "completed": True,
                        "thread_still_alive": False,
                        "self_reentrant": False,
                        "park_requested": bool(park_first),
                        "park_executed": False,
                        "park_confirmed": False,
                        "errors": [],
                    }
            return

        # 防止回调重入导致 threading.Thread.join 自等待死锁/RuntimeError
        if threading.current_thread() is thr:
            self._cmd_queue.enqueue_control(
                "shutdown",
                {"park_first": False, "session_id": sid},
                close_normal=True,
                reason="shutdown_reentrant",
            )
            self._stop_evt.set()
            with self._lock:
                self._last_disconnect_info = {
                    "completed": False,
                    "thread_still_alive": True,
                    "self_reentrant": True,
                    "park_requested": bool(park_first),
                    "park_executed": False,
                    "park_confirmed": False,
                    "errors": ["disconnect_called_from_worker_thread"],
                }
            return

        self._cmd_queue.enqueue_control(
            "shutdown",
            {"park_first": bool(park_first), "session_id": sid},
            close_normal=True,
            reason="shutdown",
        )
        timeout_val = float(join_timeout_s) if join_timeout_s is not None else (12.0 if park_first else 3.0)
        thr.join(timeout=max(0.0, timeout_val))
        still_alive = thr.is_alive()

        if still_alive:
            self._stop_evt.set()
            self._cmd_queue.fail_all_pending(reason="disconnect_timeout", close_normal=True)
            with self._lock:
                # 保留可追踪线程句柄，标记未完成，禁止误报已断开和覆盖重连
                self._thread = thr
                self._shutdown_incomplete = True
                self._telemetry.connected = False
                self._telemetry.traj_busy = False
                if (
                    self._workspace_state in ("FAULT", "SWITCHING")
                    or self._workspace_fault_latched
                    or bool(self._workspace_fault)
                    or self._cmd_queue.motion_blocked
                ):
                    self._workspace_state = "FAULT"
                    self._workspace_fault_latched = True
                    self._online_workspace_fault = True
                    if not self._workspace_fault:
                        self._workspace_fault = "断开超时期间工作区处于故障或切换状态，保持故障阻断"
                    self._cmd_queue.set_motion_blocked(True, "workspace_fault_disconnected")
                self._telemetry.status_msg = "断开超时：工作线程仍在阻塞中，清理未完成（禁止重连覆盖）"
                self._last_disconnect_info = {
                    "completed": False,
                    "thread_still_alive": True,
                    "self_reentrant": False,
                    "park_requested": bool(park_first),
                    "park_executed": bool(self._last_park_executed),
                    "park_confirmed": bool(self._last_park_confirmed),
                    "errors": ["worker_thread_join_timeout"],
                }
            return

        self._stop_evt.set()
        self._cmd_queue.fail_all_pending(reason="disconnect_done", close_normal=True)
        self._wake_pending_sync_events()
        with self._lock:
            if self._thread is thr:
                self._thread = None
            self._shutdown_incomplete = False
            self._telemetry.connected = False
            self._telemetry.traj_busy = False
            self._preserve_fault_on_disconnect_locked("工作区处于故障或切换中时断开，重连后保持故障阻断")
            session_errs = list(self._last_disconnect_errors)
            ok_done = not session_errs
            self._telemetry.status_msg = (
                "真机已断开" if ok_done else f"工作线程已退出，但底层 SDK 断开异常: {session_errs[0]}"
            )
            self._last_disconnect_info = {
                "completed": ok_done,
                "thread_still_alive": False,
                "self_reentrant": False,
                "park_requested": bool(park_first),
                "park_executed": bool(self._last_park_executed),
                "park_confirmed": bool(self._last_park_confirmed),
                "errors": session_errs,
            }

    def _enqueue(self, item: Dict[str, Any]) -> bool:
        ctype = str(item.get("type", "unknown"))
        payload = {k: v for k, v in item.items() if k not in ("type", "on_done", "action_id", "workspace_gen")}
        if ctype == "move_target":
            if payload.get("joints_deg") is not None:
                clean_j = _coerce_finite_joints6(payload.get("joints_deg"))
                if clean_j is None:
                    return False
                payload["joints_deg"] = clean_j
            if payload.get("gripper") is not None:
                clean_g = _coerce_finite_scalar(payload.get("gripper"))
                if clean_g is None:
                    return False
                payload["gripper"] = clean_g
            if payload.get("speed") is not None:
                clean_s = _coerce_finite_scalar(payload.get("speed"))
                if clean_s is None:
                    return False
                payload["speed"] = clean_s
        elif ctype == "stream_path":
            clean_p = _coerce_finite_path_deg(payload.get("q_path_deg"))
            if clean_p is None:
                return False
            payload["q_path_deg"] = clean_p
            if payload.get("gripper_end") is not None:
                clean_g = _coerce_finite_scalar(payload.get("gripper_end"))
                if clean_g is None:
                    return False
                payload["gripper_end"] = clean_g
            if payload.get("speed") is not None:
                clean_s = _coerce_finite_scalar(payload.get("speed"))
                if clean_s is None:
                    return False
                payload["speed"] = clean_s
        ok, _ = self._cmd_queue.enqueue_normal(
            ctype,
            payload,
            on_done=item.get("on_done"),
            action_id=item.get("action_id"),
            expected_workspace_gen=item.get("workspace_gen"),
        )
        return ok

    def set_mit_gains(self, kp7: Sequence[float], kd7: Sequence[float], apply_now: bool = True) -> Tuple[List[float], List[float]]:
        safe_kp, safe_kd = self.safety.sanitize_mit_gains(kp7, kd7)
        with self._lock:
            self._kp7 = list(safe_kp)
            self._kd7 = list(safe_kd)
            self._telemetry.kps = list(safe_kp)
            self._telemetry.kds = list(safe_kd)
        if apply_now and self.is_connected:
            self._enqueue({"type": "apply_mit_gains", "kp": list(safe_kp), "kd": list(safe_kd)})
        return safe_kp, safe_kd

    def set_speed(self, speed: float, auto_schedule: Optional[bool] = None) -> Tuple[float, str, List[float], List[float], float]:
        """更新真机速度，并自动按速度区间表 (11-15 ~ 46-50) 查表切换最佳 MIT 参数。"""
        safe_spd = float(np.clip(speed, 5.0, self.safety.real_max_speed))
        use_sched = self._auto_schedule_mit if auto_schedule is None else bool(auto_schedule)
        bkey, kp7, kd7, g_scale, _, _ = self.safety.lookup_mit_gains_for_speed(safe_spd)
        band_changed = bkey != self._active_speed_band
        with self._lock:
            self._speed = safe_spd
            if use_sched:
                self._active_speed_band = bkey
                self._kp7 = list(kp7)
                self._kd7 = list(kd7)
                self._gravity_scale = float(g_scale)
                self._telemetry.kps = list(kp7)
                self._telemetry.kds = list(kd7)
                self._telemetry.gravity_comp_scale = float(g_scale)
        if use_sched and band_changed and self.is_connected:
            self._enqueue({"type": "apply_mit_gains", "kp": list(kp7), "kd": list(kd7)})
        return safe_spd, bkey, list(self._kp7), list(self._kd7), float(self._gravity_scale)

    def set_gripper_speed(self, gripper_speed: float) -> float:
        """设置夹爪开合速度（安全限幅 5~300，支持极慢速轻柔手动合爪，供上位机与抓取控制台共用）。"""
        safe_gspd = float(np.clip(gripper_speed, 5.0, 300.0))
        with self._lock:
            self._gripper_speed = safe_gspd
        return safe_gspd

    def set_gravity_comp(self, enabled: bool, scale: Optional[float] = None) -> None:
        with self._lock:
            self._gravity_comp = bool(enabled)
            if scale is not None:
                self._gravity_scale = float(np.clip(scale, 0.0, 1.0))
            self._telemetry.gravity_comp_enabled = self._gravity_comp
            self._telemetry.gravity_comp_scale = self._gravity_scale
        # 若真机在线且处于 MIT 使能态，立刻用锁存目标角刷新一次前馈力矩
        if self.is_connected:
            self._enqueue({"type": "refresh_hold"})

    def estop(self) -> None:
        self._cancel_traj_evt.set()
        self._cmd_queue.enqueue_control("estop", cancel_pending_motion=True, reason="estop")
        self._settle_active_force_cmd(
            GripperForceStatus(state="SAFETY_STOP", message="急停中止自适应抓取"),
            succeeded=False,
            reason="estop",
        )
        self._settle_active_release_cmd(False, reason="estop")
        with self._lock:
            stop_fc = self._force_ctrl.is_active
        if stop_fc:
            self._force_ctrl.stop()
            self._sync_force_telemetry(self._force_ctrl.get_status())

    def cancel_motion(self, timeout_s: float = 0.5) -> bool:
        """True confirms software cancellation only. False means a send is still unconfirmed."""
        self._cancel_traj_evt.set()
        # 先推进取消代际并清退排队动作，确保正在准备/读状态的已出队动作无法绕过取消继续激活
        self._cmd_queue.cancel_motion(reason="cancel_motion")
        self._settle_active_force_cmd(
            GripperForceStatus(state="SAFETY_STOP", message="取消指令中止自适应抓取"),
            succeeded=False,
            reason="cancel_motion",
        )
        self._settle_active_release_cmd(False, reason="cancel_motion")
        # 停止正在推进的抓取/松爪运动（保留 HOLDING 持物态，避免取消运动导致意外松爪）
        with self._lock:
            stop_fc_motion = self._force_ctrl.state in ("APPROACHING", "PROBING", "RELEASING")
        if stop_fc_motion:
            self._force_ctrl.stop()
            self._sync_force_telemetry(self._force_ctrl.get_status())

        # Invalidate first. Never acknowledge cancellation while an older SDK call
        # may still enter the driver. A blocked SDK must not hang the caller.
        if not self._send_gate.acquire(timeout=max(0.0, float(timeout_s))):
            with self._lock:
                self._telemetry.status_msg = "取消已请求，底层发送仍未退出，无法确认"
            return False
        self._send_gate.release()
        return True

    def _record_switch_result(self, result: WorkspaceSwitchResult) -> WorkspaceSwitchResult:
        with self._lock:
            self._last_workspace_result = result
        return result

    def _fail_workspace_switch(
        self,
        *,
        state: str,
        ws_gen: int,
        cancel_confirmed: bool,
        bounds_committed: bool,
        error_code: str,
        reason: str,
        requested: Optional[Dict[str, Any]] = None,
        details: Optional[Dict[str, Any]] = None,
        online_fault: bool = True,
    ) -> WorkspaceSwitchResult:
        self._cmd_queue.set_motion_blocked(True, error_code.lower())
        with self._lock:
            self._workspace_state = state
            self._workspace_fault = reason
            self._workspace_fault_latched = True
            if online_fault:
                self._online_workspace_fault = True
            self._telemetry.status_msg = f"工作区切换阻断 [{error_code}]: {reason}"
            active = self.safety.get_workspace_snapshot()
        return self._record_switch_result(
            WorkspaceSwitchResult(
                ok=False,
                state=state,
                workspace_gen=ws_gen,
                cancel_confirmed=cancel_confirmed,
                physical_stop_confirmed=False,
                bounds_committed=bounds_committed,
                motion_enabled=False,
                error_code=error_code,
                reason=reason,
                active_workspace=active,
                requested_workspace=requested,
                details=dict(details or {}),
            )
        )

    def switch_workspace(
        self,
        workspace_id: str,
        label: str,
        x_min: float,
        x_max: float,
        y_min: float,
        y_max: float,
        z_table_m: float,
        z_clearance_m: Optional[float] = None,
        *,
        cancel_timeout_s: float = 0.5,
        feedback_timeout_s: float = 0.5,
        feedback_max_age_s: float = 0.25,
    ) -> WorkspaceSwitchResult:
        """Atomically gate motion, confirm software cancel, verify fresh post-switch feedback,
        check raw measured pose under the candidate fence, and commit bounds without auto-replay.

        Software cancellation confirmation NEVER asserts physical standstill.
        """
        requested = {
            "workspace_id": str(workspace_id),
            "label": str(label),
            "x_min": x_min,
            "x_max": x_max,
            "y_min": y_min,
            "y_max": y_max,
            "z_table_m": z_table_m,
            "z_clearance_m": z_clearance_m,
        }
        try:
            cancel_budget = max(0.0, finite_number(cancel_timeout_s, "cancel_timeout_s"))
        except (TypeError, ValueError, OverflowError):
            cancel_budget = 0.0

        cur_tid = threading.get_ident()
        with self._lock:
            worker_thr = self._thread
        if worker_thr is not None and threading.current_thread() is worker_thr:
            with self._ws_switch_cond:
                already_active = self._ws_switch_active
                if not already_active:
                    self._ws_switch_active = True
                    self._ws_switch_owner_tid = cur_tid
            if already_active:
                with self._lock:
                    state_now = self._workspace_state
                    active = self.safety.get_workspace_snapshot()
                return WorkspaceSwitchResult(
                    ok=False,
                    state=state_now,
                    workspace_gen=self.workspace_gen,
                    cancel_confirmed=False,
                    physical_stop_confirmed=False,
                    bounds_committed=False,
                    motion_enabled=False,
                    error_code="REENTRANT_FORBIDDEN",
                    reason="禁止在控制器工作线程内重入切换工作区",
                    active_workspace=active,
                    requested_workspace=requested,
                )
            try:
                ws_gen, _ = self._cmd_queue.begin_workspace_switch("workspace_reentrant")
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=False,
                    bounds_committed=False,
                    error_code="REENTRANT_FORBIDDEN",
                    reason="禁止在控制器工作线程内重入切换工作区",
                    requested=requested,
                )
            finally:
                with self._ws_switch_cond:
                    self._ws_switch_active = False
                    self._ws_switch_owner_tid = None
                    self._ws_switch_cond.notify_all()

        # Acquire switch ownership with bounded wait and release _ws_switch_lock before running
        # any phase or callback so nested/reentrant callbacks never deadlock.
        mono_start = float(self._mono_clock())
        real_start = time.monotonic()
        acquire_deadline_mono = mono_start + cancel_budget
        acquire_deadline_real = real_start + cancel_budget
        reentrant_same_thread = False
        acquired_switch = False
        with self._ws_switch_cond:
            if self._ws_switch_active and self._ws_switch_owner_tid == cur_tid:
                reentrant_same_thread = True
            else:
                while self._ws_switch_active:
                    rem_acq = min(
                        acquire_deadline_mono - float(self._mono_clock()),
                        acquire_deadline_real - time.monotonic(),
                    )
                    if rem_acq <= 0.0:
                        break
                    self._ws_switch_cond.wait(timeout=rem_acq)
                if not self._ws_switch_active:
                    self._ws_switch_active = True
                    self._ws_switch_owner_tid = cur_tid
                    acquired_switch = True

        if reentrant_same_thread:
            with self._lock:
                state_now = self._workspace_state
                active = self.safety.get_workspace_snapshot()
            return WorkspaceSwitchResult(
                ok=False,
                state=state_now,
                workspace_gen=self.workspace_gen,
                cancel_confirmed=False,
                physical_stop_confirmed=False,
                bounds_committed=False,
                motion_enabled=False,
                error_code="REENTRANT_FORBIDDEN",
                reason="检测到回调内嵌套调用工作区切换，已立即拒绝以防死锁",
                active_workspace=active,
                requested_workspace=requested,
            )
        if not acquired_switch:
            with self._lock:
                state_now = self._workspace_state
                active = self.safety.get_workspace_snapshot()
            return WorkspaceSwitchResult(
                ok=False,
                state=state_now,
                workspace_gen=self.workspace_gen,
                cancel_confirmed=False,
                physical_stop_confirmed=False,
                bounds_committed=False,
                motion_enabled=False,
                error_code="SWITCH_IN_PROGRESS",
                reason="已有工作区切换正在执行且等待超时，已拒绝并发切换",
                active_workspace=active,
                requested_workspace=requested,
            )

        try:
            with self._lock:
                sid_start = self._session_id
                was_connected = self._telemetry.connected
                had_online_fault = self._online_workspace_fault
                pre_fb = self._last_feedback
                pre_seq = self._feedback_seq
                pre_dev_ts = pre_fb.device_timestamp if (pre_fb is not None and pre_fb.session_id == sid_start) else None
                fw_in_flight = self._firmware_move_in_flight
                thr = self._thread
                robot = self._robot
                # Mark SWITCHING before invoking any cancellation callbacks outside locks.
                self._workspace_state = "SWITCHING"
                self._workspace_fault = "工作区切换中，禁止新运动"
            pre_wall_t = float(self._wall_clock())

            # Phase 1: block new motion, advance workspace & cancel generations, drain queued motion.
            # All cancellation callbacks execute strictly outside _ws_switch_lock and _lock.
            self._cancel_traj_evt.set()
            ws_gen, cancelled_queued = self._cmd_queue.begin_workspace_switch("workspace_switching")
            # Preserve HOLDING force state (no release/drop); settle active motion force/release commands.
            self._settle_active_force_cmd(
                GripperForceStatus(state="SAFETY_STOP", message="工作区切换中止自适应抓取"),
                succeeded=False,
                reason="workspace_switch",
            )
            self._settle_active_release_cmd(False, reason="workspace_switch")
            with self._lock:
                stop_fc_motion = self._force_ctrl.state in ("APPROACHING", "PROBING", "RELEASING")
            if stop_fc_motion:
                self._force_ctrl.stop()
                self._sync_force_telemetry(self._force_ctrl.get_status())

            # Phase 2: confirm no active SDK send or motion loop remains (software cancel only).
            rem_gate = max(
                0.0,
                min(
                    cancel_budget - (float(self._mono_clock()) - mono_start),
                    cancel_budget - (time.monotonic() - real_start),
                ),
            )
            if not self._send_gate.acquire(timeout=rem_gate):
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=False,
                    bounds_committed=False,
                    error_code="CANCEL_TIMEOUT",
                    reason="取消确认超时：底层发送尚未退出，禁止提交新工作区或恢复运动",
                    requested=requested,
                    details={"cancelled_queued": cancelled_queued},
                )
            self._send_gate.release()
            rem_cancel = max(
                0.0,
                min(
                    cancel_budget - (float(self._mono_clock()) - mono_start),
                    cancel_budget - (time.monotonic() - real_start),
                ),
            )
            if not self._motion_exec_idle_evt.wait(timeout=rem_cancel):
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=False,
                    bounds_committed=False,
                    error_code="CANCEL_TIMEOUT",
                    reason="取消确认超时：在途运动循环尚未退出，禁止提交新工作区或恢复运动",
                    requested=requested,
                    details={"cancelled_queued": cancelled_queued},
                )

            # Re-check firmware in-flight status & feedback watermark AFTER cancel confirmation
            # so a POS/PV move registered right before cancel cannot escape velocity checks.
            with self._lock:
                fw_in_flight = bool(fw_in_flight or self._firmware_move_in_flight)
                if self._session_id == sid_start:
                    if self._feedback_seq > pre_seq:
                        pre_seq = self._feedback_seq
                    cur_fb = self._last_feedback
                    if cur_fb is not None and cur_fb.session_id == sid_start and cur_fb.device_timestamp is not None:
                        try:
                            cur_ts = finite_number(cur_fb.device_timestamp, "device_timestamp")
                            if pre_dev_ts is None:
                                pre_dev_ts = cur_ts
                            else:
                                prev_ts_f = finite_number(pre_dev_ts, "pre_dev_ts")
                                if cur_ts > prev_ts_f:
                                    pre_dev_ts = cur_ts
                        except (TypeError, ValueError, OverflowError):
                            pass

            # Phase 3: validate & resolve candidate bounds without mutating active safety state.
            try:
                resolved = self.safety.resolve_workspace_bounds(
                    workspace_id, label, x_min, x_max, y_min, y_max, z_table_m, z_clearance_m
                )
            except (TypeError, ValueError, OverflowError) as exc:
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code="INVALID_BOUNDS",
                    reason=f"工作区候选参数无效，旧约束保持不变：{exc}",
                    requested=requested,
                    details={"cancelled_queued": cancelled_queued},
                    online_fault=bool(was_connected or had_online_fault),
                )

            # Phase 4: offline / disconnected handling vs mid-switch session/disconnect change.
            if not was_connected:
                if had_online_fault:
                    return self._fail_workspace_switch(
                        state="FAULT",
                        ws_gen=ws_gen,
                        cancel_confirmed=True,
                        bounds_committed=False,
                        error_code="FAULT_REQUIRES_ONLINE_RECOVERY",
                        reason="存在未清除的在线工作区故障，离线切换不可解除阻断，请重连后完成核验",
                        requested=resolved.to_dict(),
                        details={"cancelled_queued": cancelled_queued},
                        online_fault=True,
                    )
                offline_session_changed = False
                offline_active: Optional[Dict[str, Any]] = None
                with self._lock:
                    if (
                        self._session_id != sid_start
                        or self._telemetry.connected
                        or self._cmd_queue.workspace_gen != ws_gen
                    ):
                        offline_session_changed = True
                    else:
                        self.safety.apply_workspace_bounds(
                            resolved.workspace_id, resolved.label,
                            resolved.x_min, resolved.x_max, resolved.y_min, resolved.y_max,
                            resolved.table_z_m, resolved.grasp_z_min,
                        )
                        self._workspace_state = "DISCONNECTED"
                        self._workspace_fault = ""
                        self._workspace_fault_latched = False
                        self._online_workspace_fault = False
                        offline_active = self.safety.get_workspace_snapshot()
                        self._cmd_queue.set_motion_blocked(False, None)
                if offline_session_changed:
                    return self._fail_workspace_switch(
                        state="FAULT",
                        ws_gen=ws_gen,
                        cancel_confirmed=True,
                        bounds_committed=False,
                        error_code="SESSION_CHANGED",
                        reason="工作区切换期间连接会话发生变化，请显式重试",
                        requested=requested,
                    )
                assert offline_active is not None
                return self._record_switch_result(
                    WorkspaceSwitchResult(
                        ok=True,
                        state="DISCONNECTED",
                        workspace_gen=ws_gen,
                        cancel_confirmed=True,
                        physical_stop_confirmed=False,
                        bounds_committed=True,
                        motion_enabled=False,
                        error_code="NONE",
                        reason="离线状态下已校验并更新工作区约束（设备未连接）",
                        active_workspace=offline_active,
                        requested_workspace=resolved.to_dict(),
                        details={"cancelled_queued": cancelled_queued},
                    )
                )

            with self._lock:
                sid_now = self._session_id
                conn_now = self._telemetry.connected
                robot_now = self._robot
            if sid_now != sid_start or self._cmd_queue.workspace_gen != ws_gen:
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code="SESSION_CHANGED",
                    reason="工作区切换期间连接会话已变化，拒绝恢复运动",
                    requested=resolved.to_dict(),
                )
            if not conn_now or robot is None or robot_now is None:
                return self._fail_workspace_switch(
                    state="DISCONNECTED",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code="DISCONNECTED",
                    reason="工作区切换期间设备已断开，拒绝提交或恢复运动",
                    requested=resolved.to_dict(),
                )

            # Phase 5: obtain and strictly validate fresh post-switch device feedback.
            try:
                fb_budget = max(0.0, finite_number(feedback_timeout_s, "feedback_timeout_s"))
            except (TypeError, ValueError, OverflowError):
                fb_budget = 0.0
            fb_deadline = float(self._mono_clock()) + fb_budget
            fb_real_deadline = time.monotonic() + fb_budget
            last_err_code = "FEEDBACK_MISSING"
            last_err_reason = "未收到切换后的有效反馈"
            q_rad = None
            confirmed_sample: Optional[FeedbackSample] = None
            while True:
                if thr is not None and thr.is_alive():
                    sync_evt = threading.Event()
                    with self._lock:
                        self._pending_sync_events.append(sync_evt)
                    self._cmd_queue.enqueue_control(
                        "workspace_sync",
                        {"event": sync_evt, "session_id": sid_start},
                        reason="workspace_sync",
                    )
                    rem_fb = max(
                        0.0,
                        min(
                            fb_deadline - float(self._mono_clock()),
                            fb_real_deadline - time.monotonic(),
                        ),
                    )
                    if not sync_evt.wait(timeout=rem_fb):
                        last_err_code = "FEEDBACK_TIMEOUT"
                        last_err_reason = "等待切换后新反馈超时"
                        break
                else:
                    try:
                        self._poll_once(include_pose=False)
                    except Exception as exc:
                        last_err_code = "FEEDBACK_READ_ERROR"
                        last_err_reason = f"读取切换后反馈异常: {exc}"
                        break

                with self._lock:
                    sid_chk = self._session_id
                    conn_chk = self._telemetry.connected
                    sample = self._last_feedback
                    fw_in_flight = bool(fw_in_flight or self._firmware_move_in_flight)
                if sid_chk != sid_start or self._cmd_queue.workspace_gen != ws_gen:
                    return self._fail_workspace_switch(
                        state="FAULT",
                        ws_gen=ws_gen,
                        cancel_confirmed=True,
                        bounds_committed=False,
                        error_code="SESSION_CHANGED",
                        reason="读取切换后反馈期间连接会话已变化",
                        requested=resolved.to_dict(),
                    )
                if not conn_chk:
                    return self._fail_workspace_switch(
                        state="DISCONNECTED",
                        ws_gen=ws_gen,
                        cancel_confirmed=True,
                        bounds_committed=False,
                        error_code="DISCONNECTED",
                        reason="读取切换后反馈期间设备已断开",
                        requested=resolved.to_dict(),
                    )

                ok_fb, last_err_code, last_err_reason, q_rad = validate_post_switch_feedback(
                    sample,
                    expected_session_id=sid_start,
                    pre_switch_seq=pre_seq,
                    pre_switch_device_ts=pre_dev_ts,
                    pre_switch_wall_t=pre_wall_t,
                    now_wall_t=float(self._wall_clock()),
                    max_age_s=feedback_max_age_s,
                    require_settled_vel=fw_in_flight,
                )
                if ok_fb:
                    confirmed_sample = sample
                    break
                rem_wait = min(
                    fb_deadline - float(self._mono_clock()),
                    fb_real_deadline - time.monotonic(),
                )
                if rem_wait <= 0.0:
                    break
                if last_err_code in (
                    "FEEDBACK_INVALID",
                    "FEEDBACK_SOURCE_INVALID",
                    "FEEDBACK_TIMESTAMP_MISSING",
                    "FEEDBACK_FUTURE",
                    "FEEDBACK_STALE_SESSION",
                ):
                    break
                time.sleep(min(0.015, rem_wait))

            if q_rad is None:
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code=last_err_code,
                    reason=last_err_reason,
                    requested=resolved.to_dict(),
                    details={"cancelled_queued": cancelled_queued, "firmware_move_in_flight": fw_in_flight},
                )

            # Phase 6: verify raw measured pose against candidate bounds (hard/soft/FK/fence).
            try:
                self._ensure_fk()
                with self._scene_lock:
                    pose_ok, pose_reason, pose_details = self.safety.evaluate_pose_under_workspace(
                        self._fk_model, self._fk_data, q_rad, resolved
                    )
            except Exception as exc:
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code="POSE_CHECK_ERROR",
                    reason=f"新工作区姿态核验异常: {exc}",
                    requested=resolved.to_dict(),
                    details={"cancelled_queued": cancelled_queued},
                )

            # Phase 7: atomically verify session & connection, commit bounds, and unblock motion
            # under a single _lock critical section; NEVER call _fail_workspace_switch while holding _lock.
            q_actual_deg = [float(x) for x in np.rad2deg(q_rad)] if pose_ok else None
            phase7_fail: Optional[str] = None
            active: Optional[Dict[str, Any]] = None
            with self._lock:
                if self._session_id != sid_start or self._cmd_queue.workspace_gen != ws_gen:
                    phase7_fail = "SESSION_CHANGED"
                elif not self._telemetry.connected or self._robot is None:
                    phase7_fail = "DISCONNECTED"
                else:
                    self.safety.apply_workspace_bounds(
                        resolved.workspace_id, resolved.label,
                        resolved.x_min, resolved.x_max, resolved.y_min, resolved.y_max,
                        resolved.table_z_m, resolved.grasp_z_min,
                    )
                    if pose_ok:
                        assert q_actual_deg is not None
                        self._latched_target_deg = list(q_actual_deg)
                        self._telemetry.target_angles_deg = list(q_actual_deg)
                        self._workspace_state = "ACTIVE"
                        self._workspace_fault = ""
                        self._workspace_fault_latched = False
                        self._online_workspace_fault = False
                        self._firmware_move_in_flight = False
                        confirmed_dev_ts = (
                            _coerce_finite_scalar(confirmed_sample.device_timestamp)
                            if confirmed_sample is not None
                            else None
                        )
                        pre_dev_ts_clean = _coerce_finite_scalar(pre_dev_ts) if pre_dev_ts is not None else None
                        self._post_switch_pre_dev_ts = pre_dev_ts_clean
                        self._post_switch_confirmed_dev_ts = confirmed_dev_ts
                        max_age_clean = _coerce_finite_scalar(feedback_max_age_s)
                        self._post_switch_feedback_max_age_s = (
                            min(1.0, max_age_clean) if (max_age_clean is not None and max_age_clean > 0.0) else 0.25
                        )
                        if confirmed_dev_ts is not None:
                            if self._latest_valid_dev_ts is None or confirmed_dev_ts > self._latest_valid_dev_ts:
                                self._latest_valid_dev_ts = confirmed_dev_ts
                        self._telemetry.status_msg = (
                            f"工作区已切换至 [{resolved.label}]（待新指令，未证明物理停稳）"
                        )
                        active = self.safety.get_workspace_snapshot()
                        self._cancel_traj_evt.clear()
                        self._cmd_queue.set_motion_blocked(False, None)
                    else:
                        phase7_fail = "POSE_VIOLATION"

            if phase7_fail == "SESSION_CHANGED":
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code="SESSION_CHANGED",
                    reason="提交前连接会话已变化，拒绝提交或恢复",
                    requested=resolved.to_dict(),
                )
            if phase7_fail == "DISCONNECTED":
                return self._fail_workspace_switch(
                    state="DISCONNECTED",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=False,
                    error_code="DISCONNECTED",
                    reason="提交前设备已断开，拒绝提交或恢复",
                    requested=resolved.to_dict(),
                )
            if phase7_fail == "POSE_VIOLATION":
                # Commit the valid stricter fence (never fall back to looser bounds), keep motion blocked.
                return self._fail_workspace_switch(
                    state="FAULT",
                    ws_gen=ws_gen,
                    cancel_confirmed=True,
                    bounds_committed=True,
                    error_code="POSE_VIOLATION",
                    reason=f"新工作区下当前姿态不合规，已保持禁入且不自动移动：{pose_reason}",
                    requested=resolved.to_dict(),
                    details={"cancelled_queued": cancelled_queued, **pose_details},
                )

            assert active is not None
            return self._record_switch_result(
                WorkspaceSwitchResult(
                    ok=True,
                    state="ACTIVE",
                    workspace_gen=ws_gen,
                    cancel_confirmed=True,
                    physical_stop_confirmed=False,
                    bounds_committed=True,
                    motion_enabled=True,
                    error_code="NONE",
                    reason="工作区切换成功，已重锁实测姿态并仅接受新请求",
                    active_workspace=active,
                    requested_workspace=resolved.to_dict(),
                    details={"cancelled_queued": cancelled_queued, **pose_details},
                )
            )
        finally:
            with self._ws_switch_cond:
                self._ws_switch_active = False
                self._ws_switch_owner_tid = None
                self._ws_switch_cond.notify_all()

    def set_enabled(self, enabled: bool) -> bool:
        if not enabled:
            self._cancel_traj_evt.set()
            self._cmd_queue.cancel_motion(reason="disable")
        return self._enqueue({"type": "enable", "enabled": bool(enabled)})

    def switch_mode(self, mode: str) -> bool:
        self._cancel_traj_evt.set()
        self._cmd_queue.cancel_motion(reason="switch_mode")
        return self._enqueue({"type": "switch_mode", "mode": str(mode).lower()})

    def send_joint_target(
        self,
        joints_deg: Optional[Sequence[float]] = None,
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait_done: bool = False,
        on_done: Optional[Callable[[bool], None]] = None,
        *,
        action_id: Optional[str] = None,
        workspace_gen: Optional[int] = None,
    ) -> bool:
        """通道 A：单点 / 键盘微调 / 滑块 / 回零 / 仅调夹爪（满队列或非法输入时显式返回 False，不洗白布尔值）。"""
        clean_joints: Optional[List[float]] = None
        if joints_deg is not None:
            clean_joints = _coerce_finite_joints6(joints_deg)
            if clean_joints is None:
                with self._lock:
                    self._telemetry.status_msg = "单点运动拒绝：原始关节角非法或含布尔/非有限值"
                return False
        clean_gripper: Optional[float] = None
        if gripper is not None:
            clean_gripper = _coerce_finite_scalar(gripper)
            if clean_gripper is None:
                with self._lock:
                    self._telemetry.status_msg = "单点运动拒绝：夹爪参数非法"
                return False
        clean_speed: Optional[float] = None
        if speed is not None:
            clean_speed = _coerce_finite_scalar(speed)
            if clean_speed is None:
                with self._lock:
                    self._telemetry.status_msg = "单点运动拒绝：速度参数非法"
                return False
        ok, _ = self._cmd_queue.enqueue_normal(
            "move_target",
            {
                "joints_deg": clean_joints,
                "gripper": clean_gripper,
                "speed": clean_speed,
                "wait_done": bool(wait_done or on_done is not None),
            },
            on_done=on_done,
            cancel_value=False,
            action_id=action_id,
            expected_workspace_gen=workspace_gen,
        )
        return ok

    def stream_joint_path(
        self,
        q_path_deg: List[List[float]],
        gripper_end: Optional[float] = None,
        speed: Optional[float] = None,
        on_done: Optional[Callable[[bool], None]] = None,
        *,
        action_id: Optional[str] = None,
        workspace_gen: Optional[int] = None,
    ) -> bool:
        """通道 B：MoveL / Arch 密集路径 100 Hz 无阻塞纯 MIT 流控（满队列或非法输入时显式返回 False，不洗白布尔值）。"""
        clean_path = _coerce_finite_path_deg(q_path_deg)
        if clean_path is None:
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：原始路径非法或含布尔/非有限关节角"
            return False
        clean_gripper: Optional[float] = None
        if gripper_end is not None:
            clean_gripper = _coerce_finite_scalar(gripper_end)
            if clean_gripper is None:
                with self._lock:
                    self._telemetry.status_msg = "轨迹流控拒绝：末端夹爪参数非法"
                return False
        clean_speed: Optional[float] = None
        if speed is not None:
            clean_speed = _coerce_finite_scalar(speed)
            if clean_speed is None:
                with self._lock:
                    self._telemetry.status_msg = "轨迹流控拒绝：速度参数非法"
                return False
        ok, _ = self._cmd_queue.enqueue_normal(
            "stream_path",
            {
                "q_path_deg": clean_path,
                "gripper_end": clean_gripper,
                "speed": clean_speed,
            },
            on_done=on_done,
            cancel_value=False,
            action_id=action_id,
            expected_workspace_gen=workspace_gen,
        )
        return ok

    def run_custom_task(
        self,
        fn: Callable[[Any, "RealRobotController"], None],
        *,
        on_done: Optional[Callable[[bool], None]] = None,
        action_id: Optional[str] = None,
        workspace_gen: Optional[int] = None,
    ) -> bool:
        ok, _ = self._cmd_queue.enqueue_normal(
            "custom_task",
            {"fn": fn},
            on_done=on_done,
            cancel_value=False,
            action_id=action_id,
            expected_workspace_gen=workspace_gen,
        )
        return ok

    # ------------------------------------------------------------------
    # 内部状态刷新与双通道执行实现
    # ------------------------------------------------------------------
    def _update_fk_fields(self, q_rad: Sequence[float]) -> Tuple[List[float], List[float], List[float]]:
        self._ensure_fk()
        return update_fk_fields(self._fk_model, self._fk_data, q_rad)

    def _poll_once(self, include_pose: bool = True) -> Any:
        """读取最新关节遥测；流控热循环内可设 include_pose=False 避免冗余 FK 开销。"""
        if self._robot is None:
            return None
        st = self._robot.get_robot_state("all")
        if st is None:
            return None
        raw_angles = getattr(st, "angles", None)
        raw_vels = getattr(st, "velocities", None)
        dev_ts = getattr(st, "timestamp", None)
        host_perf = float(self._mono_clock())
        host_wall = float(self._wall_clock())

        angles_valid = False
        q_rad_tuple: Optional[Tuple[float, ...]] = None
        v_deg_tuple: Optional[Tuple[float, ...]] = None
        raw_a_rad = _coerce_finite_joints6(raw_angles)
        if raw_a_rad is not None:
            q_rad_tuple = tuple(raw_a_rad)
            angles_valid = True
        try:
            if raw_vels is not None and np.shape(raw_vels) in ((6,), (7,)):
                v6 = _coerce_finite_joints6(list(raw_vels[:6]))
                if v6 is not None:
                    v_deg_tuple = tuple(float(x) for x in np.rad2deg(v6))
        except (TypeError, ValueError, OverflowError):
            v_deg_tuple = None

        if not angles_valid or q_rad_tuple is None:
            with self._lock:
                self._feedback_seq += 1
                self._last_feedback = FeedbackSample(
                    session_id=self._session_id,
                    seq=self._feedback_seq,
                    host_perf_t=host_perf,
                    host_wall_t=host_wall,
                    device_timestamp=dev_ts,
                    angles_rad=None,
                    velocities_deg_s=v_deg_tuple,
                    raw_valid=False,
                    source="sdk_poll",
                )
            return st

        q_rad = list(q_rad_tuple)
        q_deg = [float(a) for a in np.rad2deg(q_rad)]
        v_deg = list(v_deg_tuple) if v_deg_tuple is not None else [0.0] * 6
        tau = [float(x) for x in st.torques[:6]] if st.torques else [0.0] * 6
        kps = [float(x) for x in st.kps[:7]] if st.kps else list(self._kp7)
        kds = [float(x) for x in st.kds[:7]] if st.kds else list(self._kd7)
        temps = [float(x) for x in st.temperatures[:7]] if st.temperatures else [0.0] * 7
        grip = float(st.gripper)

        tool_pos = self._telemetry.tool_pos
        tool_rpy = self._telemetry.tool_rpy_deg
        if include_pose:
            try:
                pose = self._robot.get_pose()
                if pose is not None:
                    tool_pos = pose["position"].tolist()
                    tool_rpy = np.rad2deg(pose["euler_xyz"]).tolist()
            except Exception:
                pass

        grasp_pos, link6_pos, link6_xmat = self._update_fk_fields(q_rad)

        dev_ts_f = _coerce_finite_scalar(dev_ts)
        with self._lock:
            self._feedback_seq += 1
            self._last_feedback = FeedbackSample(
                session_id=self._session_id,
                seq=self._feedback_seq,
                host_perf_t=host_perf,
                host_wall_t=host_wall,
                device_timestamp=dev_ts,
                angles_rad=q_rad_tuple,
                velocities_deg_s=v_deg_tuple,
                raw_valid=True,
                source="sdk_poll",
            )
            if dev_ts_f is not None and np.isfinite(host_wall) and dev_ts_f <= host_wall:
                if self._latest_valid_dev_ts is None or dev_ts_f > self._latest_valid_dev_ts:
                    self._latest_valid_dev_ts = dev_ts_f
            self._telemetry.angles_deg = q_deg
            self._telemetry.velocities_deg_s = v_deg
            self._telemetry.torques_nm = tau
            self._telemetry.kps = kps
            self._telemetry.kds = kds
            self._telemetry.temperatures_c = temps
            self._telemetry.gripper = grip
            self._telemetry.tool_pos = tool_pos
            self._telemetry.tool_rpy_deg = tool_rpy
            self._telemetry.grasp_pos = grasp_pos
            self._telemetry.link6_pos = link6_pos
            self._telemetry.link6_xmat = link6_xmat
            self._telemetry.timestamp = host_perf

        return st

    def _dispatch_motion(self, cmd, send, *args, force_gen=None,
                         allow_during_workspace_block: bool = False,
                         expected_ws_gen: Optional[int] = None, **kwargs) -> bool:
        """Serialize the final validity check with cancel acknowledgement."""
        def invalid():
            if self._stop_evt.is_set():
                return True
            if cmd is not None and self._cmd_queue.is_cancelled(cmd):
                return True
            if force_gen is not None and self._force_stop_gen != force_gen:
                return True
            if expected_ws_gen is not None and self._cmd_queue.workspace_gen != expected_ws_gen:
                return True
            if not allow_during_workspace_block:
                if self._workspace_state == "SWITCHING":
                    return True
                if (cmd is None or cmd.cmd_type in MOTION_COMMAND_TYPES) and self._cmd_queue.motion_blocked:
                    return True
            return False

        with self._send_gate:
            if invalid():
                return False
            result = send(*args, **kwargs)
            return result is not False and not invalid()

    def _is_motion_aborted(self, cmd: Optional[QueuedCommand]) -> bool:
        if self._stop_evt.is_set():
            return True
        if cmd is not None:
            return self._cmd_queue.is_cancelled(cmd)
        return self._cancel_traj_evt.is_set()

    def _send_latched_gripper_only(
        self,
        grip_val: float,
        speed: float,
        *,
        cmd: Optional[QueuedCommand] = None,
        allow_during_workspace_block: bool = False,
        expected_ws_gen: Optional[int] = None,
    ) -> bool:
        """
        核心修复：仅调夹爪时，绝不调用 SDK `move_gripper()`（它会把 6 轴 pos_ref 覆写成已下垂的当前角并清零 t_ref）。
        始终携带锁存的期望目标角 `_latched_target_deg` + 完整重力前馈力矩 `tau_ff` 一起发帧，彻底杜绝 -Z 下坠！
        返回是否实际下发成功（设备缺失、已中止、显式拒绝或发送异常均返回 False）。
        """
        if self._robot is None or self._stop_evt.is_set() or (cmd is not None and self._is_motion_aborted(cmd)):
            return False
        g_val = _coerce_finite_scalar(grip_val)
        spd_val = _coerce_finite_scalar(speed)
        if g_val is None or spd_val is None:
            return False
        g_clamped = float(np.clip(g_val, 0.0, 1000.0))
        q_hold_deg = self.get_latched_target_deg()
        tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_hold_deg))
        with self._lock:
            kp7 = list(self._kp7)
            kd7 = list(self._kd7)
            g_spd = float(self._gripper_speed)
        res = self._dispatch_motion(
            cmd, self._robot.set_robot_state,
            allow_during_workspace_block=allow_during_workspace_block,
            expected_ws_gen=expected_ws_gen,
            target_joints=q_hold_deg,
            gripper_value=g_clamped,
            joint_format="deg",
            speed=max(15.0, float(spd_val)),
            gripper_speed=g_spd,
            wait_for_completion=False,
            use_interpolation=True,
            kp=kp7,
            kd=kd7,
            torque=tau_ff,
            vel_ref=[0.0] * 7,
        )
        return res is not False

    def _execute_firmware_move(
        self,
        q_target_deg: Sequence[float],
        gripper: Optional[float],
        speed: float,
        wait_done: bool = True,
        cmd: Optional[QueuedCommand] = None,
    ) -> bool:
        """
        单点 / MoveJ / 回零 / 预设位 / 停泊统一执行入口：
          - 原始关节角严禁裁剪：最终发送前统一检查硬软限、活跃工作区围栏与桌高净空，任何非法/越界输入直接拒绝；
          - MIT 模式下跨度 >= 2.0°（或 wait_done=True 且 >= 1.2°）自动走 **100 Hz 7 段限加加速度 S 曲线柔顺缓启**，
            彻底消除高速启动时固件线性插值初速度阶跃导致的卡顿与甩抖！
          - 微小步进 (< 2.0° 键盘/滑块微调) 或非 MIT 模式走单帧即时响应。
        """
        if self._robot is None or self._stop_evt.is_set() or (cmd is not None and self._is_motion_aborted(cmd)):
            return False
        q_raw = _coerce_finite_joints6(q_target_deg)
        if q_raw is None:
            with self._lock:
                self._telemetry.status_msg = "固件单点拒绝：原始关节角非法或含布尔/非有限值（不裁剪）"
            return False
        speed_val = _coerce_finite_scalar(speed)
        if speed_val is None:
            with self._lock:
                self._telemetry.status_msg = "固件单点拒绝：速度参数非法"
            return False
        safe_spd = float(np.clip(speed_val, 5.0, self.safety.real_max_speed))
        g_clamped: Optional[float] = None
        if gripper is not None:
            g_val = _coerce_finite_scalar(gripper)
            if g_val is None:
                with self._lock:
                    self._telemetry.status_msg = "固件单点拒绝：夹爪参数非法"
                return False
            g_clamped = float(np.clip(g_val, 0.0, 1000.0))

        ws_gen0 = self._cmd_queue.workspace_gen
        if not self._joints_within_soft_limits_deg(q_raw):
            with self._lock:
                self._telemetry.status_msg = "固件单点拒绝：原始关节角超出软限（不裁剪）"
            return False
        pose_ok, pose_reason, _ = self._evaluate_pose_under_active_workspace(np.deg2rad(q_raw))
        if not pose_ok:
            with self._lock:
                self._telemetry.status_msg = f"固件单点拒绝：目标姿态不合规（{pose_reason}）"
            return False

        park_target = _coerce_finite_joints6(self.safety.safe_park_joints_deg)
        park = bool(wait_done and park_target is not None and np.array_equal(q_raw, park_target))

        # 判断当前与目标跨度：非微调且在 MIT 模式下统一改走 7 段限加加速度 S 曲线柔顺缓启！
        fast_now = self.read_fast_cached_state()
        if self._is_motion_aborted(cmd) or self._cmd_queue.workspace_gen != ws_gen0:
            return False
        with self._lock:
            mode_now = self._telemetry.control_mode
        cur_deg_valid = _coerce_finite_joints6(fast_now[0]) if fast_now is not None else None
        if mode_now == "MIT" and callable(getattr(self._robot, "send_mit_command", None)):
            if cur_deg_valid is None:
                # 无法确认当前真实关节角时不得用旧遥测判定微步跳过流控核验
                sent = self._execute_stream_path([q_raw], gripper_end=g_clamped, speed=safe_spd, cmd=cmd)
                if not sent or not park:
                    return sent
                return self._confirm_park(q_raw, cmd, timeout_s=1.5)
            max_span_deg = float(np.max(np.abs(np.asarray(q_raw, dtype=np.float64) - np.asarray(cur_deg_valid, dtype=np.float64))))
            min_scurve_deg = 1.2 if wait_done else 2.2
            if max_span_deg >= min_scurve_deg:
                sent = self._execute_stream_path([q_raw], gripper_end=g_clamped, speed=safe_spd, cmd=cmd)
                if not sent or not park:
                    return sent
                return self._confirm_park(q_raw, cmd, timeout_s=1.5)
        else:
            if cur_deg_valid is None:
                cur_deg_valid = _coerce_finite_joints6(self.get_telemetry().angles_deg)
            max_span_deg = (
                float(np.max(np.abs(np.asarray(q_raw, dtype=np.float64) - np.asarray(cur_deg_valid, dtype=np.float64))))
                if cur_deg_valid is not None
                else 30.0
            )

        if g_clamped is not None:
            if not self._takeover_gripper_control(
                cmd,
                reason="move_with_gripper",
                force_msg="组合运动夹爪目标覆盖压触抓取",
            ):
                return False

        # 最终发送前复核硬软限、活跃工作区围栏与桌高净空（原始目标不裁剪）
        if self._is_motion_aborted(cmd) or self._cmd_queue.workspace_gen != ws_gen0:
            return False
        if not self._joints_within_soft_limits_deg(q_raw):
            with self._lock:
                self._telemetry.status_msg = "固件单点拒绝：发送前复核超出软限（不裁剪）"
            return False
        pose_ok_final, pose_reason_final, _ = self._evaluate_pose_under_active_workspace(np.deg2rad(q_raw))
        if not pose_ok_final:
            with self._lock:
                self._telemetry.status_msg = f"固件单点拒绝：发送前复核姿态不合规（{pose_reason_final}）"
            return False

        tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_raw))
        if len(tau_ff) < 6 or not np.isfinite(np.asarray(tau_ff[:6], dtype=np.float64)).all():
            with self._lock:
                self._telemetry.status_msg = "固件单点拒绝：前馈力矩非有限"
            return False
        if self._is_motion_aborted(cmd) or self._cmd_queue.workspace_gen != ws_gen0:
            return False

        with self._lock:
            self._telemetry.traj_busy = bool(wait_done)
            kp7 = list(self._kp7)
            kd7 = list(self._kd7)
            g_use_raw = g_clamped if g_clamped is not None else self._telemetry.gripper
        g_use_f = _coerce_finite_scalar(g_use_raw)
        if g_use_f is None:
            with self._lock:
                self._telemetry.traj_busy = False
                self._telemetry.status_msg = "固件单点拒绝：夹爪状态非有限"
            return False
        g_use = float(np.clip(g_use_f, 0.0, 1000.0))

        send_fn = self._robot.set_robot_state

        def _send_firmware_state(**kwargs: Any) -> Any:
            with self._lock:
                self._firmware_move_in_flight = True
            return send_fn(**kwargs)

        self._motion_exec_idle_evt.clear()
        try:
            try:
                send_res = self._dispatch_motion(
                    cmd, _send_firmware_state,
                    expected_ws_gen=ws_gen0,
                    target_joints=q_raw,
                    gripper_value=g_use,
                    joint_format="deg",
                    speed=min(safe_spd, 20.0),
                    gripper_speed=120.0,
                    wait_for_completion=False,
                    use_interpolation=True,
                    kp=kp7,
                    kd=kd7,
                    torque=tau_ff,
                    vel_ref=[0.0] * 7,
                )
            except Exception:
                with self._lock:
                    self._telemetry.traj_busy = False
                raise
            if send_res is False:
                with self._lock:
                    self._telemetry.traj_busy = False
                return False

            # 仅在底层受理发送且尚未取消后更新锁存目标角，防止被拒/已取消目标污染后续夹爪帧
            with self._lock:
                if self._is_motion_aborted(cmd) or self._cmd_queue.workspace_gen != ws_gen0:
                    self._telemetry.traj_busy = False
                    return False
                self._latched_target_deg = list(q_raw)
                self._telemetry.target_angles_deg = list(q_raw)
                self._firmware_move_in_flight = True

            if not wait_done:
                return True

            # 20 Hz 轻量轮询等待到位（仅满足收敛条件才返回 True，自然超时返回 False）
            completed = False
            try:
                timeout_s = max(1.5, min(10.0, max_span_deg / max(6.0, safe_spd * 0.75) + 1.2))
                if park:
                    completed = self._confirm_park(q_raw, cmd, timeout_s)
                    if completed:
                        with self._lock:
                            self._firmware_move_in_flight = False
                    return completed
                t_start = time.perf_counter()
                settle_ticks = 0
                while time.perf_counter() - t_start < timeout_s:
                    if self._is_motion_aborted(cmd):
                        completed = False
                        break
                    self._poll_once(include_pose=False)
                    tel = self.get_telemetry()
                    err = float(np.max(np.abs(np.asarray(q_raw) - np.asarray(tel.angles_deg))))
                    vel = float(np.max(np.abs(np.asarray(tel.velocities_deg_s))))
                    if err <= 2.2 or (time.perf_counter() - t_start > 0.45 and err <= 4.0 and vel <= 2.0):
                        settle_ticks += 1
                        if settle_ticks >= 3:
                            completed = True
                            break
                    else:
                        settle_ticks = 0
                    time.sleep(0.045)
            finally:
                try:
                    if not park:
                        self._poll_once(include_pose=True)
                finally:
                    with self._lock:
                        if completed:
                            self._firmware_move_in_flight = False
                        self._telemetry.traj_busy = False
            return completed
        finally:
            self._motion_exec_idle_evt.set()

    def _read_fast_cached_state_with_sample(
        self,
    ) -> Tuple[
        Optional[Tuple[List[float], List[float], List[float], List[float], float]],
        Optional[FeedbackSample],
    ]:
        """读取 SDK 后台缓存或直接状态，并附带来源与时间戳的 FeedbackSample。"""
        if self._robot is None:
            return None, None
        js = None
        inferred_source = ""
        try:
            dev = getattr(self._robot, "_device", None)
            if dev is not None:
                js = getattr(dev, "joint_state", None)
                if js is not None:
                    inferred_source = "sdk_device_cache"
        except Exception:
            js = None
        if js is None:
            try:
                js = self._robot.get_robot_state("all")
                if js is not None:
                    inferred_source = "sdk_poll"
            except Exception:
                return None, None
        raw_a = getattr(js, "angles", None) if js is not None else None
        if js is None or raw_a is None:
            return None, None
        try:
            if len(raw_a) == 0:
                return None, None
        except TypeError:
            return None, None

        host_perf_f = _coerce_finite_scalar(self._mono_clock())
        host_wall_f = _coerce_finite_scalar(self._wall_clock())
        host_perf = float(host_perf_f) if host_perf_f is not None else float("nan")
        host_wall = float(host_wall_f) if host_wall_f is not None else float("nan")
        dev_ts = getattr(js, "timestamp", None)

        explicit_source = False
        raw_source: Any = None
        js_dict = getattr(js, "__dict__", None)
        if isinstance(js_dict, dict) and "source" in js_dict:
            explicit_source = True
            raw_source = js_dict["source"]
        else:
            slots = getattr(type(js), "__slots__", ())
            if isinstance(slots, str):
                slots = (slots,)
            if isinstance(slots, tuple) and "source" in slots:
                explicit_source = True
                raw_source = getattr(js, "source", None)
        if explicit_source:
            source = str(raw_source) if isinstance(raw_source, str) else ""
        else:
            source = inferred_source

        raw_a_rad = _coerce_finite_joints6(raw_a)
        angles_valid = raw_a_rad is not None
        if raw_a_rad is not None:
            q_deg = [float(a) for a in np.rad2deg(raw_a_rad)]
        else:
            q_deg = [float("nan")] * 6

        raw_v = getattr(js, "velocities", None)
        v_deg_tuple: Optional[Tuple[float, ...]] = None
        try:
            if raw_v is not None and len(raw_v) > 0:
                v_deg = [float(v) for v in np.rad2deg(raw_v[:6])]
                if len(raw_v) >= 6:
                    v6 = _coerce_finite_joints6(list(raw_v[:6]))
                    if v6 is not None:
                        v_deg_tuple = tuple(float(v) for v in np.rad2deg(v6))
            else:
                v_deg = [0.0] * 6
        except Exception:
            v_deg = [0.0] * 6

        raw_tau = getattr(js, "torques", None)
        try:
            tau = (
                [float(x) for x in raw_tau[:6]]
                if raw_tau is not None and len(raw_tau) > 0
                else [0.0] * 6
            )
        except Exception:
            tau = [0.0] * 6

        raw_temp = getattr(js, "temperatures", None)
        try:
            temps = (
                [float(x) for x in raw_temp[:7]]
                if raw_temp is not None and len(raw_temp) > 0
                else [0.0] * 7
            )
        except Exception:
            temps = [0.0] * 7

        raw_g = getattr(js, "gripper", None)
        g_val = _coerce_finite_scalar(raw_g)
        grip = float(g_val) if g_val is not None else float("nan")

        with self._lock:
            sid = self._session_id
            seq = self._feedback_seq + 1
        sample = FeedbackSample(
            session_id=sid,
            seq=seq,
            host_perf_t=host_perf,
            host_wall_t=host_wall,
            device_timestamp=dev_ts,
            angles_rad=tuple(raw_a_rad) if raw_a_rad is not None else None,
            velocities_deg_s=v_deg_tuple,
            raw_valid=angles_valid,
            source=source,
        )
        return (q_deg, v_deg, tau, temps, grip), sample

    def read_fast_cached_state(self) -> Optional[Tuple[List[float], List[float], List[float], List[float], float]]:
        """
        零串口阻塞读取 SDK 后台 200 Hz 缓存的实时状态：
        返回 (angles_deg[6], velocities_deg_s[6], torques_nm[6], temperatures_c[7], gripper)。
        """
        fast, sample = self._read_fast_cached_state_with_sample()
        prev_seq = getattr(self._fast_read_tls, "seq", 0)
        self._fast_read_tls.seq = prev_seq + 1
        self._fast_read_tls.last_tuple = fast
        self._fast_read_tls.last_sample = sample
        return fast

    def _validate_stream_feedback_sample(
        self,
        sample: Optional[FeedbackSample],
    ) -> Tuple[bool, str, str]:
        """严格校验 MIT 流控入口实时反馈：拒绝缺失、非法、未知来源、无时间戳、未来、过期、切换前及乱序样本。"""
        if sample is None or not isinstance(sample, FeedbackSample):
            return False, "FEEDBACK_SOURCE_UNKNOWN", "实时反馈来源或时序未知，禁止进入 MIT 流控"
        if not sample.raw_valid or sample.angles_rad is None or _coerce_finite_joints6(sample.angles_rad) is None:
            return False, "FEEDBACK_INVALID", "实时反馈关节角非法或非有限，禁止进入 MIT 流控"
        if sample.source not in ("sdk_poll", "sdk_device_cache"):
            return False, "FEEDBACK_SOURCE_INVALID", f"实时反馈来源不受信任 ({sample.source!r})，禁止进入 MIT 流控"
        with self._lock:
            expected_sid = self._session_id
            latest_dev_ts = self._latest_valid_dev_ts
            post_sw_pre_ts = self._post_switch_pre_dev_ts
            post_sw_confirmed_ts = self._post_switch_confirmed_dev_ts
            max_age_s = self._post_switch_feedback_max_age_s
        if sample.session_id != expected_sid:
            return False, "FEEDBACK_STALE_SESSION", "实时反馈属于旧会话，禁止进入 MIT 流控"
        dev_ts = _coerce_finite_scalar(sample.device_timestamp)
        if dev_ts is None:
            return False, "FEEDBACK_TIMESTAMP_MISSING", "实时反馈缺少有效设备时间戳，禁止进入 MIT 流控"
        now_wall = _coerce_finite_scalar(self._wall_clock())
        if now_wall is None:
            return False, "FEEDBACK_CLOCK_INVALID", "本地时钟非法，禁止进入 MIT 流控"
        if dev_ts > now_wall:
            return False, "FEEDBACK_FUTURE", "实时反馈设备时间戳晚于当前时钟，禁止进入 MIT 流控"
        age_s = now_wall - dev_ts
        if age_s > max_age_s:
            return False, "FEEDBACK_STALE", f"实时反馈已过期 ({age_s:.3f}s > {max_age_s:.3f}s)，禁止进入 MIT 流控"
        if post_sw_pre_ts is not None and dev_ts <= post_sw_pre_ts:
            return False, "FEEDBACK_PRE_SWITCH", "实时反馈仍为工作区切换前旧样本，禁止进入 MIT 流控"
        if post_sw_confirmed_ts is not None and dev_ts < post_sw_confirmed_ts:
            return False, "FEEDBACK_PRE_SWITCH", "实时反馈早于工作区切换确认样本，禁止进入 MIT 流控"
        if latest_dev_ts is not None and dev_ts < latest_dev_ts:
            return False, "FEEDBACK_OUT_OF_ORDER", "实时反馈时间戳回退，禁止进入 MIT 流控"
        return True, "NONE", ""

    def _joints_within_soft_limits_deg(self, q_deg: Sequence[float]) -> bool:
        q_arr = np.asarray(q_deg, dtype=np.float64)
        soft_min = np.asarray(self.safety.soft_min_deg, dtype=np.float64)
        soft_max = np.asarray(self.safety.soft_max_deg, dtype=np.float64)
        if q_arr.shape != (6,) or soft_min.shape != (6,) or soft_max.shape != (6,):
            return False
        if not (np.isfinite(q_arr).all() and np.isfinite(soft_min).all() and np.isfinite(soft_max).all()):
            return False
        return bool(np.all(q_arr >= soft_min) and np.all(q_arr <= soft_max))

    def _joints_within_soft_limits_rad(self, q_rad: Sequence[float]) -> bool:
        q_arr = np.asarray(q_rad, dtype=np.float64)
        soft_min = np.asarray(self.safety.soft_min_rad, dtype=np.float64)
        soft_max = np.asarray(self.safety.soft_max_rad, dtype=np.float64)
        if q_arr.shape != (6,) or soft_min.shape != (6,) or soft_max.shape != (6,):
            return False
        if not (np.isfinite(q_arr).all() and np.isfinite(soft_min).all() and np.isfinite(soft_max).all()):
            return False
        return bool(np.all(q_arr >= soft_min) and np.all(q_arr <= soft_max))

    def _evaluate_pose_under_active_workspace(
        self,
        q_rad: Sequence[float],
    ) -> Tuple[bool, str, Dict[str, Any]]:
        try:
            self._ensure_fk()
            with self._lock:
                s = self.safety.get_workspace_snapshot()
            bounds = WorkspaceBounds(
                s["workspace_id"],
                s["label"],
                s["x_min"],
                s["x_max"],
                s["y_min"],
                s["y_max"],
                s["z_table_m"],
                s["z_clearance_m"],
            )
            with self._scene_lock:
                ok, reason, details = self.safety.evaluate_pose_under_workspace(
                    self._fk_model,
                    self._fk_data,
                    q_rad,
                    bounds,
                )
            return bool(ok), str(reason), dict(details or {})
        except Exception as exc:
            return False, f"工作区姿态核验异常: {exc}", {}

    def _execute_stream_path(
        self,
        q_path_deg: List[List[float]],
        gripper_end: Optional[float],
        speed: float,
        cmd: Optional[QueuedCommand] = None,
    ) -> bool:
        """
        V5.2 统一 100 Hz 7 段限加加速度 S 曲线柔顺缓启 MIT 流控（统一接管 MoveJ / MoveL / Arch / 回零 / 预设 / 路点）：
          - 严格限制 (v_max, a_max=1.4 rad/s², j_max=4.5 rad/s³) 三重物理上限：高速移动时起步柔和脱粘，零冲击零甩抖；
          - 从实时缓存真实位置零跳变起算，动态前馈（摩擦 + 惯量）在起步前 0.18s 柔和淡入，重力前馈全程 100% 保持防下坠；
          - 100% 走原厂标准 `send_mit_command` + `MitParams` 接口，不修改原厂 SDK/固件。
        """
        if self._robot is None or self._stop_evt.is_set() or (cmd is not None and self._is_motion_aborted(cmd)):
            return False
        if not isinstance(q_path_deg, (list, tuple, np.ndarray)):
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：路径参数类型非法"
            return False
        if isinstance(q_path_deg, np.ndarray):
            if q_path_deg.dtype == bool or q_path_deg.ndim != 2 or q_path_deg.shape[1] != 6:
                with self._lock:
                    self._telemetry.status_msg = "轨迹流控拒绝：路径数组维度或类型非法"
                return False

        with self._lock:
            mode_now = self._telemetry.control_mode
        if mode_now != "MIT" or not callable(getattr(self._robot, "send_mit_command", None)):
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：非 MIT 模式或设备不支持 send_mit_command，禁止降级至末点"
            return False

        if len(q_path_deg) == 0:
            return True

        speed_val = _coerce_finite_scalar(speed)
        if speed_val is None:
            return False

        if gripper_end is not None and _coerce_finite_scalar(gripper_end) is None:
            return False

        ws_gen0 = self._cmd_queue.workspace_gen

        def _stream_aborted() -> bool:
            if self._is_motion_aborted(cmd):
                return True
            if self._cmd_queue.workspace_gen != ws_gen0:
                return True
            return False

        # 严格校验原始路径每一点（拒绝非有限/错误维度/硬软限越界/五点净空与围栏违例，绝不静默裁剪）
        raw_path_deg: List[List[float]] = []
        for row in q_path_deg:
            if _stream_aborted():
                return False
            q_row = _coerce_finite_joints6(row)
            if q_row is None:
                with self._lock:
                    self._telemetry.status_msg = "轨迹流控拒绝：原始路径包含非有限或非法关节角"
                return False
            if not self._joints_within_soft_limits_deg(q_row):
                with self._lock:
                    self._telemetry.status_msg = "轨迹流控拒绝：原始路径超出关节软限（不裁剪）"
                return False
            pose_ok, pose_reason, _ = self._evaluate_pose_under_active_workspace(np.deg2rad(q_row))
            if not pose_ok:
                with self._lock:
                    self._telemetry.status_msg = f"轨迹流控拒绝：原始路径姿态不合规（{pose_reason}）"
                return False
            raw_path_deg.append(q_row)

        fast_seq_before = getattr(self._fast_read_tls, "seq", 0)
        fast0 = self.read_fast_cached_state()
        if _stream_aborted():
            return False
        if fast0 is None:
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：实时状态不可读（禁止回退旧遥测）"
            return False
        fast_seq_after = getattr(self._fast_read_tls, "seq", 0)
        fast_sample = (
            getattr(self._fast_read_tls, "last_sample", None)
            if (fast_seq_after != fast_seq_before and fast0 is getattr(self._fast_read_tls, "last_tuple", None))
            else None
        )
        fb_ok, _, fb_reason = self._validate_stream_feedback_sample(fast_sample)
        if not fb_ok:
            with self._lock:
                self._telemetry.status_msg = f"轨迹流控拒绝：{fb_reason}"
            return False
        assert fast_sample is not None
        dev_ts0 = _coerce_finite_scalar(fast_sample.device_timestamp)
        if dev_ts0 is not None:
            with self._lock:
                if self._latest_valid_dev_ts is None or dev_ts0 > self._latest_valid_dev_ts:
                    self._latest_valid_dev_ts = dev_ts0

        cur_raw = list(fast0[0])
        g_cur_raw = fast0[4]

        cur_deg = _coerce_finite_joints6(cur_raw)
        if cur_deg is None:
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：实测起点包含非有限或非法关节角"
            return False
        if not self._joints_within_soft_limits_deg(cur_deg):
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：实测起点超出关节软限（不裁剪）"
            return False
        start_ok, start_reason, _ = self._evaluate_pose_under_active_workspace(np.deg2rad(cur_deg))
        if not start_ok:
            with self._lock:
                self._telemetry.status_msg = f"轨迹流控拒绝：实测起点姿态不合规（{start_reason}）"
            return False

        g_cur = _coerce_finite_scalar(g_cur_raw)
        if g_cur is None:
            return False

        if _stream_aborted():
            return False

        pts_deg = np.vstack([np.asarray(cur_deg, dtype=np.float64), np.asarray(raw_path_deg, dtype=np.float64)])
        pts_rad = np.deg2rad(pts_deg)
        total_deg = float(np.sum(np.max(np.abs(np.diff(pts_deg, axis=0)), axis=1)))
        if total_deg < 0.35:
            if _stream_aborted():
                return False
            if gripper_end is not None:
                if not self._takeover_gripper_control(
                    cmd,
                    reason="stream_path_gripper_end",
                    force_msg="轨迹末端夹爪动作覆盖压触抓取",
                ):
                    return False
                if _stream_aborted():
                    return False
                return self._send_latched_gripper_only(gripper_end, speed_val, cmd=cmd, expected_ws_gen=ws_gen0)
            return True

        from alicia_m_sdk import MitParams

        v_max_rad = user_speed_to_rad_s(speed_val, min_rad_s=0.12, max_rad_s=1.25)
        traj = MultiAxisSCurveTrajectory(
            pts_rad,
            v_max_rad_s=v_max_rad,
            a_max_rad_s2=self._soft_start_a_max,
            j_max_rad_s3=self._soft_start_j_max,
        )
        if not np.isfinite(traj.duration) or traj.duration < 0.0:
            with self._lock:
                self._telemetry.status_msg = "轨迹流控拒绝：轨迹时长非法"
            return False
        dt = 0.010  # 100.0 Hz 精确节拍
        n_ticks = max(4, int(np.ceil(traj.duration / dt)))

        completed = True
        with self._lock:
            self._telemetry.traj_busy = True
        self._motion_exec_idle_evt.clear()
        try:
            with windows_high_res_timer():
                t_origin = time.perf_counter()
                for tick in range(1, n_ticks + 1):
                    if _stream_aborted():
                        completed = False
                        break
                    t_rel = min(traj.duration, tick * dt)
                    try:
                        q_raw_rad, vel_raw_rad_s, acc_raw_rad_s2 = traj.sample(t_rel)
                    except Exception as exc:
                        with self._lock:
                            self._telemetry.status_msg = f"轨迹流控拒绝：逐帧采样异常（{exc}）"
                        completed = False
                        break

                    # 逐帧在任何裁剪前严格检查实际 sample（拒绝非有限、硬/软限越界，不静默裁剪）
                    q_sample = _coerce_finite_joints6(q_raw_rad)
                    vel_sample = _coerce_finite_joints6(vel_raw_rad_s)
                    acc_sample = _coerce_finite_joints6(acc_raw_rad_s2)
                    if q_sample is None or vel_sample is None or acc_sample is None:
                        with self._lock:
                            self._telemetry.status_msg = "轨迹流控拒绝：逐帧采样包含非有限或非法值（不裁剪）"
                        completed = False
                        break

                    q_cmd_rad = np.asarray(q_sample, dtype=np.float64)
                    if not self._joints_within_soft_limits_rad(q_cmd_rad):
                        with self._lock:
                            self._telemetry.status_msg = "轨迹流控拒绝：逐帧采样关节角超出软限（不裁剪）"
                        completed = False
                        break

                    pose_ok, pose_reason, _ = self._evaluate_pose_under_active_workspace(q_cmd_rad)
                    if not pose_ok:
                        with self._lock:
                            self._telemetry.status_msg = f"轨迹流控拒绝：逐帧姿态不合规（{pose_reason}）"
                        completed = False
                        break

                    if _stream_aborted():
                        completed = False
                        break

                    q_cmd_deg = np.rad2deg(q_cmd_rad)
                    vel_rad_s = np.clip(np.asarray(vel_sample, dtype=np.float64), -1.35, 1.35)
                    acc_rad_s2 = np.clip(np.asarray(acc_sample, dtype=np.float64), -5.0, 5.0)

                    # 起步前 0.18s 柔和淡入动态前馈（静摩擦+惯量），重力前馈保持 100% 全额防下坠
                    dyn_ramp = min(1.0, t_rel / DEFAULT_FRICTION_RAMP_S)
                    tau_ff = self.compute_full_feedforward_torque_7(
                        q_cmd_rad,
                        dq_ref_rad=vel_rad_s * dyn_ramp,
                        ddq_ref_rad=acc_rad_s2 * dyn_ramp,
                    )
                    if len(tau_ff) < 6 or not np.isfinite(np.asarray(tau_ff[:6], dtype=np.float64)).all():
                        with self._lock:
                            self._telemetry.status_msg = "轨迹流控拒绝：前馈力矩非有限"
                        completed = False
                        break

                    with self._lock:
                        kp7 = list(self._kp7)
                        kd7 = list(self._kd7)
                        # Latch only after the guarded send succeeds.

                    # 若当前处于压触恒力抓取态 (HOLDING)，搬运全程同步 50 Hz 闭环保力 + CoP 防滑补力！
                    g_use_tick = float(g_cur)
                    kp7_use_tick = float(kp7[6])
                    if self._force_ctrl.state == "HOLDING":
                        if tick % 2 == 0:
                            fc_res = self._step_adaptive_gripper_once(dt=0.020, send_frame=False)
                            if fc_res is not None:
                                g_cur = float(fc_res[0])
                        g_use_tick = float(self._m7_last_sent_g if self._m7_last_sent_g is not None else self._force_ctrl.g_cmd)
                        kp7_use_tick = float(self._force_ctrl.kp7_cmd)

                    params = [
                        MitParams(
                            pos_ref=float(q_cmd_rad[i]),
                            vel_ref=float(vel_rad_s[i]),
                            t_ref=float(tau_ff[i]),
                            kp=float(kp7[i]),
                            kd=float(kd7[i]),
                        )
                        for i in range(6)
                    ]
                    params.append(
                        MitParams(
                            pos_ref=g_use_tick,
                            vel_ref=0.0,
                            t_ref=0.0,
                            kp=kp7_use_tick,
                            kd=float(kd7[6]),
                        )
                    )
                    if _stream_aborted():
                        completed = False
                        break
                    if not self._dispatch_motion(cmd, self._robot.send_mit_command, params, expected_ws_gen=ws_gen0):
                        completed = False
                        break
                    with self._lock:
                        if not _stream_aborted():
                            self._latched_target_deg = [float(x) for x in q_cmd_deg]
                            self._telemetry.target_angles_deg = list(self._latched_target_deg)

                    # 每 5 帧 (20 Hz) 零阻塞更新内存缓存至 UI 与数字孪生，并复核实时反馈有效性
                    if tick % 5 == 0:
                        fast_seq_before = getattr(self._fast_read_tls, "seq", 0)
                        fast = self.read_fast_cached_state()
                        if _stream_aborted():
                            completed = False
                            break
                        if fast is None:
                            with self._lock:
                                if not _stream_aborted():
                                    self._telemetry.status_msg = f"轨迹流控中止（第 {tick} 帧）：实时状态不可读"
                            completed = False
                            break
                        fast_seq_after = getattr(self._fast_read_tls, "seq", 0)
                        fast_sample = (
                            getattr(self._fast_read_tls, "last_sample", None)
                            if (
                                fast_seq_after != fast_seq_before
                                and fast is getattr(self._fast_read_tls, "last_tuple", None)
                            )
                            else None
                        )
                        fb_ok, _, fb_reason = self._validate_stream_feedback_sample(fast_sample)
                        if not fb_ok:
                            with self._lock:
                                if not _stream_aborted():
                                    self._telemetry.status_msg = f"轨迹流控中止（第 {tick} 帧）：{fb_reason}"
                            completed = False
                            break
                        assert fast_sample is not None
                        q_d, v_d, tau_r, temp_r, g_r = fast
                        if _coerce_finite_joints6(q_d) is None:
                            with self._lock:
                                if not _stream_aborted():
                                    self._telemetry.status_msg = (
                                        f"轨迹流控中止（第 {tick} 帧）：实测状态包含非有限或非法关节角"
                                    )
                            completed = False
                            break
                        dev_ts = _coerce_finite_scalar(fast_sample.device_timestamp)
                        with self._lock:
                            if dev_ts is not None and (
                                self._latest_valid_dev_ts is None or dev_ts > self._latest_valid_dev_ts
                            ):
                                self._latest_valid_dev_ts = dev_ts
                            self._telemetry.angles_deg = q_d
                            self._telemetry.velocities_deg_s = v_d
                            self._telemetry.torques_nm = tau_r
                            self._telemetry.temperatures_c = temp_r
                            self._telemetry.gripper = g_r
                            self._telemetry.timestamp = float(self._mono_clock())

                    precise_wait_until(t_origin + tick * dt)

            if completed and _stream_aborted():
                completed = False
            if completed:
                q_end_deg = [float(x) for x in pts_deg[-1]]
                with self._lock:
                    if not _stream_aborted():
                        self._latched_target_deg = list(q_end_deg)
                        self._telemetry.target_angles_deg = list(q_end_deg)
                if gripper_end is not None:
                    if not self._takeover_gripper_control(
                        cmd,
                        reason="stream_path_gripper_end",
                        force_msg="轨迹末端夹爪动作覆盖压触抓取",
                    ) or _stream_aborted():
                        completed = False
                    else:
                        completed = self._send_latched_gripper_only(gripper_end, speed_val, cmd=cmd, expected_ws_gen=ws_gen0)
                        if completed:
                            deadline = time.perf_counter() + 0.30
                            while time.perf_counter() < deadline:
                                if _stream_aborted():
                                    completed = False
                                    break
                                time.sleep(min(0.02, max(0.0, deadline - time.perf_counter())))
                elif self._force_ctrl.state == "HOLDING":
                    # 搬运完毕继续交由主循环 50 Hz 压触恒力接管，不覆写夹爪开合度
                    pass
                else:
                    completed = self._send_latched_gripper_only(g_cur, speed_val, cmd=cmd, expected_ws_gen=ws_gen0)
                self._poll_once(include_pose=True)
                if _stream_aborted():
                    completed = False
        finally:
            with self._lock:
                self._telemetry.traj_busy = False
            self._motion_exec_idle_evt.set()
        return completed

    def _confirm_park(self, target, cmd, timeout_s: float) -> bool:
        """Require three consecutive post-send snapshots, including after MIT streaming."""
        # The installed Alicia-M SDK's device.py stamps JointState with time.time().
        # Poll time or a repeated cache entry cannot establish new feedback.
        last_stamp = time.time()
        deadline = time.perf_counter() + timeout_s
        settled = 0
        while time.perf_counter() < deadline and not self._is_motion_aborted(cmd):
            sample = self._poll_once(include_pose=False)
            now = time.time()
            if self._is_motion_aborted(cmd) or time.perf_counter() >= deadline:
                return False
            stamp = getattr(sample, "timestamp", None)
            # Freshness bound is local to confirmation, not a change to device settings.
            fresh = (isinstance(stamp, (int, float)) and last_stamp < stamp <= now
                     and now - stamp <= 0.1)
            if fresh:
                last_stamp = stamp
                angles = np.asarray(sample.angles)
                speeds = np.asarray(sample.velocities)
                valid = (angles.shape == (6,) and speeds.shape in ((6,), (7,))
                         and angles.dtype.kind in "iuf" and speeds.dtype.kind in "iuf"
                         and np.isfinite(angles).all() and np.isfinite(speeds[:6]).all())
                if (valid and np.max(np.abs(np.rad2deg(angles) - target)) <= 2.2
                        and np.max(np.abs(np.rad2deg(speeds[:6]))) <= 2.0):
                    settled += 1
                    if settled >= 3:
                        return True
                else:
                    settled = 0
            else:
                settled = 0
            time.sleep(0.045)
        return False

    def _safe_park(self, *, cmd: Optional[QueuedCommand] = None) -> bool:
        """
        执行既有安全停泊（不隐式发送 gripper=900.0，避免停泊触发自动松爪）。
        传入 shutdown 控制命令作为 cmd，使其不被 disconnect 前置取消标志误杀，但仍可被 estop/_stop_evt 中止。
        """
        if self._robot is None:
            return False
        with self._lock:
            self._last_park_executed = True
            self._last_park_confirmed = False
        try:
            ok = bool(
                self._execute_firmware_move(
                    self.safety.safe_park_joints_deg,
                    gripper=None,
                    speed=15.0,
                    wait_done=True,
                    cmd=cmd,
                )
            )
        except Exception:
            ok = False
        with self._lock:
            ok = ok and not self._is_motion_aborted(cmd)
            self._last_park_confirmed = ok
        return ok

    def _worker_loop(self, port: str, version: str, session_id: Optional[int] = None) -> None:
        my_session_id = self._session_id if session_id is None else int(session_id)
        local_robot = None
        if os.name == "nt":
            try:
                # THREAD_PRIORITY_ABOVE_NORMAL (1): 优先于普通 UI/ONNX 线程保证 100Hz 丝滑，同时不饿死相机取流
                ctypes.windll.kernel32.SetThreadPriority(ctypes.windll.kernel32.GetCurrentThread(), 1)
            except Exception:
                pass
        try:
            self._ensure_fk()
            import alicia_m_sdk
            robot = alicia_m_sdk.create_robot(port=port, version=version, extended_polling=True)
            local_robot = robot
            with self._lock:
                if self._session_id != my_session_id:
                    try:
                        local_robot.disconnect()
                    except Exception:
                        pass
                    return
                self._robot = robot

            ver = None
            try:
                ver = robot.get_robot_state("version")
            except Exception:
                pass

            self._poll_once(include_pose=True)
            mode_str = robot.control_mode.value.upper()
            cur_deg = self.get_telemetry().angles_deg

            with self._lock:
                self._latched_target_deg = list(cur_deg)
                self._telemetry.target_angles_deg = list(cur_deg)

            # 真机上电或重连后 M7 夹爪可能处于未使能态 (kp7=9.5 忽略开合指令)；先幂等使能全 7 电机
            if hasattr(robot, "enable_robot"):
                try:
                    robot.enable_robot()
                except Exception:
                    pass

            if mode_str == "MIT":
                kp0, kd0 = self.safety.sanitize_mit_gains(self._kp7, self._kd7)
                tau0 = self.compute_gravity_torque_7(np.deg2rad(cur_deg))
                robot.initialize_mit_gains(kp=kp0, kd=kd0, torque=tau0, vel_ref=[0.0] * 7, duration=0.4)

            with self._lock:
                self._telemetry.connected = True
                self._telemetry.enabled = True
                self._telemetry.control_mode = mode_str
                self._telemetry.port = port
                if ver is not None:
                    self._telemetry.serial_number = str(getattr(ver, "serial_number", ""))
                    self._telemetry.hw_version = str(getattr(ver, "hardware_version", ""))
                    self._telemetry.fw_version = str(getattr(ver, "firmware_version", ""))
                self._telemetry.status_msg = (
                    f"真机在线 {port} ({mode_str} | HW {self._telemetry.hw_version} | FW {self._telemetry.fw_version})"
                )
        except Exception as exc:
            self._connect_err = str(exc)
            self._settle_active_force_cmd(
                GripperForceStatus(state="SAFETY_STOP", message=f"控制器初始化失败: {exc}"),
                succeeded=False,
                reason="init_failed",
            )
            self._settle_active_release_cmd(False, reason="init_failed")
            self._cmd_queue.fail_all_pending(reason="init_failed", close_normal=True)
            if self._robot is not None:
                try:
                    self._robot.disconnect()
                except Exception:
                    pass
                self._robot = None
            with self._lock:
                self._telemetry.connected = False
                self._telemetry.traj_busy = False
            self._connect_done_evt.set()
            return

        self._connect_done_evt.set()

        t_prev = time.perf_counter()
        hz_acc = 0.0
        poll_cnt = 0
        try:
            while not self._stop_evt.is_set():
                t0 = time.perf_counter()

                while True:
                    qcmd = self._cmd_queue.pop_next()
                    if qcmd is None:
                        break
                    ctype = qcmd.cmd_type
                    cmd = qcmd.payload
                    if ctype == "shutdown":
                        self._wake_pending_sync_events()
                        self._settle_active_force_cmd(
                            GripperForceStatus(state="SAFETY_STOP", message="控制器关闭，中止自适应抓取"),
                            succeeded=False,
                            reason="shutdown",
                        )
                        self._settle_active_release_cmd(False, reason="shutdown")
                        self._force_ctrl.stop()
                        self._sync_force_telemetry(self._force_ctrl.get_status())
                        if cmd.get("park_first") and self._telemetry.enabled:
                            self._safe_park(cmd=qcmd)
                        self._stop_evt.set()
                        break
                    elif ctype == "workspace_sync":
                        evt = cmd.get("event")
                        try:
                            if cmd.get("session_id") == my_session_id:
                                self._poll_once(include_pose=False)
                        except Exception:
                            pass
                        finally:
                            if evt is not None:
                                evt.set()
                    elif ctype == "estop":
                        self._settle_active_force_cmd(
                            GripperForceStatus(state="SAFETY_STOP", message="急停中止自适应抓取"),
                            succeeded=False,
                            reason="estop",
                        )
                        self._settle_active_release_cmd(False, reason="estop")
                        self._force_ctrl.stop()
                        self._sync_force_telemetry(self._force_ctrl.get_status())
                        try:
                            self._poll_once(include_pose=False)
                            cur = self.get_telemetry()
                            with self._lock:
                                self._latched_target_deg = list(cur.angles_deg)
                                self._telemetry.target_angles_deg = list(cur.angles_deg)
                            g_estop = cur.gripper if _coerce_finite_scalar(cur.gripper) is not None else 1000.0
                            self._send_latched_gripper_only(
                                g_estop, speed=10.0, allow_during_workspace_block=True
                            )
                        except Exception:
                            pass
                    elif ctype == "adaptive_grasp_start":
                        with self._lock:
                            stop_gen_0 = self._force_stop_gen
                        if self._is_motion_aborted(qcmd):
                            self._cmd_queue.complete_command(
                                qcmd, qcmd.cancel_value, succeeded=False, reason="cancelled_before_exec"
                            )
                            continue
                        if not self._telemetry.enabled or self._robot is None:
                            st_fail = GripperForceStatus(
                                state="SAFETY_STOP",
                                message="机械臂未使能或设备未就绪，拒绝自适应抓取",
                            )
                            self._cmd_queue.complete_command(qcmd, st_fail, succeeded=False, reason="not_ready")
                            continue
                        if not self._takeover_gripper_control(
                            qcmd,
                            reason="superseded",
                            force_msg="被新的抓取指令取代",
                        ) or self._force_stop_gen != stop_gen_0:
                            self._cmd_queue.complete_command(
                                qcmd, qcmd.cancel_value, succeeded=False, reason="cancelled_during_handoff"
                            )
                            continue
                        fast_g = self.read_fast_cached_state()
                        g0 = float(fast_g[4]) if fast_g is not None else float(self.get_telemetry().gripper)
                        with self._lock:
                            if (
                                self._is_motion_aborted(qcmd)
                                or self._force_stop_gen != stop_gen_0
                                or not self._telemetry.enabled
                                or self._robot is None
                            ):
                                st0 = None
                            else:
                                st0 = self._force_ctrl.start_grasp(g0)
                                self._active_force_cmd = qcmd
                                self._force_on_done = qcmd.on_done
                                self._m7_last_sent_g = g0
                                self._last_force_tick_t = time.perf_counter()
                        if st0 is None:
                            self._cmd_queue.complete_command(
                                qcmd, qcmd.cancel_value, succeeded=False, reason="cancelled_during_prepare"
                            )
                            continue
                        self._sync_force_telemetry(st0)
                    elif ctype == "adaptive_grasp_release":
                        with self._lock:
                            stop_gen_0 = self._force_stop_gen
                        if self._is_motion_aborted(qcmd):
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_before_exec")
                            continue
                        if not self._telemetry.enabled or self._robot is None:
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="not_ready")
                            continue
                        if not self._takeover_gripper_control(
                            qcmd,
                            reason="released",
                            force_msg="切换至松爪释放",
                        ) or self._force_stop_gen != stop_gen_0:
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_during_handoff")
                            continue
                        fast_g = self.read_fast_cached_state()
                        g0 = float(fast_g[4]) if fast_g is not None else float(self.get_telemetry().gripper)
                        g_open = float(cmd.get("g_open", 950.0))
                        with self._lock:
                            if (
                                self._is_motion_aborted(qcmd)
                                or self._force_stop_gen != stop_gen_0
                                or not self._telemetry.enabled
                                or self._robot is None
                            ):
                                st0 = None
                            else:
                                st0 = self._force_ctrl.start_release(g0, g_open=g_open)
                                self._m7_last_sent_g = g0
                                self._last_force_tick_t = time.perf_counter()
                                if st0.state != "IDLE":
                                    self._active_release_cmd = qcmd
                        if st0 is None:
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_during_prepare")
                            continue
                        self._sync_force_telemetry(st0)
                        if st0.state == "IDLE":
                            # 已处于目标张开位：发一次锁存松爪帧确认后再结算本次释放（发帧前再次核对取消态）
                            if self._is_motion_aborted(qcmd) or self._force_stop_gen != stop_gen_0:
                                self._cmd_queue.complete_command(
                                    qcmd, False, succeeded=False, reason="cancelled_before_send"
                                )
                                continue
                            try:
                                sent_ok = self._send_latched_gripper_only(g_open, speed=20.0, cmd=qcmd)
                            except Exception as exc:
                                sent_ok = False
                                with self._lock:
                                    self._telemetry.gripper_force_msg = f"松爪发帧异常: {exc}"
                            self._cmd_queue.complete_command(qcmd, sent_ok, succeeded=sent_ok, reason="already_open")
                    elif ctype == "adaptive_grasp_stop":
                        self._settle_active_force_cmd(
                            GripperForceStatus(state="SAFETY_STOP", message="已停止压触自适应抓取"),
                            succeeded=False,
                            reason="stop_adaptive_grasp",
                        )
                        self._settle_active_release_cmd(False, reason="stop_adaptive_grasp")
                        self._force_ctrl.stop()
                        self._sync_force_telemetry(self._force_ctrl.get_status())
                    elif ctype == "enable":
                        en = bool(cmd["enabled"])
                        try:
                            if en:
                                self._robot.enable_robot()
                                self._poll_once(include_pose=True)
                                cur_d = self.get_telemetry().angles_deg
                                with self._lock:
                                    self._latched_target_deg = list(cur_d)
                                    self._telemetry.target_angles_deg = list(cur_d)
                            else:
                                self._settle_active_force_cmd(
                                    GripperForceStatus(state="SAFETY_STOP", message="失能中止自适应抓取"),
                                    succeeded=False,
                                    reason="disabled",
                                )
                                self._settle_active_release_cmd(False, reason="disabled")
                                self._force_ctrl.stop()
                                self._sync_force_telemetry(self._force_ctrl.get_status())
                                self._robot.disable_robot()
                            with self._lock:
                                self._telemetry.enabled = en
                        except Exception as exc:
                            with self._lock:
                                self._telemetry.status_msg = f"使能切换异常: {exc}"
                    elif ctype == "switch_mode":
                        nxt = str(cmd["mode"]).lower()
                        try:
                            self._robot.switch_mode(nxt)
                            self._poll_once(include_pose=True)
                            cur_d = self.get_telemetry().angles_deg
                            with self._lock:
                                self._latched_target_deg = list(cur_d)
                                self._telemetry.target_angles_deg = list(cur_d)
                                self._telemetry.control_mode = nxt.upper()
                            if nxt == "mit":
                                kp0, kd0 = self.safety.sanitize_mit_gains(self._kp7, self._kd7)
                                tau0 = self.compute_gravity_torque_7(np.deg2rad(cur_d))
                                self._robot.initialize_mit_gains(kp=kp0, kd=kd0, torque=tau0, vel_ref=[0.0] * 7, duration=0.3)
                            with self._lock:
                                self._telemetry.status_msg = f"已切换至 {nxt.upper()} 模式"
                        except Exception as exc:
                            with self._lock:
                                self._telemetry.status_msg = f"模式切换异常: {exc}"
                    elif ctype == "apply_mit_gains":
                        try:
                            with self._lock:
                                ws_blocked = self._workspace_state in ("SWITCHING", "FAULT")
                            if (not ws_blocked and self._telemetry.control_mode == "MIT"
                                    and self._telemetry.enabled and self._robot is not None):
                                q_hold = self.get_latched_target_deg()
                                tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_hold))
                                g_cur = self.get_telemetry().gripper
                                self._dispatch_motion(
                                    qcmd, self._robot.set_robot_state,
                                    target_joints=q_hold,
                                    gripper_value=g_cur,
                                    joint_format="deg",
                                    speed=15.0,
                                    wait_for_completion=False,
                                    use_interpolation=True,
                                    kp=cmd["kp"],
                                    kd=cmd["kd"],
                                    torque=tau_ff,
                                    vel_ref=[0.0] * 7,
                                )
                        except Exception:
                            pass
                    elif ctype == "refresh_hold":
                        try:
                            with self._lock:
                                ws_blocked = self._workspace_state in ("SWITCHING", "FAULT")
                            if not ws_blocked and self._telemetry.control_mode == "MIT" and self._telemetry.enabled:
                                self._send_latched_gripper_only(self.get_telemetry().gripper, speed=15.0)
                        except Exception:
                            pass
                    elif ctype == "move_target":
                        if self._cmd_queue.is_cancelled(qcmd):
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_before_exec")
                            continue
                        if not self._telemetry.enabled or self._robot is None:
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="not_ready")
                            continue
                        raw_spd = cmd.get("speed")
                        if raw_spd is None:
                            spd = float(np.clip(self._speed, 5.0, self.safety.real_max_speed))
                        else:
                            spd_f = _coerce_finite_scalar(raw_spd)
                            if spd_f is None:
                                with self._lock:
                                    self._telemetry.status_msg = "单点运动拒绝：速度参数非法"
                                self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="invalid_speed")
                                continue
                            spd = float(np.clip(spd_f, 5.0, self.safety.real_max_speed))
                        q_tgt = cmd.get("joints_deg")
                        grip = cmd.get("gripper")
                        if grip is not None and _coerce_finite_scalar(grip) is None:
                            with self._lock:
                                self._telemetry.status_msg = "单点运动拒绝：夹爪参数非法"
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="invalid_gripper")
                            continue
                        ok_m = False
                        try:
                            if q_tgt is not None:
                                ok_m = self._execute_firmware_move(
                                    q_tgt,
                                    gripper=grip,
                                    speed=spd,
                                    wait_done=bool(cmd.get("wait_done", False)),
                                    cmd=qcmd,
                                )
                            elif grip is not None:
                                if not self._takeover_gripper_control(
                                    qcmd,
                                    reason="manual_gripper",
                                    force_msg="手动夹爪覆盖压触抓取",
                                ):
                                    ok_m = False
                                else:
                                    ok_m = self._send_latched_gripper_only(grip, speed=spd, cmd=qcmd)
                                if ok_m and cmd.get("wait_done"):
                                    deadline = time.perf_counter() + 0.35
                                    while time.perf_counter() < deadline:
                                        if self._is_motion_aborted(qcmd):
                                            ok_m = False
                                            break
                                        time.sleep(min(0.02, max(0.0, deadline - time.perf_counter())))
                        except Exception as exc:
                            ok_m = False
                            with self._lock:
                                self._telemetry.status_msg = f"运动执行异常: {exc}"
                        self._cmd_queue.complete_command(qcmd, ok_m, succeeded=ok_m)
                    elif ctype == "stream_path":
                        if self._cmd_queue.is_cancelled(qcmd):
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_before_exec")
                            continue
                        if not self._telemetry.enabled or self._robot is None:
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="not_ready")
                            continue
                        raw_spd = cmd.get("speed")
                        if raw_spd is None:
                            spd = float(np.clip(self._speed, 5.0, self.safety.real_max_speed))
                        else:
                            spd_f = _coerce_finite_scalar(raw_spd)
                            if spd_f is None:
                                with self._lock:
                                    self._telemetry.status_msg = "路径流控拒绝：速度参数非法"
                                self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="invalid_speed")
                                continue
                            spd = float(np.clip(spd_f, 5.0, self.safety.real_max_speed))
                        ok = False
                        try:
                            ok = self._execute_stream_path(cmd.get("q_path_deg"), cmd.get("gripper_end"), spd, cmd=qcmd)
                        except Exception as exc:
                            ok = False
                            with self._lock:
                                self._telemetry.status_msg = f"路径流控异常: {exc}"
                        self._cmd_queue.complete_command(qcmd, ok, succeeded=ok)
                    elif ctype == "custom_task":
                        if self._cmd_queue.is_cancelled(qcmd):
                            self._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_before_exec")
                            continue
                        fn = cmd.get("fn")
                        ok_ct = False
                        if callable(fn):
                            try:
                                fn(self._robot, self)
                                ok_ct = True
                            except Exception as exc:
                                ok_ct = False
                                with self._lock:
                                    self._telemetry.status_msg = f"任务异常: {exc}"
                        self._cmd_queue.complete_command(qcmd, ok_ct, succeeded=ok_ct)

                if self._stop_evt.is_set():
                    break

                # V5.3 50 Hz 实时压触自适应力控步进（空闲恒力保持 / 轻触探知 / 0.35s 刚度辨识）
                force_active = self._force_ctrl.is_active and self._telemetry.enabled
                if force_active:
                    try:
                        now_f = time.perf_counter()
                        dt_f = now_f - self._last_force_tick_t if self._last_force_tick_t > 0 else 0.020
                        self._last_force_tick_t = now_f
                        self._step_adaptive_gripper_once(dt_f, send_frame=True)
                    except Exception as exc:
                        with self._lock:
                            self._telemetry.gripper_force_msg = f"力控步进异常: {exc}"
                        print(f"[RealRobotController] 压触力控步进异常: {exc}", file=sys.stderr)

                try:
                    poll_cnt += 1
                    if (not force_active) or (poll_cnt % 2 == 0):
                        self._poll_once(include_pose=(poll_cnt % 4 == 0))
                    now = time.perf_counter()
                    inst_hz = 1.0 / max(1e-4, now - t_prev)
                    t_prev = now
                    hz_acc = inst_hz if hz_acc <= 0.1 else (0.85 * hz_acc + 0.15 * inst_hz)
                    with self._lock:
                        self._telemetry.poll_hz = hz_acc
                except Exception:
                    pass

                target_period = 0.020 if force_active else 0.032
                sleep_t = target_period - (time.perf_counter() - t0)
                if sleep_t > 0:
                    time.sleep(sleep_t)
        finally:
            self._wake_pending_sync_events()
            self._settle_active_force_cmd(
                GripperForceStatus(state="SAFETY_STOP", message="工作线程退出，中止自适应抓取"),
                succeeded=False,
                reason="worker_exit",
            )
            self._settle_active_release_cmd(False, reason="worker_exit")
            self._cmd_queue.fail_all_pending(reason="worker_exit", close_normal=True)
            robot_to_close = local_robot if local_robot is not None else self._robot
            if robot_to_close is not None:
                try:
                    robot_to_close.disconnect()
                except Exception as exc:
                    err_msg = f"sdk.disconnect: {type(exc).__name__}: {exc}"
                    with self._lock:
                        if self._session_id == my_session_id:
                            self._last_disconnect_errors.append(err_msg)
            with self._lock:
                # 会话隔离：仅当本线程仍属于当前会话时才清理共享状态与句柄，避免迟到线程污染新会话
                if self._session_id == my_session_id:
                    if self._robot is robot_to_close:
                        self._robot = None
                    if self._thread is threading.current_thread():
                        self._thread = None
                    self._shutdown_incomplete = False
                    self._telemetry.connected = False
                    self._telemetry.traj_busy = False
                    self._preserve_fault_on_disconnect_locked("工作区处于故障或切换中时工作线程退出，保持故障阻断")
