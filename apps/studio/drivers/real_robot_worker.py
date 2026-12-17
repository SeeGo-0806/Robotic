"""
real_robot_worker.py — Alicia-M V4.1 真机双通道丝滑控制与防下坠引擎

V4.1 核心修复与升级：
    1. 彻底根治「仅调夹爪时整臂沿 -Z 下坠」（棘轮式下垂）：
       - 持续锁存 6 轴期望目标角 `self._latched_target_deg`；
       - 仅调节夹爪时绝不调用会用已下垂实际角覆盖目标且清零前馈的 `move_gripper()`，
         而是始终连同 `latched_target_deg + 重力前馈 t_ref` 一起下发！
    2. 双通道丝滑运动（彻底消除 MIT 卡顿）：
       - 通道 A（单点 / 键盘微调 / 滑块 / 回零 / MoveJ）：直接交由电机固件 **1 kHz 线性插值**
         一次平滑送达，同时以 20 Hz 轻量轮询监测到位，随时响应 Esc 急停。
       - 通道 B（MoveL / Arch 笛卡尔密集路径）：采用 **100 Hz 无阻塞纯 MIT 流控** (`send_mit_command`)，
         附带解析速度前馈 `vel_ref = dq/dt` 与重力前馈 `t_ref`，发帧期暂停阻塞式 `get_pose()`，丝滑零卡顿！
    3. 断电/断开前余弦平滑低速停泊，保持单线程独占串口防看门狗掉线。
"""

from __future__ import annotations

import ctypes
import queue
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from studio.core.safety_guard import ARM_JOINTS, SafetyGuard
from studio.core.smooth_motion import (
    DEFAULT_FRICTION_RAMP_S,
    DEFAULT_MAX_ACCEL_RAD_S2,
    DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory,
    user_speed_to_rad_s,
)
from studio.tactile.gripper_force_ctrl import (
    AdaptiveTactileGripperController,
    GripperForceStatus,
    TactileFeatures,
    TactileGraspProfile,
    TactileGraspProfileManager,
)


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
    """亚毫秒高精度定时等待：剩余 > 3ms 时短暂 sleep 让出 CPU，末尾忙等待对齐精确节拍。"""
    while True:
        rem = target_perf_counter - time.perf_counter()
        if rem <= 0.0:
            return
        if rem > 0.003:
            time.sleep(rem - 0.002)
        else:
            while time.perf_counter() < target_perf_counter:
                pass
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
    """Alicia-M V4.1 真机独立后台控制器（双通道丝滑控制 + 目标角锁存防下坠）。"""

    def __init__(self, safety: SafetyGuard) -> None:
        self.safety = safety
        self._lock = threading.Lock()
        self._cmd_q: "queue.Queue[Dict[str, Any]]" = queue.Queue(maxsize=64)
        self._stop_evt = threading.Event()
        self._cancel_traj_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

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
        # 自动加载已保存的真机动力学/摩擦辨识档案 (hardware/calibration/dynamics_sysid.yaml)
        try:
            from studio.calibration.dynamics_sysid import DynamicsProfileManager

            self._dyn_mgr = DynamicsProfileManager()
            prof0 = self._dyn_mgr.get_active()
            if prof0 is not None and prof0.calibrated:
                self._dynamics_profile = prof0
        except Exception:
            self._dyn_mgr = None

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
        if self._fk_model is None:
            from studio.sim.scene_builder import build_workbench_model

            self._fk_model, self._fk_data = build_workbench_model()
            self._arm_dof_cols = [int(self._fk_model.joint(j).dofadr[0]) for j in ARM_JOINTS]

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

    def start_adaptive_grasp(
        self,
        on_done: Optional[Callable[[GripperForceStatus], None]] = None,
    ) -> None:
        """启动全自动连续自适应压触抓取（轻触 -> 0.35s 刚度/形变辨识 -> 50 Hz 恒力导纳 + 搬运防滑）。"""
        self._cancel_traj_evt.set()
        self._enqueue({"type": "adaptive_grasp_start", "on_done": on_done})

    def release_adaptive_grasp(self, g_open: float = 950.0) -> None:
        """平稳松开物体并退出压触恒力保持。"""
        self._enqueue({"type": "adaptive_grasp_release", "g_open": float(np.clip(g_open, 0.0, 1000.0))})

    def stop_adaptive_grasp(self) -> None:
        """立即退出压触恒力闭环（夹爪保持在当前开合度）。"""
        self._enqueue({"type": "adaptive_grasp_stop"})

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
        if not self._force_ctrl.is_active or not self._telemetry.enabled or self._robot is None:
            return None

        fast = self.read_fast_cached_state()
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

        prev_state = self._force_ctrl.state
        g_cmd, kp7_cmd, st = self._force_ctrl.step(dt, g_actual, feat, m7_temp_c=m7_temp)

        with self._lock:
            self._kp7[6] = float(np.clip(kp7_cmd, 100.0, 240.0))
            self._telemetry.kps = list(self._kp7)
            self._telemetry.gripper_force_state = st.state
            self._telemetry.gripper_force_mn = float(st.force_mn)
            self._telemetry.gripper_target_force_mn = float(st.target_force_mn)
            self._telemetry.gripper_force_msg = st.message
            kp7 = list(self._kp7)
            kd7 = list(self._kd7)
            on_done = self._force_on_done if (prev_state != st.state and st.state in ("HOLDING", "EMPTY", "SAFETY_STOP")) else None
            if on_done is not None:
                self._force_on_done = None

        g_cmd_clamped = float(np.clip(g_cmd, 0.0, 1000.0))
        if self._m7_last_sent_g is None:
            self._m7_last_sent_g = float(g_actual)
        delta_wire = abs(g_cmd_clamped - self._m7_last_sent_g)
        force_fire = (
            (delta_wire >= self._m7_min_step_u)
            or (st.state == "SAFETY_STOP" and delta_wire >= 1.0)
            or (prev_state == "RELEASING" and st.state == "IDLE" and delta_wire >= 1.0)
        )
        if force_fire:
            self._m7_last_sent_g = g_cmd_clamped

        if send_frame and force_fire:
            # 实测 FW108 M7：使用带平滑插值速度的 6 地址 MIT 帧（附带锁存 6 轴目标角 + SysID 重力前馈）
            # 在 12u 步进下 10/10 精确跟踪且 6 轴零 -Z 下坠！
            q_hold_deg = self.get_latched_target_deg()
            tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_hold_deg))
            g_spd_use = 150.0 if st.state in ("RELEASING", "IDLE", "SAFETY_STOP") else 80.0
            self._robot.set_robot_state(
                target_joints=q_hold_deg,
                gripper_value=float(self._m7_last_sent_g),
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

        if on_done is not None:
            try:
                on_done(st)
            except Exception:
                pass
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

    def connect(self, port: str = "COM9", version: str = "auto", timeout_sec: float = 10.0) -> Tuple[bool, str]:
        self.disconnect(park_first=False)
        self._stop_evt.clear()
        self._cancel_traj_evt.clear()
        self._connect_done_evt.clear()
        self._connect_err = None

        self._thread = threading.Thread(
            target=self._worker_loop,
            args=(str(port).strip(), str(version).strip()),
            name="RealRobotController",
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

    def disconnect(self, park_first: bool = True) -> None:
        if self._thread is None or not self._thread.is_alive():
            self._thread = None
            with self._lock:
                self._telemetry.connected = False
            return
        self._cancel_traj_evt.set()
        try:
            self._cmd_q.put_nowait({"type": "shutdown", "park_first": bool(park_first)})
        except queue.Full:
            self._stop_evt.set()
        self._thread.join(timeout=12.0 if park_first else 3.0)
        self._stop_evt.set()
        self._thread = None
        with self._lock:
            self._telemetry.connected = False
            self._telemetry.traj_busy = False
            self._telemetry.status_msg = "真机已断开"

    def _enqueue(self, item: Dict[str, Any]) -> None:
        try:
            self._cmd_q.put_nowait(item)
        except queue.Full:
            try:
                self._cmd_q.get_nowait()
            except queue.Empty:
                pass
            try:
                self._cmd_q.put_nowait(item)
            except queue.Full:
                pass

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
        """设置夹爪开合速度（安全限幅 20~300，供上位机与抓取控制台共用）。"""
        safe_gspd = float(np.clip(gripper_speed, 20.0, 300.0))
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
        self._enqueue({"type": "estop"})

    def cancel_motion(self) -> None:
        self._cancel_traj_evt.set()

    def set_enabled(self, enabled: bool) -> None:
        self._cancel_traj_evt.set()
        self._enqueue({"type": "enable", "enabled": bool(enabled)})

    def switch_mode(self, mode: str) -> None:
        self._cancel_traj_evt.set()
        self._enqueue({"type": "switch_mode", "mode": str(mode).lower()})

    def send_joint_target(
        self,
        joints_deg: Optional[Sequence[float]] = None,
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait_done: bool = False,
        on_done: Optional[Callable[[bool], None]] = None,
    ) -> None:
        """通道 A：单点 / 键盘微调 / 滑块 / 回零 / 仅调夹爪（固件 1 kHz 线性插值 + 目标角锁存防下坠）。"""
        self._cancel_traj_evt.set()
        self._enqueue(
            {
                "type": "move_target",
                "joints_deg": [float(x) for x in joints_deg] if joints_deg is not None else None,
                "gripper": float(gripper) if gripper is not None else None,
                "speed": float(speed) if speed is not None else None,
                "wait_done": bool(wait_done or on_done is not None),
                "on_done": on_done,
            }
        )

    def stream_joint_path(
        self,
        q_path_deg: List[List[float]],
        gripper_end: Optional[float] = None,
        speed: Optional[float] = None,
        on_done: Optional[Callable[[bool], None]] = None,
    ) -> None:
        """通道 B：MoveL / Arch 密集路径 100 Hz 无阻塞纯 MIT 流控（含速度前馈 vel_ref + 重力前馈 t_ref）。"""
        self._cancel_traj_evt.set()
        self._enqueue(
            {
                "type": "stream_path",
                "q_path_deg": [[float(v) for v in row] for row in q_path_deg],
                "gripper_end": float(gripper_end) if gripper_end is not None else None,
                "speed": float(speed) if speed is not None else None,
                "on_done": on_done,
            }
        )

    def run_custom_task(self, fn: Callable[[Any, "RealRobotController"], None]) -> None:
        self._cancel_traj_evt.set()
        self._enqueue({"type": "custom_task", "fn": fn})

    # ------------------------------------------------------------------
    # 内部状态刷新与双通道执行实现
    # ------------------------------------------------------------------
    def _update_fk_fields(self, q_rad: Sequence[float]) -> Tuple[List[float], List[float], List[float]]:
        import mujoco

        self._ensure_fk()
        for i, jname in enumerate(ARM_JOINTS):
            self._fk_data.joint(jname).qpos[0] = float(q_rad[i])
        mujoco.mj_forward(self._fk_model, self._fk_data)
        grasp_pos = self._fk_data.site("grasp_center").xpos.tolist()
        link6_pos = self._fk_data.body("link6").xpos.tolist()
        link6_xmat = self._fk_data.body("link6").xmat.tolist()
        return grasp_pos, link6_pos, link6_xmat

    def _poll_once(self, include_pose: bool = True) -> None:
        """读取最新关节遥测；流控热循环内可设 include_pose=False 避免冗余 FK 开销。"""
        if self._robot is None:
            return
        st = self._robot.get_robot_state("all")
        if st is None:
            return
        q_rad = list(st.angles)
        q_deg = [float(a) for a in np.rad2deg(q_rad)]
        v_deg = [float(v) for v in np.rad2deg(st.velocities)] if st.velocities else [0.0] * 6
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

        with self._lock:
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
            self._telemetry.timestamp = time.perf_counter()

    def _send_latched_gripper_only(self, grip_val: float, speed: float) -> None:
        """
        核心修复：仅调夹爪时，绝不调用 SDK `move_gripper()`（它会把 6 轴 pos_ref 覆写成已下垂的当前角并清零 t_ref）。
        始终携带锁存的期望目标角 `_latched_target_deg` + 完整重力前馈力矩 `tau_ff` 一起发帧，彻底杜绝 -Z 下坠！
        """
        if self._robot is None:
            return
        g_clamped = float(np.clip(grip_val, 0.0, 1000.0))
        q_hold_deg = self.get_latched_target_deg()
        tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_hold_deg))
        with self._lock:
            kp7 = list(self._kp7)
            kd7 = list(self._kd7)
            g_spd = float(self._gripper_speed)
        self._robot.set_robot_state(
            target_joints=q_hold_deg,
            gripper_value=g_clamped,
            joint_format="deg",
            speed=max(15.0, float(speed)),
            gripper_speed=g_spd,
            wait_for_completion=False,
            use_interpolation=True,
            kp=kp7,
            kd=kd7,
            torque=tau_ff,
            vel_ref=[0.0] * 7,
        )

    def _execute_firmware_move(
        self,
        q_target_deg: Sequence[float],
        gripper: Optional[float],
        speed: float,
        wait_done: bool = True,
    ) -> bool:
        """
        单点 / MoveJ / 回零 / 预设位 / 停泊统一执行入口：
          - MIT 模式下跨度 >= 2.0°（或 wait_done=True 且 >= 1.2°）自动走 **100 Hz 7 段限加加速度 S 曲线柔顺缓启**，
            彻底消除高速启动时固件线性插值初速度阶跃导致的卡顿与甩抖！
          - 微小步进 (< 2.0° 键盘/滑块微调) 或非 MIT 模式走单帧即时响应。
        """
        if self._robot is None:
            return False
        self._cancel_traj_evt.clear()
        q_clamped = [
            float(x)
            for x in np.clip(
                np.asarray(q_target_deg, dtype=np.float64).ravel()[:6],
                self.safety.soft_min_deg,
                self.safety.soft_max_deg,
            )
        ]
        safe_spd = float(np.clip(speed, 5.0, self.safety.real_max_speed))

        # 判断当前与目标跨度：非微调且在 MIT 模式下统一改走 7 段限加加速度 S 曲线柔顺缓启！
        fast_now = self.read_fast_cached_state()
        cur_deg = fast_now[0] if fast_now is not None else self.get_telemetry().angles_deg
        max_span_deg = float(np.max(np.abs(np.asarray(q_clamped, dtype=np.float64) - np.asarray(cur_deg, dtype=np.float64))))
        min_scurve_deg = 1.2 if wait_done else 2.2
        if (
            self._telemetry.control_mode == "MIT"
            and hasattr(self._robot, "send_mit_command")
            and max_span_deg >= min_scurve_deg
        ):
            return self._execute_stream_path([q_clamped], gripper_end=gripper, speed=safe_spd)

        tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_clamped))

        with self._lock:
            self._latched_target_deg = list(q_clamped)
            self._telemetry.target_angles_deg = list(q_clamped)
            self._telemetry.traj_busy = bool(wait_done)
            kp7 = list(self._kp7)
            kd7 = list(self._kd7)
            g_use = float(np.clip(gripper, 0.0, 1000.0)) if gripper is not None else float(self._telemetry.gripper)

        self._robot.set_robot_state(
            target_joints=q_clamped,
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

        if not wait_done:
            return True

        # 20 Hz 轻量轮询等待到位（可被急停立即打断）
        completed = True
        try:
            timeout_s = max(1.5, min(10.0, max_span_deg / max(6.0, safe_spd * 0.75) + 1.2))
            t_start = time.perf_counter()
            settle_ticks = 0
            while time.perf_counter() - t_start < timeout_s:
                if self._stop_evt.is_set() or self._cancel_traj_evt.is_set():
                    completed = False
                    break
                self._poll_once(include_pose=False)
                tel = self.get_telemetry()
                err = float(np.max(np.abs(np.asarray(q_clamped) - np.asarray(tel.angles_deg))))
                vel = float(np.max(np.abs(np.asarray(tel.velocities_deg_s))))
                if err <= 2.2 or (time.perf_counter() - t_start > 0.45 and err <= 4.0 and vel <= 2.0):
                    settle_ticks += 1
                    if settle_ticks >= 3:
                        break
                else:
                    settle_ticks = 0
                time.sleep(0.045)
        finally:
            self._poll_once(include_pose=True)
            with self._lock:
                self._telemetry.traj_busy = False
        return completed

    def read_fast_cached_state(self) -> Optional[Tuple[List[float], List[float], List[float], List[float], float]]:
        """
        零串口阻塞读取 SDK 后台 200 Hz 缓存的实时状态：
        返回 (angles_deg[6], velocities_deg_s[6], torques_nm[6], temperatures_c[7], gripper)。
        """
        if self._robot is None:
            return None
        js = None
        try:
            dev = getattr(self._robot, "_device", None)
            if dev is not None:
                js = getattr(dev, "joint_state", None)
        except Exception:
            js = None
        if js is None:
            try:
                js = self._robot.get_robot_state("all")
            except Exception:
                return None
        if js is None or not getattr(js, "angles", None):
            return None
        q_deg = [float(a) for a in np.rad2deg(js.angles[:6])]
        v_deg = [float(v) for v in np.rad2deg(js.velocities[:6])] if js.velocities else [0.0] * 6
        tau = [float(x) for x in js.torques[:6]] if js.torques else [0.0] * 6
        temps = [float(x) for x in js.temperatures[:7]] if js.temperatures else [0.0] * 7
        grip = float(js.gripper)
        return q_deg, v_deg, tau, temps, grip

    def _execute_stream_path(
        self,
        q_path_deg: List[List[float]],
        gripper_end: Optional[float],
        speed: float,
    ) -> bool:
        """
        V5.2 统一 100 Hz 7 段限加加速度 S 曲线柔顺缓启 MIT 流控（统一接管 MoveJ / MoveL / Arch / 回零 / 预设 / 路点）：
          - 严格限制 (v_max, a_max=1.4 rad/s², j_max=4.5 rad/s³) 三重物理上限：高速移动时起步柔和脱粘，零冲击零甩抖；
          - 从实时缓存真实位置零跳变起算，动态前馈（摩擦 + 惯量）在起步前 0.18s 柔和淡入，重力前馈全程 100% 保持防下坠；
          - 100% 走原厂标准 `send_mit_command` + `MitParams` 接口，不修改原厂 SDK/固件。
        """
        if not q_path_deg or self._robot is None:
            return True

        if self._telemetry.control_mode != "MIT" or not hasattr(self._robot, "send_mit_command"):
            return self._execute_firmware_move(q_path_deg[-1], gripper_end, speed, wait_done=True)

        from alicia_m_sdk import MitParams

        self._cancel_traj_evt.clear()
        fast0 = self.read_fast_cached_state()
        with self._lock:
            self._telemetry.traj_busy = True
            cur_deg = list(fast0[0]) if fast0 is not None else list(self._telemetry.angles_deg)
            g_cur = float(fast0[4]) if fast0 is not None else float(self._telemetry.gripper)

        pts_deg = np.vstack([np.asarray(cur_deg, dtype=np.float64), np.asarray(q_path_deg, dtype=np.float64)])
        pts_deg = np.clip(pts_deg, self.safety.soft_min_deg, self.safety.soft_max_deg)
        pts_rad = np.deg2rad(pts_deg)
        total_deg = float(np.sum(np.max(np.abs(np.diff(pts_deg, axis=0)), axis=1)))
        if total_deg < 0.35:
            with self._lock:
                self._telemetry.traj_busy = False
            if gripper_end is not None:
                self._send_latched_gripper_only(gripper_end, speed)
            return True

        v_max_rad = user_speed_to_rad_s(speed, min_rad_s=0.12, max_rad_s=1.25)
        traj = MultiAxisSCurveTrajectory(
            pts_rad,
            v_max_rad_s=v_max_rad,
            a_max_rad_s2=self._soft_start_a_max,
            j_max_rad_s3=self._soft_start_j_max,
        )
        dt = 0.010  # 100.0 Hz 精确节拍
        n_ticks = max(4, int(np.ceil(traj.duration / dt)))

        completed = True
        try:
            with windows_high_res_timer():
                t_origin = time.perf_counter()
                for tick in range(1, n_ticks + 1):
                    if self._stop_evt.is_set() or self._cancel_traj_evt.is_set():
                        completed = False
                        break
                    t_rel = min(traj.duration, tick * dt)
                    q_cmd_rad, vel_rad_s, acc_rad_s2 = traj.sample(t_rel)
                    q_cmd_rad = np.clip(q_cmd_rad, self.safety.soft_min_rad, self.safety.soft_max_rad)
                    q_cmd_deg = np.rad2deg(q_cmd_rad)
                    vel_rad_s = np.clip(vel_rad_s, -1.35, 1.35)
                    acc_rad_s2 = np.clip(acc_rad_s2, -5.0, 5.0)

                    # 起步前 0.18s 柔和淡入动态前馈（静摩擦+惯量），重力前馈保持 100% 全额防下坠
                    dyn_ramp = min(1.0, t_rel / DEFAULT_FRICTION_RAMP_S)
                    tau_ff = self.compute_full_feedforward_torque_7(
                        q_cmd_rad,
                        dq_ref_rad=vel_rad_s * dyn_ramp,
                        ddq_ref_rad=acc_rad_s2 * dyn_ramp,
                    )

                    with self._lock:
                        kp7 = list(self._kp7)
                        kd7 = list(self._kd7)
                        self._latched_target_deg = [float(x) for x in q_cmd_deg]
                        self._telemetry.target_angles_deg = [float(x) for x in q_cmd_deg]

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
                    self._robot.send_mit_command(params)

                    # 每 5 帧 (20 Hz) 零阻塞更新内存缓存至 UI 与数字孪生
                    if tick % 5 == 0:
                        fast = self.read_fast_cached_state()
                        if fast is not None:
                            q_d, v_d, tau_r, temp_r, g_r = fast
                            with self._lock:
                                self._telemetry.angles_deg = q_d
                                self._telemetry.velocities_deg_s = v_d
                                self._telemetry.torques_nm = tau_r
                                self._telemetry.temperatures_c = temp_r
                                self._telemetry.gripper = g_r
                                self._telemetry.timestamp = time.perf_counter()

                    precise_wait_until(t_origin + tick * dt)

            if completed:
                q_end_deg = [float(x) for x in pts_deg[-1]]
                with self._lock:
                    self._latched_target_deg = list(q_end_deg)
                    self._telemetry.target_angles_deg = list(q_end_deg)
                if gripper_end is not None:
                    self._force_ctrl.stop()
                    self._sync_force_telemetry(self._force_ctrl.get_status())
                    self._send_latched_gripper_only(gripper_end, speed)
                    time.sleep(0.30)
                elif self._force_ctrl.state == "HOLDING":
                    # 搬运完毕继续交由主循环 50 Hz 压触恒力接管，不覆写夹爪开合度
                    pass
                else:
                    self._send_latched_gripper_only(g_cur, speed)
                self._poll_once(include_pose=True)
        finally:
            with self._lock:
                self._telemetry.traj_busy = False
        return completed

    def _safe_park(self) -> None:
        if self._robot is None:
            return
        try:
            self._execute_firmware_move(self.safety.safe_park_joints_deg, gripper=900.0, speed=15.0, wait_done=True)
        except Exception:
            pass

    def _worker_loop(self, port: str, version: str) -> None:
        try:
            import alicia_m_sdk

            self._ensure_fk()
            robot = alicia_m_sdk.create_robot(port=port, version=version, extended_polling=True)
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
                    try:
                        cmd = self._cmd_q.get_nowait()
                    except queue.Empty:
                        break
                    ctype = cmd.get("type")
                    if ctype == "shutdown":
                        self._force_ctrl.stop()
                        self._sync_force_telemetry(self._force_ctrl.get_status())
                        if cmd.get("park_first") and self._telemetry.enabled:
                            self._safe_park()
                        self._stop_evt.set()
                        break
                    elif ctype == "estop":
                        self._force_ctrl.stop()
                        self._sync_force_telemetry(self._force_ctrl.get_status())
                        try:
                            self._poll_once(include_pose=False)
                            cur = self.get_telemetry()
                            with self._lock:
                                self._latched_target_deg = list(cur.angles_deg)
                                self._telemetry.target_angles_deg = list(cur.angles_deg)
                            self._send_latched_gripper_only(cur.gripper, speed=10.0)
                        except Exception:
                            pass
                    elif ctype == "adaptive_grasp_start":
                        if not self._telemetry.enabled:
                            cb = cmd.get("on_done")
                            if callable(cb):
                                cb(self._force_ctrl.get_status())
                            continue
                        fast_g = self.read_fast_cached_state()
                        g0 = float(fast_g[4]) if fast_g is not None else float(self.get_telemetry().gripper)
                        with self._lock:
                            self._force_on_done = cmd.get("on_done")
                        st0 = self._force_ctrl.start_grasp(g0)
                        self._m7_last_sent_g = g0
                        self._last_force_tick_t = time.perf_counter()
                        self._sync_force_telemetry(st0)
                    elif ctype == "adaptive_grasp_release":
                        fast_g = self.read_fast_cached_state()
                        g0 = float(fast_g[4]) if fast_g is not None else float(self.get_telemetry().gripper)
                        with self._lock:
                            self._force_on_done = None
                        st0 = self._force_ctrl.start_release(g0, g_open=float(cmd.get("g_open", 950.0)))
                        self._m7_last_sent_g = g0
                        self._last_force_tick_t = time.perf_counter()
                        self._sync_force_telemetry(st0)
                    elif ctype == "adaptive_grasp_stop":
                        with self._lock:
                            self._force_on_done = None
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
                            if self._telemetry.control_mode == "MIT" and self._telemetry.enabled:
                                q_hold = self.get_latched_target_deg()
                                tau_ff = self.compute_gravity_torque_7(np.deg2rad(q_hold))
                                g_cur = self.get_telemetry().gripper
                                self._robot.set_robot_state(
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
                            if self._telemetry.control_mode == "MIT" and self._telemetry.enabled:
                                self._send_latched_gripper_only(self.get_telemetry().gripper, speed=15.0)
                        except Exception:
                            pass
                    elif ctype == "move_target":
                        if not self._telemetry.enabled:
                            if cmd.get("on_done"):
                                cmd["on_done"](False)
                            continue
                        spd = float(np.clip(cmd.get("speed") or self._speed, 5.0, self.safety.real_max_speed))
                        q_tgt = cmd.get("joints_deg")
                        grip = cmd.get("gripper")
                        ok_m = True
                        if q_tgt is not None:
                            # FK 静默防撞检查
                            rep = self.safety.check_fk_pose_safety(
                                self._fk_model, self._fk_data, np.deg2rad(q_tgt)
                            )
                            if not rep.blocked:
                                ok_m = self._execute_firmware_move(
                                    rep.clamped_joints_deg or q_tgt,
                                    gripper=grip,
                                    speed=spd,
                                    wait_done=bool(cmd.get("wait_done", False)),
                                )
                            else:
                                ok_m = False
                        elif grip is not None:
                            # 仅调夹爪：锁存目标角 + 保持重力前馈，绝不向 -Z 下坠！
                            if self._force_ctrl.is_active:
                                self._force_ctrl.stop()
                                self._sync_force_telemetry(self._force_ctrl.get_status())
                            self._send_latched_gripper_only(grip, speed=spd)
                            if cmd.get("wait_done"):
                                time.sleep(0.35)
                        if cmd.get("on_done"):
                            try:
                                cmd["on_done"](ok_m)
                            except Exception:
                                pass
                    elif ctype == "stream_path":
                        if not self._telemetry.enabled:
                            if cmd.get("on_done"):
                                cmd["on_done"](False)
                            continue
                        spd = float(np.clip(cmd.get("speed") or self._speed, 5.0, self.safety.real_max_speed))
                        ok = self._execute_stream_path(cmd["q_path_deg"], cmd.get("gripper_end"), spd)
                        if cmd.get("on_done"):
                            try:
                                cmd["on_done"](ok)
                            except Exception:
                                pass
                    elif ctype == "custom_task":
                        fn = cmd.get("fn")
                        if callable(fn):
                            try:
                                fn(self._robot, self)
                            except Exception as exc:
                                with self._lock:
                                    self._telemetry.status_msg = f"任务异常: {exc}"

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
            if self._robot is not None:
                try:
                    self._robot.disconnect()
                except Exception:
                    pass
                self._robot = None
            with self._lock:
                self._telemetry.connected = False
                self._telemetry.traj_busy = False
