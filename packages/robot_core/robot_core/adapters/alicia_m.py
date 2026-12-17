"""
robot_core.adapters.alicia_m — Alicia-M v1.2 机械臂 + 集成夹爪标准适配器

直接复用已经过真机 90+ 分验证的 `RealRobotController`（SysID 全项物理前馈 + 8 档速度 MIT 自动调度 +
7 段 S 曲线柔顺缓启 + FW108 M7 12u 迟滞门控 + 搬运同帧 50 Hz 压触保力防滑），
向上完整实现跨机 `ArmAdapter` 与 `GripperAdapter` 契约！
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, List, Optional, Sequence, Tuple

import numpy as np

from robot_core.force_control import GripperForceStatus, TactileFeatures
from robot_core.interfaces import AdapterRegistry, ArmAdapter, GripperAdapter
from robot_core.types import ArmState, GripperState


@AdapterRegistry.register_arm("alicia_m")
class AliciaMArmAdapter(ArmAdapter):
    """Alicia-M v1.2 真机机械臂适配器（支持 6 轴 MIT / S 曲线 / MoveL / Arch）。"""

    def __init__(self, port: str = "COM9", version: str = "auto", **_kw: Any) -> None:
        self._port = str(port).strip()
        self._version = str(version).strip()
        self._safety: Any = None
        self._ctrl: Any = None
        self._planner: Any = None

    def _ensure_ctrl(self) -> None:
        if self._ctrl is None:
            from studio.core.safety_guard import SafetyGuard
            from studio.drivers.real_robot_worker import RealRobotController

            self._safety = SafetyGuard.load()
            self._ctrl = RealRobotController(self._safety)

    def _ensure_planner(self) -> Any:
        self._ensure_ctrl()
        if self._planner is None:
            from studio.core.trajectory_planner import TrajectoryPlanner

            self._ctrl._ensure_fk()
            self._planner = TrajectoryPlanner(self._ctrl._fk_model, self._safety)
        return self._planner

    @property
    def controller(self) -> Any:
        self._ensure_ctrl()
        return self._ctrl

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        self._ensure_ctrl()
        port = str(kwargs.get("port", self._port)).strip()
        ver = str(kwargs.get("version", self._version)).strip()
        timeout_s = float(kwargs.get("timeout_sec", 12.0))
        return self._ctrl.connect(port=port, version=ver, timeout_sec=timeout_s)

    def disconnect(self, park_first: bool = True) -> None:
        if self._ctrl is not None:
            self._ctrl.disconnect(park_first=park_first)

    @property
    def is_connected(self) -> bool:
        return bool(self._ctrl is not None and self._ctrl.is_connected)

    def get_state(self) -> ArmState:
        if self._ctrl is None:
            return ArmState()
        tel = self._ctrl.get_telemetry()
        T = np.eye(4, dtype=np.float64)
        try:
            T[:3, :3] = np.asarray(tel.link6_xmat, dtype=np.float64).reshape(3, 3)
            T[:3, 3] = np.asarray(tel.link6_pos, dtype=np.float64).ravel()[:3]
        except Exception:
            pass
        return ArmState(
            connected=bool(tel.connected),
            enabled=bool(tel.enabled),
            control_mode=str(tel.control_mode),
            dof=6,
            joint_positions_rad=np.deg2rad(tel.angles_deg).tolist(),
            joint_positions_deg=list(tel.angles_deg),
            joint_velocities_rad_s=np.deg2rad(tel.velocities_deg_s).tolist(),
            joint_torques_nm=list(tel.torques_nm),
            temperatures_c=list(tel.temperatures_c[:6]),
            ee_pos_m=list(tel.tool_pos),
            ee_rpy_deg=list(tel.tool_rpy_deg),
            grasp_pos_m=list(tel.grasp_pos),
            T_base_ee=T.tolist(),
            busy=bool(tel.traj_busy),
            poll_hz=float(tel.poll_hz),
            timestamp=float(tel.timestamp),
            status_msg=str(tel.status_msg),
        )

    def set_enabled(self, enabled: bool) -> None:
        if self._ctrl is not None:
            self._ctrl.set_enabled(enabled)

    def estop(self) -> None:
        if self._ctrl is not None:
            self._ctrl.estop()

    def set_speed(self, speed: float) -> Tuple[float, str]:
        self._ensure_ctrl()
        safe_spd, band, _, _, _ = self._ctrl.set_speed(speed, auto_schedule=True)
        return safe_spd, band

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        self._ensure_ctrl()
        if speed is not None:
            self._ctrl.set_speed(speed, auto_schedule=True)
        done = threading.Event()
        holder = [False]

        def _cb(ok: bool) -> None:
            holder[0] = bool(ok)
            done.set()

        self._ctrl.send_joint_target(
            joints_deg=joints_deg,
            gripper=gripper,
            speed=speed,
            wait_done=wait,
            on_done=_cb if wait else None,
        )
        if not wait:
            return True
        done.wait(timeout=timeout_s)
        return holder[0]

    def move_cartesian(
        self,
        xyz_m: Sequence[float],
        mode: str = "MoveL",
        arch_clearance_m: float = 0.06,
        gripper_end: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 20.0,
    ) -> Tuple[bool, str]:
        self._ensure_ctrl()
        if speed is not None:
            self._ctrl.set_speed(speed, auto_schedule=True)
        planner = self._ensure_planner()
        tel = self._ctrl.get_telemetry()
        plan = planner.plan_cartesian(
            q_start_rad=np.deg2rad(tel.angles_deg),
            target_xyz=np.asarray(xyz_m, dtype=np.float64),
            mode=mode,
            arch_clearance_m=arch_clearance_m,
            safety_block_enabled=self._safety.block_unsafe,
        )
        if not plan.ok:
            return False, plan.reason

        q_path_deg = [np.rad2deg(q).tolist() for q in plan.q_path_rad]
        done = threading.Event()
        holder = [False]

        def _cb(ok: bool) -> None:
            holder[0] = bool(ok)
            done.set()

        self._ctrl.stream_joint_path(q_path_deg=q_path_deg, gripper_end=gripper_end, speed=speed, on_done=_cb if wait else None)
        if not wait:
            return True, f"{mode} 已下发"
        done.wait(timeout=timeout_s)
        return holder[0], ("到位" if holder[0] else "路径中断或超时")

    def safe_park(self) -> bool:
        if not self.is_connected:
            return False
        self._ctrl.stop_adaptive_grasp()
        return self.move_joints(self._safety.safe_park_joints_deg, gripper=900.0, speed=15.0, wait=True)


@AdapterRegistry.register_gripper("alicia_m_gripper")
class AliciaMGripperAdapter(GripperAdapter):
    """Alicia-M 集成 M7 夹爪适配器（共享 ArmAdapter 串口，零串口冲突 + 零 -Z 下坠）。"""

    def __init__(self, arm_adapter: Optional[AliciaMArmAdapter] = None, **_kw: Any) -> None:
        self._arm: Optional[AliciaMArmAdapter] = arm_adapter

    def bind_arm(self, arm_adapter: AliciaMArmAdapter) -> None:
        self._arm = arm_adapter

    def bind_tactile_source(self, source_fn: Callable[[], TactileFeatures]) -> None:
        if self._arm is not None:
            self._arm.controller.attach_tactile_source(source_fn)

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        if "arm_adapter" in kwargs and isinstance(kwargs["arm_adapter"], AliciaMArmAdapter):
            self._arm = kwargs["arm_adapter"]
        if self._arm is None or not self._arm.is_connected:
            return False, "Alicia-M 夹爪需绑定已连接的 AliciaMArmAdapter"
        return True, "Alicia-M M7 集成夹爪在线 (含 12u 迟滞门控 + 锁存防下坠)"

    def disconnect(self) -> None:
        if self._arm is not None and self._arm._ctrl is not None:
            self._arm._ctrl.stop_adaptive_grasp()

    def get_state(self) -> GripperState:
        if self._arm is None or self._arm._ctrl is None:
            return GripperState()
        tel = self._arm._ctrl.get_telemetry()
        fc: GripperForceStatus = self._arm._ctrl.get_gripper_force_status()
        temp7 = float(tel.temperatures_c[6]) if len(tel.temperatures_c) > 6 else 0.0
        return GripperState(
            connected=bool(tel.connected),
            position=float(tel.gripper),
            opening_mm=round(float(tel.gripper) * 0.1, 1),
            torque_nm=0.0,
            temperature_c=temp7,
            force_ctrl_state=fc.state,
            force_mn=fc.force_mn,
            target_force_mn=fc.target_force_mn,
            kp_cmd=fc.kp7_cmd,
            slip_events=fc.slip_events,
            force_ctrl_msg=fc.message,
            timestamp=float(tel.timestamp),
        )

    def set_position(self, pos_0_1000: float, speed: Optional[float] = None, wait: bool = False) -> bool:
        if self._arm is None or not self._arm.is_connected:
            return False
        self._arm.controller.send_joint_target(joints_deg=None, gripper=float(pos_0_1000), speed=speed, wait_done=wait)
        return True

    def start_adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        if self._arm is None or not self._arm.is_connected:
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="机械臂未连接")
        done = threading.Event()

        def _on_done(_st: GripperForceStatus) -> None:
            done.set()

        self._arm.controller.start_adaptive_grasp(on_done=_on_done)
        done.wait(timeout=timeout_s)
        return self.get_state()

    def release(self, g_open: float = 950.0, wait: bool = True, timeout_s: float = 4.0) -> GripperState:
        if self._arm is None or not self._arm.is_connected:
            return GripperState()
        self._arm.controller.release_adaptive_grasp(g_open=g_open)
        if wait:
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < timeout_s:
                if self._arm.controller.get_gripper_force_status().state == "IDLE":
                    break
                time.sleep(0.05)
        return self.get_state()

    def stop_force_control(self) -> None:
        if self._arm is not None and self._arm._ctrl is not None:
            self._arm._ctrl.stop_adaptive_grasp()
