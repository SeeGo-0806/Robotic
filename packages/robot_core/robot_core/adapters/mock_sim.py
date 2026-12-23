"""
robot_core.adapters.mock_sim — 零硬件依赖的跨平台虚拟适配器（用于无硬件开发、CI 回归与换机切换验证）

无需安装任何厂商 SDK 或连接真机，即可验证任意上层项目（采数 / 6D 标定 / 力控策略）的完整逻辑。
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, List, Optional, Sequence, Tuple

import numpy as np

from robot_core.action_result import (
    ActionErrorCode,
    ActionResult,
    ActionSource,
    ActionStatus,
    CompletionLevel,
    ExecutionStopped,
)
from robot_core.force_control import (
    AdaptiveTactileGripperController,
    TactileFeatures,
    TactileGraspProfile,
    extract_features_from_real_60pt,
)
from robot_core.interfaces import (
    AdapterRegistry,
    ArmAdapter,
    CameraAdapter,
    GripperAdapter,
    TactileAdapter,
    _parse_optional_finite,
    _parse_required_finite,
    _parse_required_finite_seq,
    _parse_timeout_s,
)
from robot_core.types import (
    ArmState,
    CameraFrame,
    CameraIntrinsicsData,
    GripperState,
    TactileFrame,
)


def _mock_time() -> dict:
    now = time.perf_counter()
    return dict(timestamp=now, sample_time_s=now, clock_domain="host.perf_counter")


@AdapterRegistry.register_arm("mock_arm")
class MockArmAdapter(ArmAdapter):
    """纯数值虚拟机械臂适配器（支持任意 DOF，默认 6 轴）。"""

    def __init__(self, dof: int = 6, home_deg: Optional[Sequence[float]] = None, **_kw: Any) -> None:
        self._dof = int(dof)
        if self._dof < 1:
            raise ValueError("MockArm dof must be positive")
        self._connected = False
        self._enabled = False
        self._speed = 25.0
        self._q_deg = list(home_deg) if home_deg is not None else [0.0, -55.0, -55.0, 0.0, -45.0, 0.0]
        self._q_deg = self._q_deg[:self._dof]
        if len(self._q_deg) < self._dof:
            self._q_deg.extend([0.0] * (self._dof - len(self._q_deg)))
        self._ee_pos = [0.30, 0.0, 0.20]

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self._connected = True
        self._enabled = True
        return True, f"MockArm ({self._dof}-DOF) 在线"

    def disconnect(self, park_first: bool = True) -> None:
        if park_first and self._connected:
            self.safe_park()
        self._connected = False
        self._enabled = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def get_state(self) -> ArmState:
        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = self._ee_pos
        return ArmState(
            connected=self._connected,
            enabled=self._enabled,
            control_mode="MOCK_MIT",
            dof=self._dof,
            joint_positions_rad=np.deg2rad(self._q_deg).tolist(),
            joint_positions_deg=list(self._q_deg),
            joint_velocities_rad_s=[0.0] * self._dof,
            joint_torques_nm=[0.0] * self._dof,
            temperatures_c=[32.0] * self._dof,
            ee_pos_m=list(self._ee_pos),
            ee_rpy_deg=[180.0, 0.0, -180.0],
            grasp_pos_m=list(self._ee_pos),
            T_base_ee=T.tolist(),
            busy=False,
            poll_hz=100.0,
            **_mock_time(),
            status_msg="MockArm 在线" if self._connected else "MockArm 离线",
        )

    def set_enabled(self, enabled: bool) -> None:
        self._enabled = bool(enabled)

    def estop(self) -> None:
        pass

    def set_speed(self, speed: float) -> Tuple[float, str]:
        self._speed = float(np.clip(speed, 5.0, 100.0))
        return self._speed, "mock"

    action_source = ActionSource.MOCK

    def move_joints_result(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> ActionResult:
        t0 = time.monotonic()
        vals, err = _parse_required_finite_seq(joints_deg, "joints_deg", expected_len=self._dof)
        if err is None:
            _, err = _parse_optional_finite(gripper, "gripper")
        if err is None:
            _, err = _parse_optional_finite(speed, "speed")
        if err is None:
            timeout_val, err = _parse_timeout_s(timeout_s, "timeout_s")
        else:
            timeout_val = None
        if err is not None:
            return ActionResult(
                action_type="move_joints",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.INVALID_ARGUMENT,
                message=err,
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"expected_dof": self._dof, "dispatched": False},
            )
        assert vals is not None and timeout_val is not None
        if not self._connected:
            return ActionResult(
                action_type="move_joints",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_CONNECTED,
                message="MockArm 未连接",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"dof": self._dof, "wait": bool(wait), "dispatched": False},
            )
        if not self._enabled:
            return ActionResult(
                action_type="move_joints",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_ENABLED,
                message="MockArm 未使能",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"dof": self._dof, "wait": bool(wait), "dispatched": False},
            )
        self._q_deg = vals
        details = {"dof": self._dof, "wait": bool(wait), "timeout_s": timeout_val, "dispatched": True}
        if not wait:
            return ActionResult(
                action_type="move_joints",
                status=ActionStatus.SUBMITTED,
                completion_level=CompletionLevel.SUBMISSION,
                error_code=ActionErrorCode.NONE,
                message="MockArm 关节目标已提交（模拟）",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details=details,
            )
        return ActionResult(
            action_type="move_joints",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            error_code=ActionErrorCode.NONE,
            message="MockArm 关节运动模拟完成",
            source=ActionSource.MOCK,
            started_at=t0,
            finished_at=time.monotonic(),
            execution_stopped=ExecutionStopped.TRUE,
            details=details,
        )

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        res = self.move_joints_result(joints_deg, gripper=gripper, speed=speed, wait=wait, timeout_s=timeout_s)
        return res.submitted if not wait else res.succeeded

    def move_cartesian_result(
        self,
        xyz_m: Sequence[float],
        mode: str = "MoveL",
        arch_clearance_m: float = 0.06,
        gripper_end: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 20.0,
    ) -> ActionResult:
        t0 = time.monotonic()
        vals, err = _parse_required_finite_seq(xyz_m, "xyz_m", expected_len=3)
        if err is None:
            _, err = _parse_required_finite(arch_clearance_m, "arch_clearance_m", non_negative=True)
        if err is None:
            _, err = _parse_optional_finite(gripper_end, "gripper_end")
        if err is None:
            _, err = _parse_optional_finite(speed, "speed")
        if err is None:
            timeout_val, err = _parse_timeout_s(timeout_s, "timeout_s")
        else:
            timeout_val = None
        if err is not None:
            return ActionResult(
                action_type="move_cartesian",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.INVALID_ARGUMENT,
                message=err,
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"mode": str(mode), "dispatched": False},
            )
        assert vals is not None and timeout_val is not None
        if not self._connected:
            return ActionResult(
                action_type="move_cartesian",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_CONNECTED,
                message="MockArm 未连接",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"mode": str(mode), "wait": bool(wait), "dispatched": False},
            )
        if not self._enabled:
            return ActionResult(
                action_type="move_cartesian",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_ENABLED,
                message="MockArm 未使能",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"mode": str(mode), "wait": bool(wait), "dispatched": False},
            )
        self._ee_pos = vals
        details = {"mode": str(mode), "wait": bool(wait), "timeout_s": timeout_val, "dispatched": True}
        if not wait:
            return ActionResult(
                action_type="move_cartesian",
                status=ActionStatus.SUBMITTED,
                completion_level=CompletionLevel.SUBMISSION,
                error_code=ActionErrorCode.NONE,
                message=f"MockArm {mode} 已提交（模拟）",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details=details,
            )
        return ActionResult(
            action_type="move_cartesian",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            error_code=ActionErrorCode.NONE,
            message=f"MockArm {mode} 到位",
            source=ActionSource.MOCK,
            started_at=t0,
            finished_at=time.monotonic(),
            execution_stopped=ExecutionStopped.TRUE,
            details=details,
        )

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
        res = self.move_cartesian_result(
            xyz_m,
            mode=mode,
            arch_clearance_m=arch_clearance_m,
            gripper_end=gripper_end,
            speed=speed,
            wait=wait,
            timeout_s=timeout_s,
        )
        return (res.submitted if not wait else res.succeeded), res.message

    def safe_park(self) -> bool:
        park = [0.0, -35.0, -45.0, 0.0, -25.0, 0.0]
        self._q_deg = park[:self._dof] + [0.0] * max(0, self._dof - len(park))
        return True


@AdapterRegistry.register_tactile("mock_tactile")
class MockTactileAdapter(TactileAdapter):
    """可注入虚拟物体刚度/接触面积模型的压触适配器（便于离线调试力控与上层策略）。"""

    def __init__(self, **_kw: Any) -> None:
        self._connected = False
        self._left = np.zeros(60, dtype=np.float32)
        self._right = np.zeros(60, dtype=np.float32)
        xs = np.linspace(5.0, 55.0, 10)
        ys = np.linspace(-15.0, 15.0, 6)
        gx, gy = np.meshgrid(xs, ys)
        self._taxels = np.stack([gx.ravel(), gy.ravel()], axis=-1).astype(np.float64)

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self._connected = True
        return True, "MockTactile (60+60) 在线"

    def disconnect(self) -> None:
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def set_synthetic_contact(self, total_force_mn: float, active_taxels: int = 12) -> None:
        """测试辅助：向左右指注入指定总力与有效接触面积。"""
        self._left[:] = 0.0
        self._right[:] = 0.0
        n_side = max(1, min(60, int(active_taxels) // 2))
        per = max(0.0, float(total_force_mn)) / float(n_side)
        self._left[:n_side] = per
        self._right[:n_side] = per

    def get_frame(self) -> TactileFrame:
        return TactileFrame(
            connected_left=self._connected,
            connected_right=self._connected,
            left_mn=self._left.copy(),
            right_mn=self._right.copy(),
            taxels_left_mm=self._taxels,
            taxels_right_mm=self._taxels,
            fps=60.0 if self._connected else 0.0,
            **_mock_time(),
            source="mock" if self._connected else "disconnected",
            status_msg="MockTactile 在线" if self._connected else "MockTactile 离线",
        )

    def zero(self, wait_s: float = 0.0) -> None:
        self._left[:] = 0.0
        self._right[:] = 0.0


@AdapterRegistry.register_gripper("mock_gripper")
class MockGripperAdapter(GripperAdapter):
    """虚拟夹爪适配器（内置 50 Hz 最小充分力闭环，用于跨机/CI 离线闭环测试）。"""

    def __init__(self, **_kw: Any) -> None:
        self._connected = False
        self._pos = 950.0
        self._ctrl = AdaptiveTactileGripperController(TactileGraspProfile())
        self._tactile_fn: Optional[Callable[[], TactileFeatures]] = None

    def bind_tactile_source(self, fn: Callable[[], TactileFeatures]) -> None:
        self._tactile_fn = fn

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self._connected = True
        return True, "MockGripper 在线"

    def disconnect(self) -> None:
        self._ctrl.stop()
        self._connected = False

    def get_state(self) -> GripperState:
        st = self._ctrl.get_status()
        return GripperState(
            connected=self._connected,
            position=float(self._pos),
            opening_mm=round(float(self._pos) * 0.1, 1),
            torque_nm=0.0,
            temperature_c=32.0,
            force_ctrl_state=st.state,
            force_mn=st.force_mn,
            target_force_mn=st.target_force_mn,
            kp_cmd=st.kp7_cmd,
            slip_events=st.slip_events,
            force_ctrl_msg=st.message,
            **_mock_time(),
        )

    def set_speed(self, gripper_speed: float) -> float:
        self._gripper_speed = float(np.clip(gripper_speed, 5.0, 300.0))
        return self._gripper_speed

    action_source = ActionSource.MOCK

    def set_position_result(
        self,
        pos_0_1000: float,
        speed: Optional[float] = None,
        wait: bool = False,
    ) -> ActionResult:
        t0 = time.monotonic()
        pos_val, err = _parse_required_finite(pos_0_1000, "pos_0_1000")
        if err is None:
            speed_val, err = _parse_optional_finite(speed, "speed")
        else:
            speed_val = None
        if err is not None:
            return ActionResult(
                action_type="set_gripper_position",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.INVALID_ARGUMENT,
                message=err,
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"dispatched": False},
            )
        assert pos_val is not None
        if not self._connected:
            return ActionResult(
                action_type="set_gripper_position",
                status=ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_CONNECTED,
                message="MockGripper 未连接",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"target_pos": pos_val, "wait": bool(wait), "dispatched": False},
            )
        self._ctrl.stop()
        self._pos = float(np.clip(pos_val, 0.0, 1000.0))
        details: dict[str, Any] = {"target_pos": self._pos, "wait": bool(wait), "dispatched": True}
        if speed_val is not None:
            details["speed"] = speed_val
        if not wait:
            return ActionResult(
                action_type="set_gripper_position",
                status=ActionStatus.SUBMITTED,
                completion_level=CompletionLevel.SUBMISSION,
                error_code=ActionErrorCode.NONE,
                message="MockGripper 目标已提交（模拟）",
                source=ActionSource.MOCK,
                started_at=t0,
                finished_at=time.monotonic(),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details=details,
            )
        return ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            error_code=ActionErrorCode.NONE,
            message="MockGripper 位置设置模拟完成",
            source=ActionSource.MOCK,
            started_at=t0,
            finished_at=time.monotonic(),
            execution_stopped=ExecutionStopped.TRUE,
            details=details,
        )

    def set_position(self, pos_0_1000: float, speed: Optional[float] = None, wait: bool = False) -> bool:
        res = self.set_position_result(pos_0_1000, speed=speed, wait=wait)
        return res.submitted if not wait else res.succeeded

    def start_adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        self._ctrl.start_grasp(self._pos)
        for _ in range(int(timeout_s / 0.02)):
            feat = self._tactile_fn() if self._tactile_fn is not None else TactileFeatures(valid=False)
            g_cmd, _, st = self._ctrl.step(0.02, self._pos, feat, m7_temp_c=32.0)
            self._pos = self._pos + 0.45 * (g_cmd - self._pos)
            if st.state in ("HOLDING", "EMPTY", "SAFETY_STOP"):
                break
        return self.get_state()

    def stop_force_control(self) -> None:
        self._ctrl.stop()


@AdapterRegistry.register_camera("mock_camera")
class MockCameraAdapter(CameraAdapter):
    """虚拟 RGB-D 相机适配器（输出合成图像与标准内参，零硬件依赖）。"""

    def __init__(self, name: str = "wrist", width: int = 640, height: int = 480, **_kw: Any) -> None:
        self._name = str(name)
        self._w = int(width)
        self._h = int(height)
        self._connected = False

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self._connected = True
        return True, f"MockCamera ({self._name} {self._w}x{self._h}) 在线"

    def disconnect(self) -> None:
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def get_frame(self) -> CameraFrame:
        return CameraFrame(
            name=self._name,
            connected=self._connected,
            rgb=np.zeros((self._h, self._w, 3), dtype=np.uint8) if self._connected else None,
            depth_m=np.full((self._h, self._w), 0.30, dtype=np.float32) if self._connected else None,
            intrinsics=CameraIntrinsicsData(
                width=self._w, height=self._h, fx=430.0, fy=430.0, cx=self._w * 0.5, cy=self._h * 0.5
            ),
            fps=30.0 if self._connected else 0.0,
            **_mock_time(),
            status_msg="MockCamera 在线" if self._connected else "MockCamera 离线",
        )
