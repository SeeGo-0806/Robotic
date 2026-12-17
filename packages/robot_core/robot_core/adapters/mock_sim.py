"""
robot_core.adapters.mock_sim — 零硬件依赖的跨平台虚拟适配器（用于无硬件开发、CI 回归与换机切换验证）

无需安装任何厂商 SDK 或连接真机，即可验证任意上层项目（采数 / 6D 标定 / 力控策略）的完整逻辑。
"""

from __future__ import annotations

import time
from typing import Any, Callable, List, Optional, Sequence, Tuple

import numpy as np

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
)
from robot_core.types import (
    ArmState,
    CameraFrame,
    CameraIntrinsicsData,
    GripperState,
    TactileFrame,
)


@AdapterRegistry.register_arm("mock_arm")
class MockArmAdapter(ArmAdapter):
    """纯数值虚拟机械臂适配器（支持任意 DOF，默认 6 轴）。"""

    def __init__(self, dof: int = 6, home_deg: Optional[Sequence[float]] = None, **_kw: Any) -> None:
        self._dof = int(dof)
        self._connected = False
        self._enabled = False
        self._speed = 25.0
        self._q_deg = list(home_deg) if home_deg is not None else [0.0, -55.0, -55.0, 0.0, -45.0, 0.0][: self._dof]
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
            timestamp=time.perf_counter(),
            status_msg="MockArm 在线" if self._connected else "MockArm 离线",
        )

    def set_enabled(self, enabled: bool) -> None:
        self._enabled = bool(enabled)

    def estop(self) -> None:
        pass

    def set_speed(self, speed: float) -> Tuple[float, str]:
        self._speed = float(np.clip(speed, 5.0, 100.0))
        return self._speed, "mock"

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        if not self._connected or not self._enabled:
            return False
        self._q_deg = [float(x) for x in joints_deg[: self._dof]]
        return True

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
        if not self._connected or not self._enabled:
            return False, "MockArm 未使能"
        self._ee_pos = [float(x) for x in xyz_m[:3]]
        return True, f"MockArm {mode} 到位"

    def safe_park(self) -> bool:
        self._q_deg = [0.0, -35.0, -45.0, 0.0, -25.0, 0.0][: self._dof]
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
            timestamp=time.perf_counter(),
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
            timestamp=time.perf_counter(),
        )

    def set_position(self, pos_0_1000: float, speed: Optional[float] = None, wait: bool = False) -> bool:
        if not self._connected:
            return False
        self._ctrl.stop()
        self._pos = float(np.clip(pos_0_1000, 0.0, 1000.0))
        return True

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
            timestamp=time.perf_counter(),
            status_msg="MockCamera 在线" if self._connected else "MockCamera 离线",
        )
