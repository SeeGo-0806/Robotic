"""
robot_core.adapters.template_adapter — 新机械臂 / 新相机 / 新压触传感器「一次性接入模板」

换新硬件、换通信接口（CAN / Ethernet / ROS2 / TCP）或换 Linux 系统时：
    1. 复制本文件改名为你的硬件驱动名（例如 `franka_arm.py` / `so101_arm.py` / `orbbec_cam.py`）；
    2. 只需实现对应抽象基类里的几个标准方法，并用 `@AdapterRegistry.register_arm("your_name")` 注册；
    3. 在 `packages/robot_core/configs/profiles/` 新建 1 份 YAML 整机档案填入该驱动名；
    4. 上层所有项目（抓取采数、6D 标定、VLA 推理、上位机界面）零代码修改，切 YAML 即可运行！
"""

from __future__ import annotations

import time
from typing import Any, Optional, Sequence, Tuple

from robot_core.interfaces import ArmAdapter
from robot_core.types import ArmState


class TemplateNewArmAdapter(ArmAdapter):
    """示范如何用 < 60 行代码把一台全新机械臂接入 robot_core。"""

    def __init__(self, endpoint: str = "192.168.1.10", dof: int = 6, **_kw: Any) -> None:
        self._endpoint = endpoint
        self._dof = int(dof)
        self._connected = False
        self._enabled = False

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        # TODO: 在这里调用新机器的官方 SDK / CAN / Socket / ROS2 建立连接
        self._connected = True
        self._enabled = True
        return True, f"TemplateArm connected at {self._endpoint}"

    def disconnect(self, park_first: bool = True) -> None:
        if park_first and self._connected:
            self.safe_park()
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def get_state(self) -> ArmState:
        # TODO: 读取真实关节角、速度、力矩、末端 4x4 齐次矩阵 T_base_ee 并填入标准 ArmState
        return ArmState(connected=self._connected, enabled=self._enabled, dof=self._dof, timestamp=time.perf_counter())

    def set_enabled(self, enabled: bool) -> None:
        self._enabled = bool(enabled)

    def estop(self) -> None:
        # TODO: 触发新硬件急停或伺服锁停
        pass

    def set_speed(self, speed: float) -> Tuple[float, str]:
        return float(speed), "default"

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        # TODO: 结合 robot_core.motion.MultiAxisSCurveTrajectory 或原生接口下发平滑关节运动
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
        return True, "OK"
