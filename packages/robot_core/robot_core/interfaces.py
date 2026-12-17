"""
robot_core.interfaces — 四大硬件抽象协议（Arm / Gripper / Camera / Tactile）与适配器注册表

核心理念：
    「写一次底层适配器，所有上层业务零修改跨机/跨系统复用。」
    - 换新机械臂（如 Franka / UR / SO-101 / YAM / Alicia-D / ROS2 机械臂）：只需继承 `ArmAdapter` 并注册名称；
    - 换新夹爪（如 Robotiq / 大寰 / 灵巧手）：只需继承 `GripperAdapter` 并注册；
    - 换新相机（如 Orbbec / ZED / USB 相机）：只需继承 `CameraAdapter` 并注册；
    - 换新压触传感器（如 GelSight / DIGIT / 其它阵列表皮）：只需继承 `TactileAdapter` 并注册。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Type

from robot_core.types import ArmState, CameraFrame, GripperState, TactileFrame


class ArmAdapter(ABC):
    """机械臂底层驱动抽象基类（封装通信、电机控制、限位与轨迹流控）。"""

    @abstractmethod
    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        """建立底层硬件或仿真连接。"""

    @abstractmethod
    def disconnect(self, park_first: bool = True) -> None:
        """安全断开连接（park_first=True 时先低速安全停泊防掉落）。"""

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """是否在线。"""

    @abstractmethod
    def get_state(self) -> ArmState:
        """读取最新机械臂实时状态。"""

    @abstractmethod
    def set_enabled(self, enabled: bool) -> None:
        """使能/失能伺服。"""

    @abstractmethod
    def estop(self) -> None:
        """急停：立刻中止轨迹并锁停当前姿态。"""

    @abstractmethod
    def set_speed(self, speed: float) -> Tuple[float, str]:
        """设置运动速度（可内部自动查表切换对应速度段伺服/MIT 参数）。"""

    @abstractmethod
    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        """关节空间平滑运动。"""

    @abstractmethod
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
        """笛卡尔空间直线/门型安全运动。"""

    def safe_park(self) -> bool:
        """平滑回安全停泊位（子类可按各自安全位覆写）。"""
        return True


class GripperAdapter(ABC):
    """夹爪底层抽象基类（支持独立夹爪或复用机械臂末端集成夹爪）。"""

    @abstractmethod
    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        """连接夹爪（若与机械臂同总线，可直接绑定 arm_adapter）。"""

    @abstractmethod
    def disconnect(self) -> None:
        """断开夹爪连接。"""

    @abstractmethod
    def get_state(self) -> GripperState:
        """获取夹爪开合度、温度与压触力控实时状态。"""

    @abstractmethod
    def set_position(
        self,
        pos_0_1000: float,
        speed: Optional[float] = None,
        wait: bool = False,
    ) -> bool:
        """开环设置夹爪目标位置 [0=全闭, 1000=全开]。"""

    def start_adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        """启动压触自适应闭环抓取（由具体适配器或平台编排实现）。"""
        raise NotImplementedError("当前夹爪适配器未实现压触自适应抓取")

    def release(self, g_open: float = 950.0, wait: bool = True, timeout_s: float = 4.0) -> GripperState:
        """柔顺松开物体。"""
        self.set_position(g_open, wait=wait)
        return self.get_state()

    def stop_force_control(self) -> None:
        """退出实时压触恒力闭环。"""


class CameraAdapter(ABC):
    """相机底层抽象基类（统一 RGB-D、内参与掉线重连）。"""

    @abstractmethod
    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        """启动相机取流。"""

    @abstractmethod
    def disconnect(self) -> None:
        """停止取流并释放设备。"""

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """相机是否在线出图。"""

    @abstractmethod
    def get_frame(self) -> CameraFrame:
        """获取最新一帧 RGB-D + 内参。"""


class TactileAdapter(ABC):
    """压触电子皮肤底层抽象基类（统一多点力数组读取、自动探测与动态归零）。"""

    @abstractmethod
    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        """连接压触传感器。"""

    @abstractmethod
    def disconnect(self) -> None:
        """停止压触轮询并释放串口/总线。"""

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """压触是否在线。"""

    @abstractmethod
    def get_frame(self) -> TactileFrame:
        """获取最新压触力数组与采样点毫米坐标。"""

    @abstractmethod
    def zero(self, wait_s: float = 0.35) -> None:
        """空载动态归零。"""


# ==============================================================================
# 全局适配器插件注册表（YAML 档案按名字动态装配，换硬件只需注册新名字）
# ==============================================================================
class AdapterRegistry:
    """按硬件类型与驱动名解耦注册/实例化四大适配器。"""

    _arms: Dict[str, Type[ArmAdapter]] = {}
    _grippers: Dict[str, Type[GripperAdapter]] = {}
    _cameras: Dict[str, Type[CameraAdapter]] = {}
    _tactiles: Dict[str, Type[TactileAdapter]] = {}

    @classmethod
    def register_arm(cls, name: str) -> Callable[[Type[ArmAdapter]], Type[ArmAdapter]]:
        def _deco(sub: Type[ArmAdapter]) -> Type[ArmAdapter]:
            cls._arms[name.strip().lower()] = sub
            return sub
        return _deco

    @classmethod
    def register_gripper(cls, name: str) -> Callable[[Type[GripperAdapter]], Type[GripperAdapter]]:
        def _deco(sub: Type[GripperAdapter]) -> Type[GripperAdapter]:
            cls._grippers[name.strip().lower()] = sub
            return sub
        return _deco

    @classmethod
    def register_camera(cls, name: str) -> Callable[[Type[CameraAdapter]], Type[CameraAdapter]]:
        def _deco(sub: Type[CameraAdapter]) -> Type[CameraAdapter]:
            cls._cameras[name.strip().lower()] = sub
            return sub
        return _deco

    @classmethod
    def register_tactile(cls, name: str) -> Callable[[Type[TactileAdapter]], Type[TactileAdapter]]:
        def _deco(sub: Type[TactileAdapter]) -> Type[TactileAdapter]:
            cls._tactiles[name.strip().lower()] = sub
            return sub
        return _deco

    @classmethod
    def create_arm(cls, adapter_name: str, /, **kwargs: Any) -> ArmAdapter:
        key = adapter_name.strip().lower()
        if key not in cls._arms:
            raise KeyError(f"未注册机械臂适配器 '{adapter_name}'，可用列表: {sorted(cls._arms)}")
        return cls._arms[key](**kwargs)

    @classmethod
    def create_gripper(cls, adapter_name: str, /, **kwargs: Any) -> GripperAdapter:
        key = adapter_name.strip().lower()
        if key not in cls._grippers:
            raise KeyError(f"未注册夹爪适配器 '{adapter_name}'，可用列表: {sorted(cls._grippers)}")
        return cls._grippers[key](**kwargs)

    @classmethod
    def create_camera(cls, adapter_name: str, /, **kwargs: Any) -> CameraAdapter:
        key = adapter_name.strip().lower()
        if key not in cls._cameras:
            raise KeyError(f"未注册相机适配器 '{adapter_name}'，可用列表: {sorted(cls._cameras)}")
        return cls._cameras[key](**kwargs)

    @classmethod
    def create_tactile(cls, adapter_name: str, /, **kwargs: Any) -> TactileAdapter:
        key = adapter_name.strip().lower()
        if key not in cls._tactiles:
            raise KeyError(f"未注册压触适配器 '{adapter_name}'，可用列表: {sorted(cls._tactiles)}")
        return cls._tactiles[key](**kwargs)

    @classmethod
    def list_registered(cls) -> Dict[str, List[str]]:
        return {
            "arm": sorted(cls._arms),
            "gripper": sorted(cls._grippers),
            "camera": sorted(cls._cameras),
            "tactile": sorted(cls._tactiles),
        }
