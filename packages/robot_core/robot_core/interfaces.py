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
import math
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Type

from robot_core.action_result import (
    ActionErrorCode,
    ActionResult,
    ActionSource,
    ActionStatus,
    CompletionLevel,
    ExecutionStopped,
    wrap_legacy_bool_action,
)
from robot_core.types import ArmState, CameraFrame, GripperState, TactileFrame


def _reject_invalid_arg(action_type: str, source: ActionSource, t0: float, msg: str) -> ActionResult:
    return ActionResult(
        action_type=action_type,
        status=ActionStatus.REJECTED,
        completion_level=CompletionLevel.NONE,
        error_code=ActionErrorCode.INVALID_ARGUMENT,
        message=msg,
        source=source,
        started_at=t0,
        finished_at=max(t0, time.monotonic()),
        execution_stopped=ExecutionStopped.UNKNOWN,
        details={"dispatched": False},
    )


def _parse_required_finite(
    val: Any,
    name: str,
    *,
    non_negative: bool = False,
    max_value: Optional[float] = None,
) -> Tuple[Optional[float], Optional[str]]:
    """校验并转换必填有限数值（拒绝 None、bool、非数值、NaN/Inf 及越界值）。"""
    if val is None or isinstance(val, bool) or not isinstance(val, (int, float)):
        return None, f"{name} 必须为有限数值，收到: {val!r}"
    fval = float(val)
    if not math.isfinite(fval):
        return None, f"{name} 不能为 NaN 或 Infinity"
    if non_negative and fval < 0.0:
        return None, f"{name} 不能为负数"
    if max_value is not None and fval > max_value:
        return None, f"{name} ({fval}) 超出本机等待上限 ({max_value})"
    return fval, None


def _parse_optional_finite(
    val: Any,
    name: str,
    *,
    non_negative: bool = False,
    max_value: Optional[float] = None,
) -> Tuple[Optional[float], Optional[str]]:
    """校验并转换可选有限数值（允许 None，非 None 时走严格必填校验）。"""
    if val is None:
        return None, None
    return _parse_required_finite(val, name, non_negative=non_negative, max_value=max_value)


def _parse_timeout_s(val: Any, name: str = "timeout_s") -> Tuple[Optional[float], Optional[str]]:
    """校验并转换必填等待超时（非负、有限且不超过运行时 threading.TIMEOUT_MAX）。"""
    return _parse_required_finite(val, name, non_negative=True, max_value=float(threading.TIMEOUT_MAX))


def _parse_required_finite_seq(
    seq: Any,
    name: str,
    *,
    expected_len: Optional[int] = None,
) -> Tuple[Optional[List[float]], Optional[str]]:
    """校验并转换必填有限数值序列，返回已验证的 list[float] 副本（禁止元素为 None）。"""
    if seq is None or isinstance(seq, (str, bytes, bytearray)):
        return None, f"{name} 必须为数值序列"
    try:
        raw = list(seq)
    except TypeError:
        return None, f"{name} 必须为数值序列"
    if not raw:
        return None, f"{name} 不能为空"
    if expected_len is not None and len(raw) != expected_len:
        return None, f"{name} 长度应为 {expected_len}，收到 {len(raw)}"
    out: List[float] = []
    for i, item in enumerate(raw):
        fval, err = _parse_required_finite(item, f"{name}[{i}]")
        if err is not None:
            return None, err
        assert fval is not None
        out.append(fval)
    return out, None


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

    def move_joints_result(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> ActionResult:
        """结构化关节运动接口（默认兼容回退：先校验并转换全部输入，再执行一次旧 `move_joints`）。"""
        t0 = time.monotonic()
        src = getattr(self, "action_source", ActionSource.UNKNOWN)
        joints_vals, err = _parse_required_finite_seq(joints_deg, "joints_deg")
        if err is not None:
            return _reject_invalid_arg("move_joints", src, t0, err)
        grip_val, err = _parse_optional_finite(gripper, "gripper")
        if err is not None:
            return _reject_invalid_arg("move_joints", src, t0, err)
        speed_val, err = _parse_optional_finite(speed, "speed")
        if err is not None:
            return _reject_invalid_arg("move_joints", src, t0, err)
        timeout_val, err = _parse_timeout_s(timeout_s, "timeout_s")
        if err is not None:
            return _reject_invalid_arg("move_joints", src, t0, err)
        assert joints_vals is not None and timeout_val is not None
        ok = bool(self.move_joints(joints_vals, gripper=grip_val, speed=speed_val, wait=wait, timeout_s=timeout_val))
        t1 = time.monotonic()
        return wrap_legacy_bool_action(
            "move_joints",
            ok,
            wait=wait,
            source=src,
            started_at=t0,
            finished_at=t1,
            details={"dof": len(joints_vals), "wait": bool(wait), "timeout_s": timeout_val},
        )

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
        """结构化笛卡尔运动接口（默认兼容回退：先校验并转换全部输入，再执行一次旧 `move_cartesian`）。"""
        t0 = time.monotonic()
        src = getattr(self, "action_source", ActionSource.UNKNOWN)
        xyz_vals, err = _parse_required_finite_seq(xyz_m, "xyz_m", expected_len=3)
        if err is not None:
            return _reject_invalid_arg("move_cartesian", src, t0, err)
        clear_val, err = _parse_required_finite(arch_clearance_m, "arch_clearance_m", non_negative=True)
        if err is not None:
            return _reject_invalid_arg("move_cartesian", src, t0, err)
        grip_val, err = _parse_optional_finite(gripper_end, "gripper_end")
        if err is not None:
            return _reject_invalid_arg("move_cartesian", src, t0, err)
        speed_val, err = _parse_optional_finite(speed, "speed")
        if err is not None:
            return _reject_invalid_arg("move_cartesian", src, t0, err)
        timeout_val, err = _parse_timeout_s(timeout_s, "timeout_s")
        if err is not None:
            return _reject_invalid_arg("move_cartesian", src, t0, err)
        assert xyz_vals is not None and clear_val is not None and timeout_val is not None
        ok, msg = self.move_cartesian(
            xyz_vals,
            mode=mode,
            arch_clearance_m=clear_val,
            gripper_end=grip_val,
            speed=speed_val,
            wait=wait,
            timeout_s=timeout_val,
        )
        t1 = time.monotonic()
        return wrap_legacy_bool_action(
            "move_cartesian",
            bool(ok),
            wait=wait,
            source=src,
            started_at=t0,
            finished_at=t1,
            message=str(msg),
            details={"mode": str(mode), "wait": bool(wait), "timeout_s": timeout_val},
        )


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

    def set_position_result(
        self,
        pos_0_1000: float,
        speed: Optional[float] = None,
        wait: bool = False,
    ) -> ActionResult:
        """结构化夹爪位置设置接口（默认兼容回退：先校验并转换全部输入，再执行一次旧 `set_position`）。"""
        t0 = time.monotonic()
        src = getattr(self, "action_source", ActionSource.UNKNOWN)
        pos_val, err = _parse_required_finite(pos_0_1000, "pos_0_1000")
        if err is not None:
            return _reject_invalid_arg("set_gripper_position", src, t0, err)
        speed_val, err = _parse_optional_finite(speed, "speed")
        if err is not None:
            return _reject_invalid_arg("set_gripper_position", src, t0, err)
        assert pos_val is not None
        ok = bool(self.set_position(pos_val, speed=speed_val, wait=wait))
        t1 = time.monotonic()
        return wrap_legacy_bool_action(
            "set_gripper_position",
            ok,
            wait=wait,
            source=src,
            started_at=t0,
            finished_at=t1,
            details={"target_pos": pos_val, "wait": bool(wait)},
        )

    def set_speed(self, gripper_speed: float) -> float:
        """设置夹爪手动开合速度（默认范围 5~300，具体适配器可覆写）。"""
        return float(max(5.0, min(300.0, float(gripper_speed))))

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
