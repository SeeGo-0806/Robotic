"""
robot_core.requirements — 通用任务级设备需求声明、连接结果与帧有效性检查（纯无 UI / 零硬件绑定）

设计原则：
  - 按逻辑设备名（`arm`、`gripper`、`tactile`、`camera:<name>`）声明需求，不绑定任何业务项目、
    Studio、操作系统或具体设备型号；
  - 明确区分「请求连接（可选，失败降级为 DEGRADED）」与「任务必需（缺失/离线/超时/过期即 FAILED）」；
  - 所有检查结果均为结构化枚举与数据类，上层绝不通过解析自然语言消息判断设备状态。
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

import numpy as np

from robot_core.types import CameraFrame, TactileFrame


def camera_device_key(name: str) -> str:
    """将逻辑相机名规范化为平台设备键（`camera:<name>`）。"""
    clean = str(name).strip()
    if clean.startswith("camera:"):
        return clean
    return f"camera:{clean}"


class DeviceStatus(str, Enum):
    """单个逻辑设备的检查状态。"""

    READY = "ready"
    DEGRADED = "degraded"
    FAILED = "failed"
    SKIPPED = "skipped"


class FailureReason(str, Enum):
    """机器可读的设备失败/降级原因码。"""

    NONE = "none"
    NOT_CONFIGURED = "not_configured"
    CONNECT_FAILED = "connect_failed"
    OFFLINE = "offline"
    FIRST_FRAME_TIMEOUT = "first_frame_timeout"
    INVALID_FRAME = "invalid_frame"
    STALE_FRAME = "stale_frame"
    UNAVAILABLE = "unavailable"


def _validate_timeouts(timeout: float, age: Optional[float]) -> None:
    if not math.isfinite(timeout) or timeout < 0:
        raise ValueError("first_frame_timeout_s 必须非负且有限")
    if age is not None and (not math.isfinite(age) or age <= 0):
        raise ValueError("max_frame_age_s 必须为有限正数")


@dataclass(frozen=True)
class CameraRequirement:
    """单路逻辑相机的必需/可选声明与帧有效性约束。"""

    name: str
    required: bool = True
    require_rgb: bool = True
    require_depth: bool = False
    min_valid_depth_ratio: float = 0.0
    depth_min_m: float = 0.01
    depth_max_m: float = 10.0
    first_frame_timeout_s: float = 2.0
    max_frame_age_s: Optional[float] = None

    def __post_init__(self) -> None:
        _validate_timeouts(self.first_frame_timeout_s, self.max_frame_age_s)
        if not 0 <= self.min_valid_depth_ratio <= 1:
            raise ValueError("min_valid_depth_ratio 超出 [0, 1]")
        if not 0 < self.depth_min_m < self.depth_max_m < math.inf:
            raise ValueError("无效深度范围")
        clean = self.name.strip()
        if clean.startswith("camera:"):
            clean = clean.split(":", 1)[1].strip()
        if not clean:
            raise ValueError("CameraRequirement.name 不能为空")
        object.__setattr__(self, "name", clean)

    @property
    def device_key(self) -> str:
        return camera_device_key(self.name)


@dataclass(frozen=True)
class TactileRequirement:
    """压触传感器的必需/可选声明与帧有效性约束。"""

    required: bool = True
    require_both_fingers: bool = False
    first_frame_timeout_s: float = 2.0
    max_frame_age_s: Optional[float] = None

    def __post_init__(self) -> None:
        _validate_timeouts(self.first_frame_timeout_s, self.max_frame_age_s)


@dataclass(frozen=True)
class TaskDeviceRequirements:
    """
    通用任务级设备需求声明。

    - `require_arm` / `require_gripper`：设为 True 时对应设备必须配置且在线，否则整体失败；
    - `optional_arm` / `optional_gripper`：设为 True 时尝试连接，失败记为 DEGRADED 不阻断任务；
    - `tactile`：为 None 时跳过；否则按 `tactile.required` 区分必需或可选降级；
    - `cameras`：按逻辑相机名列表声明各路相机的必需/可选与 RGB/深度/首帧/过期约束；
    - `release_on_failure`：连接阶段任一必需设备失败时，是否自动释放本次已成功连接的其他设备（不触发运动）。
    """

    require_arm: bool = False
    optional_arm: bool = False
    require_gripper: bool = False
    optional_gripper: bool = False
    tactile: Optional[TactileRequirement] = None
    cameras: Tuple[CameraRequirement, ...] = ()
    poll_interval_s: float = 0.02
    release_on_failure: bool = True

    def __post_init__(self) -> None:
        if not math.isfinite(self.poll_interval_s) or self.poll_interval_s <= 0:
            raise ValueError("poll_interval_s 必须为有限正数")
        cams = tuple(self.cameras)
        seen = set()
        for c in cams:
            if not isinstance(c, CameraRequirement):
                raise TypeError(f"cameras 元素必须为 CameraRequirement，收到: {type(c).__name__}")
            if c.name in seen:
                raise ValueError(f"cameras 中存在重复逻辑相机名: '{c.name}'")
            seen.add(c.name)
        object.__setattr__(self, "cameras", cams)

    @property
    def wants_arm(self) -> bool:
        return bool(self.require_arm or self.optional_arm)

    @property
    def wants_gripper(self) -> bool:
        return bool(self.require_gripper or self.optional_gripper)

    def required_device_keys(self) -> Tuple[str, ...]:
        keys = []
        if self.require_arm:
            keys.append("arm")
        if self.require_gripper:
            keys.append("gripper")
        if self.tactile is not None and self.tactile.required:
            keys.append("tactile")
        for cam in self.cameras:
            if cam.required:
                keys.append(cam.device_key)
        return tuple(keys)

    def optional_device_keys(self) -> Tuple[str, ...]:
        keys = []
        if self.optional_arm and not self.require_arm:
            keys.append("arm")
        if self.optional_gripper and not self.require_gripper:
            keys.append("gripper")
        if self.tactile is not None and not self.tactile.required:
            keys.append("tactile")
        for cam in self.cameras:
            if not cam.required:
                keys.append(cam.device_key)
        return tuple(keys)

    def requested_camera_names(self) -> Tuple[str, ...]:
        return tuple(cam.name for cam in self.cameras)


@dataclass(frozen=True)
class DeviceCheckResult:
    """单个逻辑设备的连接或运行时检查结果。"""

    device: str
    required: bool
    status: DeviceStatus
    reason: FailureReason = FailureReason.NONE
    connected: bool = False
    frame_valid: Optional[bool] = None
    frame_age_s: Optional[float] = None
    message: str = ""
    details: Dict[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.status == DeviceStatus.READY


@dataclass(frozen=True)
class PlatformReadinessResult:
    """整机连接或运行时就绪检查的结构化汇总结果。"""

    ok: bool
    devices: Dict[str, DeviceCheckResult] = field(default_factory=dict)
    released_on_failure: bool = False
    released_devices: Tuple[str, ...] = ()
    cleanup_errors: Dict[str, str] = field(default_factory=dict)

    @property
    def failed_required(self) -> Tuple[str, ...]:
        return tuple(
            k for k, v in self.devices.items() if v.required and v.status == DeviceStatus.FAILED
        )

    @property
    def degraded_optional(self) -> Tuple[str, ...]:
        return tuple(
            k for k, v in self.devices.items() if (not v.required) and v.status == DeviceStatus.DEGRADED
        )

    @property
    def reasons(self) -> Dict[str, FailureReason]:
        return {k: v.reason for k, v in self.devices.items() if v.reason != FailureReason.NONE}

    def to_message_report(self) -> Dict[str, str]:
        """生成兼容旧版 `Dict[str, str]` 的消息映射。"""
        out: Dict[str, str] = {}
        for k, v in self.devices.items():
            if v.status == DeviceStatus.SKIPPED:
                continue
            if v.message:
                out[k] = v.message
            else:
                out[k] = f"{v.status.value}:{v.reason.value}"
        return out


def validate_camera_frame(
    frame: Optional[CameraFrame],
    req: CameraRequirement,
    *,
    now: Optional[float] = None,
) -> Tuple[bool, FailureReason, Optional[float], str]:
    """校验单帧相机数据是否满足在线、RGB/有效深度及过期窗口约束。"""
    if frame is None or not bool(frame.connected):
        msg = frame.status_msg if frame is not None and frame.status_msg else f"相机 '{req.name}' 离线"
        return False, FailureReason.OFFLINE, None, msg

    if frame.name != req.name:
        return False, FailureReason.INVALID_FRAME, None, f"帧来源 {frame.name!r} 不匹配 {req.name!r}"
    if req.require_rgb:
        if frame.rgb is None:
            return False, FailureReason.INVALID_FRAME, None, f"相机 '{req.name}' 缺少 RGB 图像"
        rgb_arr = np.asarray(frame.rgb)
        if rgb_arr.size == 0 or rgb_arr.ndim != 3 or rgb_arr.shape[2] != 3:
            return False, FailureReason.INVALID_FRAME, None, f"相机 '{req.name}' RGB 图像尺寸无效"

    if req.require_depth:
        if frame.depth_m is None:
            return False, FailureReason.INVALID_FRAME, None, f"相机 '{req.name}' 缺少深度图"
        depth_arr = np.asarray(frame.depth_m)
        if depth_arr.size == 0 or depth_arr.ndim != 2 or (req.require_rgb and depth_arr.shape != rgb_arr.shape[:2]):
            return False, FailureReason.INVALID_FRAME, None, f"相机 '{req.name}' 深度图尺寸无效"
        valid_mask = np.isfinite(depth_arr) & (depth_arr >= req.depth_min_m) & (depth_arr <= req.depth_max_m)
        valid_count = int(np.count_nonzero(valid_mask))
        valid_ratio = valid_count / float(depth_arr.size)
        if valid_count == 0 or (req.min_valid_depth_ratio > 0.0 and valid_ratio < req.min_valid_depth_ratio):
            return (
                False,
                FailureReason.INVALID_FRAME,
                None,
                f"相机 '{req.name}' 有效深度不足 (valid={valid_count}, ratio={valid_ratio:.4f})",
            )

    age_s: Optional[float] = None
    if req.max_frame_age_s is not None:
        ts = float(frame.timestamp)
        if ts <= 0.0:
            return False, FailureReason.STALE_FRAME, None, f"相机 '{req.name}' 帧时间戳无效"
        now_ts = time.perf_counter() if now is None else float(now)
        age_s = now_ts - ts
        if not 0 <= age_s <= req.max_frame_age_s:
            return (
                False,
                FailureReason.STALE_FRAME,
                age_s,
                f"相机 '{req.name}' 帧已过期 (age={age_s:.3f}s > {req.max_frame_age_s:.3f}s)",
            )
    elif float(frame.timestamp) > 0.0 and now is not None:
        age_s = float(now) - float(frame.timestamp)

    return True, FailureReason.NONE, age_s, frame.status_msg or f"相机 '{req.name}' 帧有效"


def validate_tactile_frame(
    frame: Optional[TactileFrame],
    req: TactileRequirement,
    *,
    now: Optional[float] = None,
) -> Tuple[bool, FailureReason, Optional[float], str]:
    """校验单帧压触数据是否满足在线、有效数值及过期窗口约束。"""
    if frame is None or not bool(frame.connected):
        msg = frame.status_msg if frame is not None and frame.status_msg else "压触传感器离线"
        return False, FailureReason.OFFLINE, None, msg

    if req.require_both_fingers and not (bool(frame.connected_left) and bool(frame.connected_right)):
        return False, FailureReason.OFFLINE, None, "压触传感器未双指同时在线"

    if frame.connected_left:
        left_arr = np.asarray(frame.left_mn, dtype=np.float64)
        if left_arr.size == 0 or not bool(np.all(np.isfinite(left_arr))):
            return False, FailureReason.INVALID_FRAME, None, "压触左指帧数据无效"
    if frame.connected_right:
        right_arr = np.asarray(frame.right_mn, dtype=np.float64)
        if right_arr.size == 0 or not bool(np.all(np.isfinite(right_arr))):
            return False, FailureReason.INVALID_FRAME, None, "压触右指帧数据无效"

    age_s: Optional[float] = None
    if req.max_frame_age_s is not None:
        ts = float(frame.timestamp)
        if ts <= 0.0:
            return False, FailureReason.STALE_FRAME, None, "压触帧时间戳无效"
        now_ts = time.perf_counter() if now is None else float(now)
        age_s = now_ts - ts
        if not 0 <= age_s <= req.max_frame_age_s:
            return (
                False,
                FailureReason.STALE_FRAME,
                age_s,
                f"压触帧已过期 (age={age_s:.3f}s > {req.max_frame_age_s:.3f}s)",
            )
    elif float(frame.timestamp) > 0.0 and now is not None:
        age_s = float(now) - float(frame.timestamp)

    return True, FailureReason.NONE, age_s, frame.status_msg or "压触帧有效"


def wait_for_valid_frame(
    getter: Callable[[], Any],
    validator: Callable[[Any, float], Tuple[bool, FailureReason, Optional[float], str]],
    *,
    timeout_s: float,
    poll_interval_s: float = 0.02,
    clock: Callable[[], float] = time.perf_counter,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> Tuple[bool, FailureReason, Optional[float], str, Optional[FailureReason]]:
    """
    轮询传感器帧直到满足有效性约束或超时。

    返回 `(valid, reason, frame_age_s, message, last_invalid_reason)`：
      - 成功时返回 `(True, FailureReason.NONE, age_s, msg, None)`；
      - 超时时返回 `(False, FailureReason.FIRST_FRAME_TIMEOUT, last_age, msg, last_invalid_reason)`。
    """
    timeout = max(0.0, float(timeout_s))
    poll = max(0.0, float(poll_interval_s))
    deadline = float(clock()) + timeout
    last_reason: FailureReason = FailureReason.FIRST_FRAME_TIMEOUT
    last_age: Optional[float] = None
    last_msg: str = "未获取到有效首帧"

    while True:
        try:
            frame = getter()
            ok, reason, age_s, msg = validator(frame, float(clock()))
        except Exception as exc:
            last_reason = FailureReason.UNAVAILABLE
            last_age = None
            last_msg = f"读取帧异常: {exc}"
        else:
            if ok:
                # Zero means a single non-polling read. Never accept a late frame
                # from a blocking driver as proof it met a positive deadline.
                if timeout > 0 and clock() > deadline:
                    return False, FailureReason.FIRST_FRAME_TIMEOUT, age_s, "首帧返回超时", None
                return True, FailureReason.NONE, age_s, msg, None
            last_reason = reason
            last_age = age_s
            last_msg = msg

        remaining = deadline - float(clock())
        if remaining <= 0.0:
            return (
                False,
                FailureReason.FIRST_FRAME_TIMEOUT,
                last_age,
                f"首帧超时 ({timeout:.2f}s): {last_msg}",
                last_reason,
            )
        sleep_fn(min(poll, remaining) if poll > 0.0 else 0.0)


__all__ = [
    "camera_device_key",
    "DeviceStatus",
    "FailureReason",
    "CameraRequirement",
    "TactileRequirement",
    "TaskDeviceRequirements",
    "DeviceCheckResult",
    "PlatformReadinessResult",
    "validate_camera_frame",
    "validate_tactile_frame",
    "wait_for_valid_frame",
]
