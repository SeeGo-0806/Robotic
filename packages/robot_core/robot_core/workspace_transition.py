"""Generic, UI-free, SDK-free workspace transition types and feedback validation (R06-B2)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Optional, Sequence, Tuple

import numpy as np

from robot_core.safety_config import finite_number


@dataclass(frozen=True)
class WorkspaceBounds:
    """Validated, immutable workspace fence intersected with global physical limits."""

    workspace_id: str
    label: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    table_z_m: float
    grasp_z_min: float

    def to_dict(self) -> Dict[str, Any]:
        return {
            "workspace_id": self.workspace_id,
            "label": self.label,
            "x_min": float(self.x_min),
            "x_max": float(self.x_max),
            "y_min": float(self.y_min),
            "y_max": float(self.y_max),
            "z_table_m": float(self.table_z_m),
            "z_clearance_m": float(self.grasp_z_min),
        }


@dataclass(frozen=True)
class FeedbackSample:
    """Single polled feedback snapshot tagged with session, sequence, and clock provenance."""

    session_id: int
    seq: int
    host_perf_t: float
    host_wall_t: float
    device_timestamp: Optional[float]
    angles_rad: Optional[Tuple[float, ...]]
    velocities_deg_s: Optional[Tuple[float, ...]]
    raw_valid: bool
    source: str = "sdk_poll"


@dataclass(frozen=True)
class WorkspaceSwitchResult:
    """Structured outcome of a workspace constraint transition.

    Note: ``cancel_confirmed=True`` confirms software cancellation only; it NEVER
    claims physical robot standstill (``physical_stop_confirmed`` stays ``False``).
    """

    ok: bool
    state: str  # ACTIVE | SWITCHING | FAULT | DISCONNECTED
    workspace_gen: int
    cancel_confirmed: bool
    physical_stop_confirmed: bool
    bounds_committed: bool
    motion_enabled: bool
    error_code: str
    reason: str
    active_workspace: Dict[str, Any]
    requested_workspace: Optional[Dict[str, Any]] = None
    details: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "ok": bool(self.ok),
            "state": self.state,
            "workspace_gen": int(self.workspace_gen),
            "cancel_confirmed": bool(self.cancel_confirmed),
            "physical_stop_confirmed": bool(self.physical_stop_confirmed),
            "bounds_committed": bool(self.bounds_committed),
            "motion_enabled": bool(self.motion_enabled),
            "error_code": self.error_code,
            "reason": self.reason,
            "active_workspace": dict(self.active_workspace),
            "requested_workspace": dict(self.requested_workspace) if self.requested_workspace is not None else None,
            "details": dict(self.details),
        }


def _finite_axis_tuple(values: Optional[Sequence[float]], size: int, label: str) -> Optional[Tuple[float, ...]]:
    if values is None:
        return None
    if not isinstance(values, (list, tuple, np.ndarray)) or np.shape(values) != (size,):
        raise ValueError(f"{label}: expected length {size}")
    return tuple(finite_number(v, label) for v in values)


def validate_post_switch_feedback(
    sample: Optional[FeedbackSample],
    *,
    expected_session_id: int,
    pre_switch_seq: int,
    pre_switch_device_ts: Optional[float],
    pre_switch_wall_t: float,
    now_wall_t: float,
    max_age_s: float = 0.25,
    require_settled_vel: bool = False,
    max_vel_deg_s: float = 2.0,
) -> Tuple[bool, str, str, Optional[np.ndarray]]:
    """Strictly validate post-switch feedback before enabling motion under a new workspace.

    Host poll timestamps are NOT accepted as proof of device sample freshness.
    """
    if sample is None:
        return False, "FEEDBACK_MISSING", "缺少切换后的新反馈样本", None
    if sample.session_id != expected_session_id:
        return False, "FEEDBACK_STALE_SESSION", "反馈来自旧连接会话，已拒绝", None
    if sample.seq <= pre_switch_seq:
        return False, "FEEDBACK_NOT_NEW", "未收到切换后新的反馈轮询样本", None
    if sample.source != "sdk_poll":
        return False, "FEEDBACK_SOURCE_INVALID", f"反馈来源无效 ({sample.source!r})，仅接受 sdk_poll", None
    if not sample.raw_valid:
        return False, "FEEDBACK_INVALID", "反馈原始关节数据无效或维度错误", None

    try:
        dev_ts = finite_number(sample.device_timestamp, "device_timestamp")
        now_t = finite_number(now_wall_t, "now_wall_t")
        pre_t = finite_number(pre_switch_wall_t, "pre_switch_wall_t")
        age_lim = finite_number(max_age_s, "max_age_s")
    except (TypeError, ValueError, OverflowError):
        return False, "FEEDBACK_TIMESTAMP_MISSING", "缺少有效的设备采样时间戳（主机轮询时间不可替代）", None

    if dev_ts <= 0.0:
        return False, "FEEDBACK_TIMESTAMP_MISSING", "设备采样时间戳非正，无法确认新鲜度", None
    if pre_switch_device_ts is not None:
        try:
            prev_dev_ts = finite_number(pre_switch_device_ts, "pre_switch_device_ts")
        except (TypeError, ValueError, OverflowError):
            prev_dev_ts = None
        if prev_dev_ts is not None and dev_ts <= prev_dev_ts:
            return False, "FEEDBACK_REPEATED", "设备采样时间戳未推进（重复或倒退），拒绝恢复", None
    if dev_ts > now_t:
        return False, "FEEDBACK_FUTURE", "设备采样时间位于未来，拒绝恢复", None
    if age_lim <= 0.0 or (now_t - dev_ts) > age_lim:
        return False, "FEEDBACK_STALE", f"设备采样已过期（滞后 {now_t - dev_ts:.3f}s > {age_lim:.3f}s）", None
    if dev_ts < pre_t:
        return False, "FEEDBACK_PRE_SWITCH", "设备采样时间早于切换开始时刻，拒绝复用切换前缓存", None

    try:
        angles = _finite_axis_tuple(sample.angles_rad, 6, "angles_rad")
    except (TypeError, ValueError, OverflowError):
        return False, "FEEDBACK_INVALID", "切换后关节角度形状错误或包含非有限/布尔值", None
    if angles is None:
        return False, "FEEDBACK_INVALID", "切换后关节角度缺失", None

    if require_settled_vel:
        try:
            vels = _finite_axis_tuple(sample.velocities_deg_s, 6, "velocities_deg_s")
        except (TypeError, ValueError, OverflowError):
            return False, "FIRMWARE_STOP_UNCONFIRMED", "固件运动在途且速度反馈无效，无法确认停止", None
        if vels is None:
            return False, "FIRMWARE_STOP_UNCONFIRMED", "固件运动在途且缺少速度反馈，无法确认停止", None
        max_v = max(abs(v) for v in vels)
        if max_v > max_vel_deg_s:
            return (
                False,
                "FIRMWARE_STOP_UNCONFIRMED",
                f"固件运动在途且最大关节速度 {max_v:.2f}°/s > {max_vel_deg_s:.2f}°/s，保持禁入",
                None,
            )

    return True, "NONE", "", np.asarray(angles, dtype=np.float64)
