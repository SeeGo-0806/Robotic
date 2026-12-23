"""
robot_core.shutdown_policy — 通用退出判定、急停记录与资源生命周期清理契约（P0-03C）

设计原则：
  - 零 UI、零 Studio、零操作系统与具体机械臂依赖，可被所有科研项目（Grasp / Real2Sim / 模仿学习等）直接复用；
  - 区分单次动作结果 (`ActionResult`)、平台/实验退出结果 (`ShutdownReport`) 与物理停止证据 (`physical_stop_confirmed`)；
  - 禁止仅凭夹爪开度数值、过期缓存或等待时长推断“空手”；
  - 异常、Ctrl+C、急停、断联、超时、持物或状态未知时，一律禁止新增业务动作、自动松爪与自动停泊；
  - 清理子步骤彼此独立隔离，保留原始异常并汇总逐项清理错误与未完成句柄。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import json
import math
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

SHUTDOWN_REPORT_SCHEMA_VERSION = "1.0"


class ExitReason(str, Enum):
    NORMAL = "normal"
    USER_QUIT = "user_quit"
    WINDOW_CLOSED = "window_closed"
    KEYBOARD_INTERRUPT = "keyboard_interrupt"
    EXCEPTION = "exception"
    ESTOP = "estop"
    DISCONNECT_REQUEST = "disconnect_request"
    DEVICE_LOST = "device_lost"
    TIMEOUT = "timeout"
    UNKNOWN = "unknown"


class HoldingStatus(str, Enum):
    CONFIRMED_EMPTY = "confirmed_empty"
    HOLDING = "holding"
    SUSPECTED_HOLDING = "suspected_holding"
    UNKNOWN = "unknown"


class TeardownStatus(str, Enum):
    COMPLETED = "completed"
    PARTIAL = "partial"
    INCOMPLETE_BLOCKED = "incomplete_blocked"
    FAILED = "failed"


_PARK_ELIGIBLE_REASONS = frozenset({
    ExitReason.NORMAL,
    ExitReason.USER_QUIT,
    ExitReason.DISCONNECT_REQUEST,
})

_MANUAL_CHECK_REASONS = frozenset({
    ExitReason.ESTOP,
    ExitReason.EXCEPTION,
    ExitReason.KEYBOARD_INTERRUPT,
    ExitReason.DEVICE_LOST,
    ExitReason.TIMEOUT,
})


@dataclass(frozen=True)
class ExitMotionDecision:
    """退出阶段运动许可判定结果（与单次动作执行结果分离）。"""

    allow_park: bool
    allow_auto_release: bool
    manual_intervention_required: bool
    holding_status: HoldingStatus
    reasons: Tuple[str, ...] = ()

    def to_dict(self) -> Dict[str, Any]:
        return {
            "allow_park": bool(self.allow_park),
            "allow_auto_release": bool(self.allow_auto_release),
            "manual_intervention_required": bool(self.manual_intervention_required),
            "holding_status": self.holding_status.value,
            "reasons": list(self.reasons),
        }


@dataclass
class ResourceCleanupRecord:
    """单个资源/子步骤的清理结果记录。"""

    resource: str
    attempted: bool = True
    completed: bool = True
    skipped_reason: str = ""
    still_alive: bool = False
    error: Optional[str] = None
    error_type: Optional[str] = None
    duration_s: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        dur = float(self.duration_s)
        if not math.isfinite(dur) or dur < 0.0:
            dur = 0.0
        return {
            "resource": str(self.resource),
            "attempted": bool(self.attempted),
            "completed": bool(self.completed),
            "skipped_reason": str(self.skipped_reason),
            "still_alive": bool(self.still_alive),
            "error": self.error,
            "error_type": self.error_type,
            "duration_s": dur,
        }


@dataclass
class ShutdownReport:
    """平台或应用退出/断开的完整结构化清理报告。"""

    exit_reason: ExitReason
    status: TeardownStatus
    park_requested: bool
    park_allowed: bool
    park_executed: bool
    park_confirmed: bool
    holding_status: HoldingStatus
    manual_intervention_required: bool
    physical_stop_confirmed: bool = False
    motion_decision_reasons: Tuple[str, ...] = ()
    original_exception: Optional[str] = None
    original_exception_type: Optional[str] = None
    resources: List[ResourceCleanupRecord] = field(default_factory=list)
    incomplete_resources: List[str] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)
    started_at: float = 0.0
    finished_at: float = 0.0
    duration_s: float = 0.0
    message: str = ""
    schema_version: str = SHUTDOWN_REPORT_SCHEMA_VERSION

    @property
    def ok(self) -> bool:
        return (
            self.status == TeardownStatus.COMPLETED
            and not self.errors
            and not self.incomplete_resources
        )

    @property
    def has_errors(self) -> bool:
        return bool(self.errors)

    @property
    def has_incomplete_resources(self) -> bool:
        return bool(self.incomplete_resources)

    def to_dict(self) -> Dict[str, Any]:
        def _safe_float(v: float) -> float:
            f = float(v)
            return f if math.isfinite(f) and f >= 0.0 else 0.0

        return {
            "schema_version": str(self.schema_version),
            "exit_reason": self.exit_reason.value,
            "status": self.status.value,
            "ok": self.ok,
            "park_requested": bool(self.park_requested),
            "park_allowed": bool(self.park_allowed),
            "park_executed": bool(self.park_executed),
            "park_confirmed": bool(self.park_confirmed),
            "holding_status": self.holding_status.value,
            "manual_intervention_required": bool(self.manual_intervention_required),
            "physical_stop_confirmed": bool(self.physical_stop_confirmed),
            "motion_decision_reasons": list(self.motion_decision_reasons),
            "original_exception": self.original_exception,
            "original_exception_type": self.original_exception_type,
            "resources": [r.to_dict() for r in self.resources],
            "incomplete_resources": list(self.incomplete_resources),
            "errors": list(self.errors),
            "started_at": _safe_float(self.started_at),
            "finished_at": _safe_float(self.finished_at),
            "duration_s": _safe_float(self.duration_s),
            "message": str(self.message),
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, allow_nan=False)


def _is_timestamp_fresh(ts: Any, *, now_s: Optional[float], max_age_s: float) -> bool:
    if max_age_s <= 0.0 or now_s is None:
        return True
    try:
        ts_f = float(ts)
    except (TypeError, ValueError):
        return False
    if not math.isfinite(ts_f) or ts_f <= 0.0:
        return False
    age = float(now_s) - ts_f
    if age < -0.5:
        # 不同时间源（例如 monotonic vs wall-clock）不误判为过期，但负偏差过大视为不可信
        return False
    return age <= float(max_age_s)


def assess_holding_status(
    gripper_state: Any,
    tactile_frame: Any = None,
    *,
    has_gripper: bool = True,
    has_tactile: bool = False,
    now_s: Optional[float] = None,
    max_age_s: float = 2.0,
    explicit_empty_confirmed: bool = False,
    contact_force_threshold_mn: float = 30.0,
) -> Tuple[HoldingStatus, bool]:
    """
    评估当前夹爪持物状态与反馈新鲜度，返回 `(HoldingStatus, feedback_fresh)`。

    规则：
      - 绝不依据夹爪开度（例如 `< 600` 或 `> 600`）或等待时长推断空手；
      - `HOLDING` -> `HoldingStatus.HOLDING`；
      - `APPROACHING`/`PROBING`/`RELEASING` 或压触检测到接触力 -> `HoldingStatus.SUSPECTED_HOLDING`；
      - 设备未连接、状态缺失或时间戳过期 -> `(HoldingStatus.UNKNOWN, False)`；
      - 仅在无夹爪、调用方显式确认空手、或（`IDLE` + 有效且新鲜的零接触压触反馈）时返回 `CONFIRMED_EMPTY`。
    """
    if not has_gripper:
        return HoldingStatus.CONFIRMED_EMPTY, True

    if gripper_state is None or not bool(getattr(gripper_state, "connected", False)):
        return HoldingStatus.UNKNOWN, False

    now_ref = time.perf_counter() if now_s is None else float(now_s)
    grip_ts = getattr(gripper_state, "timestamp", 0.0)
    grip_fresh = _is_timestamp_fresh(grip_ts, now_s=now_ref, max_age_s=max_age_s)

    fc_state = str(getattr(gripper_state, "force_ctrl_state", "UNKNOWN") or "UNKNOWN").upper()
    if fc_state == "HOLDING":
        return HoldingStatus.HOLDING, grip_fresh
    if fc_state in ("APPROACHING", "PROBING", "RELEASING"):
        return HoldingStatus.SUSPECTED_HOLDING, grip_fresh

    tactile_confirmed_zero = False
    if has_tactile or tactile_frame is not None:
        if tactile_frame is None:
            return HoldingStatus.UNKNOWN, False
        # 兼容 TactileFeatures (valid/effective_force_mn/active_taxels) 与 TactileFrame (connected_left/right, left_mn/right_mn)
        has_valid_attr = hasattr(tactile_frame, "valid")
        if has_valid_attr:
            tac_valid = bool(getattr(tactile_frame, "valid", False))
        else:
            tac_valid = bool(
                getattr(tactile_frame, "connected_left", False)
                or getattr(tactile_frame, "connected_right", False)
            )
        if not tac_valid:
            return HoldingStatus.UNKNOWN, False
        tac_ts = getattr(tactile_frame, "timestamp", 0.0)
        if not _is_timestamp_fresh(tac_ts, now_s=now_ref, max_age_s=max_age_s):
            return HoldingStatus.UNKNOWN, False
        if hasattr(tactile_frame, "effective_force_mn"):
            eff_force = float(getattr(tactile_frame, "effective_force_mn", 0.0) or 0.0)
            active_taxels = int(getattr(tactile_frame, "active_taxels", 0) or 0)
        else:
            left_mn = getattr(tactile_frame, "left_mn", None)
            right_mn = getattr(tactile_frame, "right_mn", None)
            l_sum = float(sum(float(x) for x in left_mn)) if left_mn is not None else 0.0
            r_sum = float(sum(float(x) for x in right_mn)) if right_mn is not None else 0.0
            eff_force = max(l_sum, r_sum)
            l_act = sum(1 for x in left_mn if float(x) >= 15.0) if left_mn is not None else 0
            r_act = sum(1 for x in right_mn if float(x) >= 15.0) if right_mn is not None else 0
            active_taxels = l_act + r_act
        if not math.isfinite(eff_force) or eff_force > contact_force_threshold_mn or active_taxels > 0:
            return HoldingStatus.SUSPECTED_HOLDING, grip_fresh
        tactile_confirmed_zero = True

    if not grip_fresh:
        return HoldingStatus.UNKNOWN, False

    if fc_state == "IDLE":
        if explicit_empty_confirmed or tactile_confirmed_zero:
            return HoldingStatus.CONFIRMED_EMPTY, True
        return HoldingStatus.UNKNOWN, True

    return HoldingStatus.UNKNOWN, grip_fresh


def evaluate_exit_policy(
    *,
    exit_reason: ExitReason,
    park_requested: bool,
    arm_connected: bool,
    arm_enabled: Optional[bool],
    arm_busy: Optional[bool],
    inhibit_motion: bool,
    holding_status: HoldingStatus,
    feedback_fresh: bool,
    readiness_ok: bool = True,
) -> ExitMotionDecision:
    """
    统一退出运动策略判定：
      - 退出清理阶段绝不自动松爪 (`allow_auto_release=False`)；
      - 仅当正常退出、明确请求停泊、无禁止/急停标志、在线使能空闲、反馈新鲜、就绪且已确认空手时，允许一次既有停泊。
    """
    reasons: List[str] = []

    if not park_requested:
        reasons.append("park_not_requested")
    if exit_reason not in _PARK_ELIGIBLE_REASONS:
        reasons.append(f"abnormal_exit:{exit_reason.value}")
    if inhibit_motion:
        reasons.append("motion_inhibited")
    if not arm_connected:
        reasons.append("arm_not_connected")
    if arm_enabled is not True:
        reasons.append("arm_not_enabled")
    if arm_busy is not False:
        reasons.append("arm_busy_or_unknown")
    if not feedback_fresh:
        reasons.append("feedback_stale_or_missing")
    if not readiness_ok:
        reasons.append("readiness_not_ok")
    if holding_status != HoldingStatus.CONFIRMED_EMPTY:
        reasons.append(f"holding_status:{holding_status.value}")

    allow_park = len(reasons) == 0
    if allow_park:
        reasons.append("confirmed_empty_normal_park")

    manual_needed = (
        holding_status in (HoldingStatus.HOLDING, HoldingStatus.SUSPECTED_HOLDING)
        or exit_reason in _MANUAL_CHECK_REASONS
        or (park_requested and not allow_park and holding_status == HoldingStatus.UNKNOWN)
    )

    return ExitMotionDecision(
        allow_park=allow_park,
        allow_auto_release=False,
        manual_intervention_required=manual_needed,
        holding_status=holding_status,
        reasons=tuple(reasons),
    )


def run_cleanup_steps(
    steps: Sequence[Tuple[str, Callable[[], Any]]],
) -> List[ResourceCleanupRecord]:
    """
    按顺序独立执行资源清理步骤：任意子步骤抛错都会被记录，但绝不跳过后续独立资源的清理。
    """
    records: List[ResourceCleanupRecord] = []
    for name, fn in steps:
        t0 = time.monotonic()
        try:
            fn()
            records.append(
                ResourceCleanupRecord(
                    resource=str(name),
                    attempted=True,
                    completed=True,
                    duration_s=max(0.0, time.monotonic() - t0),
                )
            )
        except Exception as exc:
            records.append(
                ResourceCleanupRecord(
                    resource=str(name),
                    attempted=True,
                    completed=False,
                    error=str(exc),
                    error_type=type(exc).__name__,
                    duration_s=max(0.0, time.monotonic() - t0),
                )
            )
    return records
