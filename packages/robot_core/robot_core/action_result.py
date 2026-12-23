"""
robot_core.action_result — L2 统一动作执行结果与状态契约（纯无 UI / 零硬件 SDK 依赖）

设计原则：
  - 将「调用状态 (ActionStatus)」、「完成证据等级 (CompletionLevel)」、「机器可读错误码 (ActionErrorCode)」
    与「物理执行是否停止 (ExecutionStopped 三态)」彻底解耦；
  - 禁止隐式 `bool(result)` 防止 FAILED/TIMED_OUT 对象被误判为真，强制显式检查 `.succeeded` / `.accepted` 等属性；
  - 拒绝非法状态组合、负持续时间或起止不一致时长、NaN/Infinity 与大型数组/图像写入；
  - 嵌套 `feedback_evidence` 与 `details` 在对象内部冻结为只读视图，防止校验后被外部原地清空或篡改；
  - 严格区分新建与回放（`from_dict`/`from_json` 要求显式 `action_id` 与严格布尔类型，禁止静默编造）。
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from dataclasses import dataclass, field
from enum import Enum
from types import MappingProxyType
from typing import Any, Callable, Dict, Mapping, Optional, Tuple, Union

ACTION_RESULT_SCHEMA_VERSION = "1.0"
DEFAULT_CLOCK_DOMAIN = "monotonic"


def new_action_id() -> str:
    """生成全局唯一的单次动作标识。"""
    return uuid.uuid4().hex


class ActionStatus(str, Enum):
    """动作执行或调用状态。"""

    UNKNOWN = "unknown"
    SUBMITTED = "submitted"
    ACCEPTED = "accepted"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    REJECTED = "rejected"
    CANCELLED = "cancelled"
    TIMED_OUT = "timed_out"


class CompletionLevel(str, Enum):
    """动作完成证据等级（禁止凭固定延时或函数返回虚标物理到位）。"""

    NONE = "none"
    SUBMISSION = "submission"
    CONTROLLER_ACK = "controller_ack"
    DRIVER_REPORTED = "driver_reported"
    FEEDBACK_VERIFIED = "feedback_verified"


class ActionErrorCode(str, Enum):
    """机器可读的稳定错误原因码。"""

    NONE = "none"
    NOT_CONNECTED = "not_connected"
    DEVICE_UNAVAILABLE = "device_unavailable"
    INVALID_ARGUMENT = "invalid_argument"
    NOT_ENABLED = "not_enabled"
    SAFETY_REJECTED = "safety_rejected"
    QUEUE_FULL = "queue_full"
    SUBMISSION_FAILED = "submission_failed"
    EXECUTION_FAILED = "execution_failed"
    TIMEOUT = "timeout"
    CANCELLED = "cancelled"
    EMERGENCY_STOP = "emergency_stop"
    COMMUNICATION_LOST = "communication_lost"
    FEEDBACK_UNAVAILABLE = "feedback_unavailable"
    INTERNAL_ERROR = "internal_error"
    UNKNOWN = "unknown"


class ActionSource(str, Enum):
    """动作执行来源（区分真机实测与模拟/仿真/回放）。"""

    REAL = "real"
    MOCK = "mock"
    SIM = "sim"
    REPLAY = "replay"
    UNKNOWN = "unknown"


class ExecutionStopped(str, Enum):
    """是否已确认物理执行停止（严格三态：TRUE / FALSE / UNKNOWN）。"""

    TRUE = "true"
    FALSE = "false"
    UNKNOWN = "unknown"

    @classmethod
    def coerce(cls, value: Union["ExecutionStopped", bool, str, None]) -> "ExecutionStopped":
        if isinstance(value, cls):
            return value
        if value is True:
            return cls.TRUE
        if value is False:
            return cls.FALSE
        if value is None:
            return cls.UNKNOWN
        if isinstance(value, str):
            norm = value.strip().lower()
            if norm in ("true", "false", "unknown"):
                return cls(norm)
        raise ValueError(f"非法 execution_stopped 值: {value!r}（仅允许 True/False/None 或 ExecutionStopped）")


_EXECUTION_TERMINAL_STATUSES = frozenset(
    {
        ActionStatus.SUCCEEDED,
        ActionStatus.FAILED,
        ActionStatus.REJECTED,
        ActionStatus.CANCELLED,
    }
)


def _check_finite_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} 必须为有限数值，收到: {type(value).__name__}")
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f"{name} 禁止为 NaN 或 Infinity: {value!r}")
    return val


def _sanitize_json_value(value: Any, path: str) -> Any:
    """递归校验并深拷贝为严格合法的 JSON 值，拒绝 NaN/Inf、大数组与二进制块。"""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, Enum):
        return _sanitize_json_value(value.value, path)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(f"{path} 包含非法 JSON 浮点值: {value!r}")
        return value
    if isinstance(value, (bytes, bytearray, memoryview)):
        raise TypeError(f"{path} 禁止直接写入二进制大对象 ({type(value).__name__})，请改为摘要信息")

    mod = type(value).__module__
    if mod == "numpy" or mod.startswith("numpy."):
        if hasattr(value, "ndim") and getattr(value, "ndim", 0) > 0:
            raise TypeError(f"{path} 禁止直接写入 NumPy 数组/图像，请改为标量摘要")
        if hasattr(value, "item"):
            return _sanitize_json_value(value.item(), path)

    if isinstance(value, Mapping):
        out: Dict[str, Any] = {}
        for k, v in value.items():
            if not isinstance(k, str):
                raise TypeError(f"{path} 字典键必须为 str，收到: {type(k).__name__}")
            out[k] = _sanitize_json_value(v, f"{path}.{k}")
        return out
    if isinstance(value, (list, tuple)):
        return [_sanitize_json_value(v, f"{path}[{i}]") for i, v in enumerate(value)]

    raise TypeError(f"{path} 包含不可 JSON 序列化的对象: {type(value).__name__}")


def _freeze_json_value(value: Any) -> Any:
    """将已校验的 JSON 值递归冻结为不可变结构（dict -> MappingProxyType, list -> tuple）。"""
    if isinstance(value, Mapping):
        return MappingProxyType({k: _freeze_json_value(v) for k, v in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(_freeze_json_value(v) for v in value)
    return value


def _thaw_json_value(value: Any) -> Any:
    """将冻结结构还原为纯 JSON 可序列化可变拷贝（MappingProxyType -> dict, tuple -> list）。"""
    if isinstance(value, Mapping):
        return {k: _thaw_json_value(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_thaw_json_value(v) for v in value]
    return value


def _sanitize_and_freeze_mapping(raw: Optional[Mapping[str, Any]], name: str) -> Mapping[str, Any]:
    if raw is None:
        return MappingProxyType({})
    if not isinstance(raw, Mapping):
        raise TypeError(f"{name} 必须为 dict/Mapping，收到: {type(raw).__name__}")
    clean = _sanitize_json_value(raw, name)
    return _freeze_json_value(clean)


@dataclass(frozen=True)
class ActionResult:
    """
    统一动作执行结果契约（不可变、可 JSON 序列化、含一致性校验）。

    - 时间戳默认采用单调时钟（`clock_domain="monotonic"`）；
    - 禁止隐式 `bool(result)`，避免 `if result:` 将失败对象误判为真；
    - `details` 与 `feedback_evidence` 递归冻结，防止构造后被外部清空或篡改。
    """

    action_type: str
    status: ActionStatus
    completion_level: CompletionLevel = CompletionLevel.NONE
    error_code: ActionErrorCode = ActionErrorCode.NONE
    message: str = ""
    source: ActionSource = ActionSource.UNKNOWN
    started_at: float = field(default_factory=time.monotonic)
    finished_at: Optional[float] = None
    duration_s: Optional[float] = None
    execution_stopped: ExecutionStopped = ExecutionStopped.UNKNOWN
    cancel_requested: bool = False
    feedback_evidence: Optional[Mapping[str, Any]] = None
    details: Mapping[str, Any] = field(default_factory=lambda: MappingProxyType({}))
    action_id: str = field(default_factory=new_action_id)
    clock_domain: str = DEFAULT_CLOCK_DOMAIN
    schema_version: str = ACTION_RESULT_SCHEMA_VERSION

    def __post_init__(self) -> None:
        if not isinstance(self.action_id, str) or not self.action_id.strip():
            raise ValueError("action_id 必须为非空字符串")
        if not isinstance(self.action_type, str) or not self.action_type.strip():
            raise ValueError("action_type 必须为非空字符串")
        if not isinstance(self.clock_domain, str) or not self.clock_domain.strip():
            raise ValueError("clock_domain 必须为非空字符串")
        if not isinstance(self.schema_version, str) or not self.schema_version.strip():
            raise ValueError("schema_version 必须为非空字符串")
        if not isinstance(self.cancel_requested, bool):
            raise TypeError(f"cancel_requested 必须为 bool，收到: {type(self.cancel_requested).__name__}")

        action_id = self.action_id.strip()
        action_type = self.action_type.strip()
        clock_domain = self.clock_domain.strip()
        schema_version = self.schema_version.strip()

        status = self.status if isinstance(self.status, ActionStatus) else ActionStatus(str(self.status).lower())
        level = (
            self.completion_level
            if isinstance(self.completion_level, CompletionLevel)
            else CompletionLevel(str(self.completion_level).lower())
        )
        error_code = (
            self.error_code
            if isinstance(self.error_code, ActionErrorCode)
            else ActionErrorCode(str(self.error_code).lower())
        )
        source = self.source if isinstance(self.source, ActionSource) else ActionSource(str(self.source).lower())
        stopped = ExecutionStopped.coerce(self.execution_stopped)
        cancel_req = self.cancel_requested

        started = _check_finite_number(self.started_at, "started_at")
        finished: Optional[float] = None
        if self.finished_at is not None:
            finished = _check_finite_number(self.finished_at, "finished_at")
            if finished < started:
                raise ValueError(f"finished_at ({finished}) 不能早于 started_at ({started})")

        duration: Optional[float] = None
        if self.duration_s is not None:
            duration = _check_finite_number(self.duration_s, "duration_s")
            if duration < 0.0:
                raise ValueError(f"duration_s 不能为负数: {duration}")
            if finished is not None:
                expected_dur = finished - started
                if not math.isclose(duration, expected_dur, rel_tol=1e-6, abs_tol=1e-6):
                    raise ValueError(
                        f"duration_s ({duration}) 与 finished_at - started_at ({expected_dur}) 不一致"
                    )
        elif finished is not None:
            duration = finished - started

        details_frozen = _sanitize_and_freeze_mapping(self.details, "details")
        evidence_frozen: Optional[Mapping[str, Any]] = None
        if self.feedback_evidence is not None:
            evidence_frozen = _sanitize_and_freeze_mapping(self.feedback_evidence, "feedback_evidence")

        # ---------------- 数据一致性约束 ----------------
        if status == ActionStatus.RUNNING:
            if finished is not None or duration is not None:
                raise ValueError("RUNNING 状态不得伪造 finished_at 或 duration_s")
            if stopped == ExecutionStopped.TRUE:
                raise ValueError("RUNNING 状态不能同时声明 execution_stopped=TRUE")
            if level in (CompletionLevel.DRIVER_REPORTED, CompletionLevel.FEEDBACK_VERIFIED):
                raise ValueError("RUNNING 状态不得声明 DRIVER_REPORTED 或 FEEDBACK_VERIFIED")
            if error_code != ActionErrorCode.NONE:
                raise ValueError("RUNNING 状态不得携带非 NONE 错误码")

        if status == ActionStatus.SUCCEEDED:
            if error_code != ActionErrorCode.NONE:
                raise ValueError("SUCCEEDED 状态必须使用 ActionErrorCode.NONE")
            if level not in (CompletionLevel.DRIVER_REPORTED, CompletionLevel.FEEDBACK_VERIFIED):
                raise ValueError(
                    f"SUCCEEDED 状态至少需要 DRIVER_REPORTED 或 FEEDBACK_VERIFIED 证据，收到: {level.value}"
                )
            if finished is None:
                raise ValueError("SUCCEEDED 状态必须提供 finished_at")

        if status == ActionStatus.SUBMITTED:
            if error_code != ActionErrorCode.NONE:
                raise ValueError("SUBMITTED 状态必须使用 ActionErrorCode.NONE")
            if level != CompletionLevel.SUBMISSION:
                raise ValueError(f"SUBMITTED 状态必须使用 CompletionLevel.SUBMISSION，收到: {level.value}")

        if status == ActionStatus.ACCEPTED:
            if error_code != ActionErrorCode.NONE:
                raise ValueError("ACCEPTED 状态必须使用 ActionErrorCode.NONE")
            if level != CompletionLevel.CONTROLLER_ACK:
                raise ValueError(f"ACCEPTED 状态必须使用 CompletionLevel.CONTROLLER_ACK，收到: {level.value}")

        if status == ActionStatus.REJECTED:
            if error_code == ActionErrorCode.NONE:
                raise ValueError("REJECTED 状态必须提供明确的 error_code")
            if level != CompletionLevel.NONE:
                raise ValueError(f"REJECTED 状态 completion_level 必须为 NONE，收到: {level.value}")
            if stopped == ExecutionStopped.FALSE:
                raise ValueError("REJECTED（执行前拒绝）不能声明 execution_stopped=FALSE")

        if status == ActionStatus.FAILED:
            if error_code == ActionErrorCode.NONE:
                raise ValueError("FAILED 状态必须提供明确的 error_code")
            if level == CompletionLevel.FEEDBACK_VERIFIED:
                raise ValueError("FAILED 状态不能声明 FEEDBACK_VERIFIED")

        if status == ActionStatus.TIMED_OUT:
            if error_code != ActionErrorCode.TIMEOUT:
                raise ValueError(f"TIMED_OUT 状态必须使用 ActionErrorCode.TIMEOUT，收到: {error_code.value}")
            if stopped == ExecutionStopped.TRUE:
                raise ValueError("TIMED_OUT 不能自动声明 execution_stopped=TRUE（等待超时不等于物理停止）")
            if level in (CompletionLevel.DRIVER_REPORTED, CompletionLevel.FEEDBACK_VERIFIED):
                raise ValueError("TIMED_OUT 状态不得声明 DRIVER_REPORTED 或 FEEDBACK_VERIFIED")

        if status == ActionStatus.CANCELLED:
            if error_code == ActionErrorCode.NONE:
                raise ValueError("CANCELLED 状态必须提供明确的 error_code（如 CANCELLED 或 EMERGENCY_STOP）")
            if level == CompletionLevel.FEEDBACK_VERIFIED:
                raise ValueError("CANCELLED 状态不能声明 FEEDBACK_VERIFIED")

        if level == CompletionLevel.FEEDBACK_VERIFIED and not evidence_frozen:
            raise ValueError("CompletionLevel.FEEDBACK_VERIFIED 必须提供非空 feedback_evidence")

        object.__setattr__(self, "action_id", action_id)
        object.__setattr__(self, "action_type", action_type)
        object.__setattr__(self, "status", status)
        object.__setattr__(self, "completion_level", level)
        object.__setattr__(self, "error_code", error_code)
        object.__setattr__(self, "message", str(self.message))
        object.__setattr__(self, "source", source)
        object.__setattr__(self, "started_at", started)
        object.__setattr__(self, "finished_at", finished)
        object.__setattr__(self, "duration_s", duration)
        object.__setattr__(self, "execution_stopped", stopped)
        object.__setattr__(self, "cancel_requested", cancel_req)
        object.__setattr__(self, "feedback_evidence", evidence_frozen)
        object.__setattr__(self, "details", details_frozen)
        object.__setattr__(self, "clock_domain", clock_domain)
        object.__setattr__(self, "schema_version", schema_version)

    def __bool__(self) -> bool:
        raise TypeError(
            "ActionResult 禁止隐式布尔判断；请显式检查 result.succeeded / result.submitted / "
            "result.accepted / result.is_call_terminal / result.status"
        )

    @property
    def succeeded(self) -> bool:
        """是否在承诺的完成层级下成功（仅 SUCCEEDED 为 True）。"""
        return self.status == ActionStatus.SUCCEEDED

    @property
    def failed(self) -> bool:
        """是否已明确失败、拒绝或超时。"""
        return self.status in (ActionStatus.FAILED, ActionStatus.REJECTED, ActionStatus.TIMED_OUT)

    @property
    def submitted(self) -> bool:
        """动作是否至少已成功提交（不含 REJECTED / FAILED / TIMED_OUT / UNKNOWN / CANCELLED）。"""
        return self.status in (
            ActionStatus.SUBMITTED,
            ActionStatus.ACCEPTED,
            ActionStatus.RUNNING,
            ActionStatus.SUCCEEDED,
        )

    @property
    def accepted(self) -> bool:
        """动作是否已获控制器明确受理（仅 SUBMITTED 不视为 accepted）。"""
        return self.status in (ActionStatus.ACCEPTED, ActionStatus.RUNNING, ActionStatus.SUCCEEDED)

    @property
    def is_call_terminal(self) -> bool:
        """调用方视角本次调用是否已返回终态结果（RUNNING 为 False）。"""
        return self.status != ActionStatus.RUNNING

    @property
    def is_execution_terminal(self) -> bool:
        """底层执行视角是否已确认进入终态（SUBMITTED / ACCEPTED / RUNNING / TIMED_OUT / UNKNOWN 为 False）。"""
        return self.status in _EXECUTION_TERMINAL_STATUSES

    @property
    def is_terminal(self) -> bool:
        """`is_execution_terminal` 的简写别名。"""
        return self.is_execution_terminal

    @property
    def has_verified_feedback(self) -> bool:
        """是否已通过真实反馈确认物理到位/完成。"""
        return self.succeeded and self.completion_level == CompletionLevel.FEEDBACK_VERIFIED

    def to_dict(self) -> Dict[str, Any]:
        """导出稳定的可 JSON 序列化字典（每次返回深拷贝，避免外部篡改）。"""
        return {
            "schema_version": self.schema_version,
            "action_id": self.action_id,
            "action_type": self.action_type,
            "status": self.status.value,
            "completion_level": self.completion_level.value,
            "error_code": self.error_code.value,
            "message": self.message,
            "source": self.source.value,
            "clock_domain": self.clock_domain,
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "duration_s": self.duration_s,
            "execution_stopped": self.execution_stopped.value,
            "cancel_requested": self.cancel_requested,
            "feedback_evidence": (
                _thaw_json_value(self.feedback_evidence) if self.feedback_evidence is not None else None
            ),
            "details": _thaw_json_value(self.details),
        }

    def to_json(self) -> str:
        """严格 JSON 序列化（allow_nan=False）。"""
        return json.dumps(self.to_dict(), ensure_ascii=False, allow_nan=False)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "ActionResult":
        """从回放字典重建并严格校验字段完整性与类型（缺失 action_id 不得自动编造）。"""
        if not isinstance(data, Mapping):
            raise TypeError(f"ActionResult.from_dict 需要 Mapping，收到: {type(data).__name__}")
        for req_key in ("action_id", "action_type", "status", "started_at"):
            if req_key not in data:
                raise KeyError(f"ActionResult 回放数据缺少必需字段: {req_key}")
        cancel_raw = data.get("cancel_requested", False)
        if not isinstance(cancel_raw, bool):
            raise TypeError(f"cancel_requested 必须为 bool，收到: {type(cancel_raw).__name__}")
        details_raw = data.get("details")
        if details_raw is not None and not isinstance(details_raw, Mapping):
            raise TypeError(f"details 必须为 dict/Mapping，收到: {type(details_raw).__name__}")
        return cls(
            action_id=data["action_id"],
            action_type=data["action_type"],
            status=data["status"],
            completion_level=data.get("completion_level", CompletionLevel.NONE),
            error_code=data.get("error_code", ActionErrorCode.NONE),
            message=data.get("message", ""),
            source=data.get("source", ActionSource.UNKNOWN),
            started_at=data["started_at"],
            finished_at=data.get("finished_at"),
            duration_s=data.get("duration_s"),
            execution_stopped=data.get("execution_stopped", ExecutionStopped.UNKNOWN),
            cancel_requested=cancel_raw,
            feedback_evidence=data.get("feedback_evidence"),
            details=details_raw if details_raw is not None else {},
            clock_domain=data.get("clock_domain", DEFAULT_CLOCK_DOMAIN),
            schema_version=data.get("schema_version", ACTION_RESULT_SCHEMA_VERSION),
        )

    @classmethod
    def from_json(cls, text: str) -> "ActionResult":
        """从 JSON 字符串反序列化并严格拒绝 NaN/Infinity。"""
        def _reject_constant(token: str) -> Any:
            raise ValueError(f"JSON 包含非法数值常量: {token}")

        loaded = json.loads(text, parse_constant=_reject_constant)
        return cls.from_dict(loaded)


class ActionSettlement:
    """
    单次动作终态落定守卫（线程安全）：
      - 首次 `settle(...)` 锁定不可变 `ActionResult`；
      - 后续重复回调或超时后的迟到回调不会覆盖已落定的终态，且同一 action_id 永远只产生一份结果。
    """

    def __init__(
        self,
        action_type: str,
        *,
        source: ActionSource = ActionSource.UNKNOWN,
        action_id: Optional[str] = None,
        clock: Callable[[], float] = time.monotonic,
        clock_domain: str = DEFAULT_CLOCK_DOMAIN,
    ) -> None:
        self.action_id = action_id or new_action_id()
        self.action_type = str(action_type)
        self.source = source
        self.clock = clock
        self.clock_domain = clock_domain
        self.started_at = float(clock())
        self._lock = threading.Lock()
        self._result: Optional[ActionResult] = None

    @property
    def settled(self) -> bool:
        with self._lock:
            return self._result is not None

    @property
    def result(self) -> Optional[ActionResult]:
        with self._lock:
            return self._result

    def settle(
        self,
        status: ActionStatus,
        *,
        completion_level: CompletionLevel = CompletionLevel.NONE,
        error_code: ActionErrorCode = ActionErrorCode.NONE,
        message: str = "",
        execution_stopped: Union[ExecutionStopped, bool, None] = ExecutionStopped.UNKNOWN,
        cancel_requested: bool = False,
        feedback_evidence: Optional[Mapping[str, Any]] = None,
        details: Optional[Mapping[str, Any]] = None,
        finished_at: Optional[float] = None,
    ) -> Tuple[ActionResult, bool]:
        """尝试落定结果；返回 `(result, is_first_settlement)`。"""
        with self._lock:
            if self._result is not None:
                return self._result, False
            fin = float(self.clock()) if finished_at is None else float(finished_at)
            if fin < self.started_at:
                fin = self.started_at
            res = ActionResult(
                action_id=self.action_id,
                action_type=self.action_type,
                status=status,
                completion_level=completion_level,
                error_code=error_code,
                message=message,
                source=self.source,
                started_at=self.started_at,
                finished_at=fin,
                execution_stopped=ExecutionStopped.coerce(execution_stopped),
                cancel_requested=cancel_requested,
                feedback_evidence=dict(feedback_evidence) if feedback_evidence is not None else None,
                details=dict(details) if details is not None else {},
                clock_domain=self.clock_domain,
            )
            self._result = res
            return res, True


def wrap_legacy_bool_action(
    action_type: str,
    ok: bool,
    *,
    wait: bool,
    source: ActionSource = ActionSource.UNKNOWN,
    started_at: float,
    finished_at: float,
    message: str = "",
    details: Optional[Mapping[str, Any]] = None,
    clock_domain: str = DEFAULT_CLOCK_DOMAIN,
) -> ActionResult:
    """
    将仅返回 `bool` 的旧适配器结果如实封装为 `ActionResult`：
      - `wait=False` 且 `ok=True` -> `SUBMITTED` + `SUBMISSION`；
      - `wait=True` 且 `ok=True` -> `SUCCEEDED` + `DRIVER_REPORTED`（不虚标物理到位）；
      - `ok=False` -> `UNKNOWN` + `ActionErrorCode.UNKNOWN`（未知原因的 False 不能单独证明执行结束）。
    """
    fin = max(float(started_at), float(finished_at))
    if ok:
        if not wait:
            return ActionResult(
                action_type=action_type,
                status=ActionStatus.SUBMITTED,
                completion_level=CompletionLevel.SUBMISSION,
                error_code=ActionErrorCode.NONE,
                message=message or "旧接口非等待调用已提交（未确认受理或完成）",
                source=source,
                started_at=started_at,
                finished_at=fin,
                execution_stopped=ExecutionStopped.UNKNOWN,
                details=dict(details) if details is not None else {},
                clock_domain=clock_domain,
            )
        return ActionResult(
            action_type=action_type,
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            error_code=ActionErrorCode.NONE,
            message=message or "旧接口返回成功（驱动报告完成，未验证物理反馈）",
            source=source,
            started_at=started_at,
            finished_at=fin,
            execution_stopped=ExecutionStopped.UNKNOWN,
            details=dict(details) if details is not None else {},
            clock_domain=clock_domain,
        )
    return ActionResult(
        action_type=action_type,
        status=ActionStatus.UNKNOWN,
        completion_level=CompletionLevel.NONE,
        error_code=ActionErrorCode.UNKNOWN,
        message=message or "旧接口返回 False（无法区分超时或执行失败，执行是否结束未知）",
        source=source,
        started_at=started_at,
        finished_at=fin,
        execution_stopped=ExecutionStopped.UNKNOWN,
        details=dict(details) if details is not None else {},
        clock_domain=clock_domain,
    )


__all__ = [
    "ACTION_RESULT_SCHEMA_VERSION",
    "DEFAULT_CLOCK_DOMAIN",
    "new_action_id",
    "ActionStatus",
    "CompletionLevel",
    "ActionErrorCode",
    "ActionSource",
    "ExecutionStopped",
    "ActionResult",
    "ActionSettlement",
    "wrap_legacy_bool_action",
]
