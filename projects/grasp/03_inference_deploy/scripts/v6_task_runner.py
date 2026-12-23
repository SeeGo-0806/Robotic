"""
v6_task_runner.py — V6 控制台应用层任务记录与动作结果证据判定辅助模块（P0-03D）

职责：
  - 复用已签收的 robot_core ActionResult / GripperState 契约，不修改核心公共接口；
  - 区分单次动作成功与整次任务/实验成功，记录失败步骤、action_id、原因码、耗时与最后可信反馈；
  - 严格执行抓放证据判据：当前缺少独立、当前任务且新鲜的夹稳传感实证，
    非 dry_run 自动抓放须在设备调用/定位/规划/运动前拒绝，connected + HOLDING 须判失败并说明 grip_unverified；
    仅 connected + IDLE 可确认释放，EMPTY / SAFETY_STOP / 未连接 / 仅提交 / 超时 / 取消 / 未知一律判失败并阻断后继依赖步骤。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import time
from typing import Any, Dict, List, Optional, Tuple

from robot_core import ActionResult, ActionStatus, ExecutionStopped, GripperState, RobotPlatform


@dataclass
class CommandProgress:
    """Owned by the command worker, including while an adapter call raises."""

    name: str
    started_at: float
    step: str = "readiness_check"
    completed: List[str] = field(default_factory=list)


@dataclass(frozen=True)
class StepOutcome:
    """单步业务动作的结构化判定结果。"""

    ok: bool
    step: str
    reason: str = ""
    action_id: Optional[str] = None
    action_status: Optional[str] = None
    error_code: Optional[str] = None
    result: Optional[ActionResult] = None
    gripper_state: Optional[GripperState] = None

    @property
    def blocks_motion(self) -> bool:
        """An unresolved action must not be followed by another queued command."""
        if self.ok:
            return False
        if self.error_code in {"emergency_stop", "communication_lost"}:
            return True
        if self.result is not None:
            if self.result.status == ActionStatus.REJECTED:
                return False
            if self.result.status in (ActionStatus.FAILED, ActionStatus.CANCELLED):
                return self.result.execution_stopped != ExecutionStopped.TRUE
            return True
        if self.gripper_state is not None:
            # EMPTY is a completed attempt, never permission to transport.
            return not (self.step == "adaptive_grasp" and self.gripper_state.connected
                        and self.gripper_state.force_ctrl_state == "EMPTY")
        return (self.action_status in {"unknown", "timed_out", "cancelled"}
                or self.error_code in {"internal_error", "unknown"}
                or self.step == "safe_park")


@dataclass
class TaskExecutionRecord:
    """V6 单次用户命令/实验任务的结构化执行记录（与单次动作 ActionResult 分离）。"""

    task_name: str
    succeeded: bool
    dry_run: bool = False
    failed_step: Optional[str] = None
    action_id: Optional[str] = None
    action_status: Optional[str] = None
    error_code: Optional[str] = None
    reason: str = ""
    steps_completed: List[str] = field(default_factory=list)
    last_trusted_feedback: Dict[str, Any] = field(default_factory=dict)
    started_at: float = 0.0
    finished_at: float = 0.0
    duration_s: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        dur = float(self.duration_s)
        if not math.isfinite(dur) or dur < 0.0:
            dur = 0.0
        return {
            "task_name": str(self.task_name),
            "succeeded": bool(self.succeeded),
            "dry_run": bool(self.dry_run),
            "failed_step": self.failed_step,
            "action_id": self.action_id,
            "action_status": self.action_status,
            "error_code": self.error_code,
            "reason": str(self.reason),
            "steps_completed": list(self.steps_completed),
            "last_trusted_feedback": dict(self.last_trusted_feedback),
            "started_at": float(self.started_at) if math.isfinite(float(self.started_at)) else 0.0,
            "finished_at": float(self.finished_at) if math.isfinite(float(self.finished_at)) else 0.0,
            "duration_s": dur,
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), ensure_ascii=False, allow_nan=False)


def snapshot_trusted_feedback(bot: RobotPlatform) -> Dict[str, Any]:
    """采集当前底层设备最后可信反馈摘要（任一设备读取异常均隔离，不抛错）。"""
    snap: Dict[str, Any] = {}
    if bot.arm is not None:
        try:
            ast = bot.arm.get_state()
            snap["arm"] = {
                "connected": bool(getattr(ast, "connected", False)),
                "enabled": bool(getattr(ast, "enabled", False)),
                "busy": bool(getattr(ast, "busy", False)),
                "timestamp": float(getattr(ast, "timestamp", 0.0) or 0.0),
            }
        except Exception as exc:
            snap["arm"] = {"error": f"{type(exc).__name__}: {exc}"}
    if bot.gripper is not None:
        try:
            gst = bot.gripper.get_state()
            snap["gripper"] = {
                "connected": bool(getattr(gst, "connected", False)),
                "position": float(getattr(gst, "position", 0.0) or 0.0),
                "force_ctrl_state": str(getattr(gst, "force_ctrl_state", "UNKNOWN")),
                "force_mn": float(getattr(gst, "force_mn", 0.0) or 0.0),
                "timestamp": float(getattr(gst, "timestamp", 0.0) or 0.0),
            }
        except Exception as exc:
            snap["gripper"] = {"error": f"{type(exc).__name__}: {exc}"}
    return snap


def evaluate_action_result(step: str, res: Optional[ActionResult], fallback_ok: bool = False) -> StepOutcome:
    """
    判定结构化 ActionResult 是否满足本步骤完成证据：
      - 仅 `ActionStatus.SUCCEEDED` 视为成功；
      - `SUBMITTED` / `ACCEPTED` / `RUNNING` / `TIMED_OUT` / `CANCELLED` / `REJECTED` / `FAILED` / `UNKNOWN` 一律判失败。
    """
    if res is None:
        return StepOutcome(
            ok=bool(fallback_ok),
            step=step,
            reason="ok" if fallback_ok else "动作返回失败或未确认完成",
            action_status="succeeded" if fallback_ok else "failed",
            error_code="none" if fallback_ok else "unknown",
        )
    if res.succeeded:
        return StepOutcome(
            ok=True,
            step=step,
            reason=res.message or "succeeded",
            action_id=res.action_id,
            action_status=res.status.value,
            error_code=res.error_code.value,
            result=res,
        )
    reason = res.message or f"status={res.status.value}, error={res.error_code.value}"
    return StepOutcome(
        ok=False,
        step=step,
        reason=reason,
        action_id=res.action_id,
        action_status=res.status.value,
        error_code=res.error_code.value,
        result=res,
    )


GRIP_UNVERIFIED_ERROR_CODE = "grip_unverified"

# 独立、当前任务且新鲜的夹稳传感实证必备条件（当前运行底座尚无满足全部条件的传感证明源）
UNSATISFIED_GRIP_PROOF_CRITERIA: Tuple[str, ...] = (
    "independent_sensor_channel",
    "current_task_scoped",
    "fresh_grasp_retention_measurement",
)


def evaluate_pick_admission(
    step: str = "grip_verification_admission",
    *,
    task_name: str = "",
) -> StepOutcome:
    """
    非 dry_run 自动抓放（pick/grasp/抓/抓取）执行前准入判定：
      - 068 反例 9 条 NOT_SECURE 中 8 条回放进入 HOLDING，当前缺少独立、当前任务且新鲜的夹稳传感证明；
      - 必须在任何设备调用、定位、规划、运动之前拒绝，并返回结构化 StepOutcome（无生产旁路）。
    """
    missing = ", ".join(UNSATISFIED_GRIP_PROOF_CRITERIA)
    prefix = f"[{task_name}] " if task_name else ""
    return StepOutcome(
        ok=False,
        step=step,
        reason=(
            f"{prefix}{GRIP_UNVERIFIED_ERROR_CODE}: 拒绝执行非 dry_run 自动抓放，"
            f"当前缺少独立、当前任务且新鲜的夹稳传感证明（缺失: {missing}）"
        ),
        action_status="rejected",
        error_code=GRIP_UNVERIFIED_ERROR_CODE,
    )


def evaluate_grasp_outcome(step: str, gst: Optional[GripperState]) -> StepOutcome:
    """
    自适应抓取完成判据：
      - 当前缺少独立、当前任务且新鲜的夹稳传感证明，`connected=True` + `HOLDING`
        不足以证明已夹稳，必须判失败并说明 `grip_unverified`；
      - 未返回状态、`EMPTY`、`SAFETY_STOP`、`IDLE`、进行中或断联一律保留原失败判据。
    """
    if gst is None:
        return StepOutcome(ok=False, step=step, reason="未返回夹爪状态", action_status="unknown", error_code="feedback_unavailable")
    st_name = str(getattr(gst, "force_ctrl_state", "UNKNOWN") or "UNKNOWN").upper()
    connected = bool(getattr(gst, "connected", False))
    msg = str(getattr(gst, "force_ctrl_msg", "") or "")
    if connected and st_name == "HOLDING":
        detail = f": {msg}" if msg else ""
        missing = ", ".join(UNSATISFIED_GRIP_PROOF_CRITERIA)
        return StepOutcome(
            ok=False,
            step=step,
            reason=(
                f"{GRIP_UNVERIFIED_ERROR_CODE}: 夹爪上报 HOLDING，但当前无独立、当前任务且新鲜的"
                f"夹稳传感证明（缺失: {missing}），禁止认定夹稳或继续搬运{detail}"
            ),
            action_status="failed",
            error_code=GRIP_UNVERIFIED_ERROR_CODE,
            gripper_state=gst,
        )
    if not connected:
        reason = f"夹爪离线或已断开 ({st_name}): {msg}".strip(": ")
        err = "not_connected"
    else:
        reason = f"未达成持物态 HOLDING（实际={st_name}）: {msg}".strip(": ")
        err = "execution_failed"
    return StepOutcome(
        ok=False,
        step=step,
        reason=reason,
        action_status="failed",
        error_code=err,
        gripper_state=gst,
    )


def evaluate_release_outcome(step: str, gst: Optional[GripperState]) -> StepOutcome:
    """
    松爪释放完成判据：
      - 仅当夹爪在线 (`connected=True`) 且本次释放返回 `IDLE` 才确认释放完成；
      - `SAFETY_STOP`、`HOLDING`、`RELEASING`、`EMPTY` 或未连接一律判失败。
    """
    if gst is None:
        return StepOutcome(ok=False, step=step, reason="未返回释放后夹爪状态", action_status="unknown", error_code="feedback_unavailable")
    st_name = str(getattr(gst, "force_ctrl_state", "UNKNOWN") or "UNKNOWN").upper()
    connected = bool(getattr(gst, "connected", False))
    msg = str(getattr(gst, "force_ctrl_msg", "") or "")
    if connected and st_name == "IDLE":
        return StepOutcome(
            ok=True,
            step=step,
            reason=msg or "IDLE",
            action_status="succeeded",
            error_code="none",
            gripper_state=gst,
        )
    if not connected:
        reason = f"释放失败：夹爪离线 ({st_name}): {msg}".strip(": ")
        err = "not_connected"
    else:
        reason = f"释放未确认完成（实际={st_name}）: {msg}".strip(": ")
        err = "execution_failed"
    return StepOutcome(
        ok=False,
        step=step,
        reason=reason,
        action_status="failed",
        error_code=err,
        gripper_state=gst,
    )


def record_task_result(
    state: Dict[str, Any],
    bot: RobotPlatform,
    *,
    task_name: str,
    started_at: float,
    succeeded: bool,
    dry_run: bool = False,
    steps_completed: Optional[List[str]] = None,
    failed_outcome: Optional[StepOutcome] = None,
    reason: str = "",
    capture_feedback: bool = True,
) -> TaskExecutionRecord:
    """构建并写入结构化任务执行记录（保存到 state['last_task_record'] 与 state['task_history']）。"""
    finished_at = time.monotonic()
    feedback = snapshot_trusted_feedback(bot) if capture_feedback else {}
    rec = TaskExecutionRecord(
        task_name=task_name,
        succeeded=bool(succeeded),
        dry_run=bool(dry_run),
        failed_step=None if succeeded else (failed_outcome.step if failed_outcome is not None else "unknown"),
        action_id=failed_outcome.action_id if failed_outcome is not None else None,
        action_status=failed_outcome.action_status if failed_outcome is not None else ("succeeded" if succeeded else "failed"),
        error_code=failed_outcome.error_code if failed_outcome is not None else ("none" if succeeded else "unknown"),
        reason=reason or (failed_outcome.reason if failed_outcome is not None else ("ok" if succeeded else "failed")),
        steps_completed=list(steps_completed or []),
        last_trusted_feedback=feedback,
        started_at=started_at,
        finished_at=finished_at,
        duration_s=max(0.0, finished_at - started_at),
    )
    state["last_task_record"] = rec
    hist = state.setdefault("task_history", [])
    if isinstance(hist, list):
        hist.append(rec)
    return rec
