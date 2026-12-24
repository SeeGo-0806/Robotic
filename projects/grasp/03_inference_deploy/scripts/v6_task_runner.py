"""
v6_task_runner.py — V6 控制台应用层任务记录与动作结果证据判定辅助模块（P0-03D / EXP-007 压触 V3 夹稳实证）

职责：
  - 复用已签收的 robot_core ActionResult / GripperState / TactileFrame 契约，不修改核心公共接口；
  - 区分单次动作成功与整次任务/实验成功，记录失败步骤、action_id、原因码、耗时与最后可信反馈；
  - 严格执行抓放证据判据：
    * 通过独立 `bot.tactile.get_frame()` 通道采集当前任务内、新鲜的压触留存实证 (`TactileHoldProof`)；
    * 仅当夹爪 `connected + HOLDING` 且独立压触证明 3 项条件（独立通道、当前任务作用域、新鲜留存力读数）全部满足时，
      才认定夹稳并允许继续搬运；否则一律判失败并说明 `grip_unverified`；
    * 仅 `connected + IDLE` 可确认释放，`EMPTY` / `SAFETY_STOP` / 未连接 / 仅提交 / 超时 / 取消 / 未知一律判失败并阻断后继依赖步骤。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from robot_core import ActionResult, ActionStatus, ExecutionStopped, GripperState, RobotPlatform, TactileFrame


@dataclass
class CommandProgress:
    """Owned by the command worker, including while an adapter call raises."""

    name: str
    started_at: float
    step: str = "readiness_check"
    completed: List[str] = field(default_factory=list)


@dataclass(frozen=True)
class TactileHoldProof:
    """独立、当前任务且新鲜的压触夹稳实证结果（与 GripperState 解耦）。"""

    verified: bool
    missing_criteria: Tuple[str, ...] = ()
    total_force_mn: float = 0.0
    left_force_mn: float = 0.0
    right_force_mn: float = 0.0
    min_required_mn: float = 0.0
    frame_age_s: float = float("inf")
    frame_timestamp: float = 0.0
    source: str = "unknown"
    reason: str = ""

    @property
    def summary(self) -> str:
        return (
            f"L={self.left_force_mn:.0f}mN R={self.right_force_mn:.0f}mN "
            f"合计={self.total_force_mn:.0f}mN >= {self.min_required_mn:.0f}mN, "
            f"age={self.frame_age_s*1000.0:.0f}ms"
        )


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

# 独立、当前任务且新鲜的夹稳传感实证必备条件
UNSATISFIED_GRIP_PROOF_CRITERIA: Tuple[str, ...] = (
    "independent_sensor_channel",
    "current_task_scoped",
    "fresh_grasp_retention_measurement",
)

TACTILE_PROOF_MAX_AGE_S = 0.60
TACTILE_PROOF_NOISE_FLOOR_MN = 10.0
TACTILE_PROOF_MIN_HOLD_FLOOR_MN = 35.0
TACTILE_PROOF_MIN_HOLD_CEIL_MN = 80.0
TACTILE_PROOF_EMPTY_GRIP_POS = 15.0


def _sum_tactile_frame_mn(tf: TactileFrame) -> Tuple[float, float, float]:
    l_arr = np.maximum(0.0, np.asarray(getattr(tf, "left_mn", np.zeros(0)), dtype=np.float64).ravel())
    r_arr = np.maximum(0.0, np.asarray(getattr(tf, "right_mn", np.zeros(0)), dtype=np.float64).ravel())
    l_arr = l_arr[np.isfinite(l_arr) & (l_arr >= TACTILE_PROOF_NOISE_FLOOR_MN)]
    r_arr = r_arr[np.isfinite(r_arr) & (r_arr >= TACTILE_PROOF_NOISE_FLOOR_MN)]
    l_sum = float(np.sum(l_arr)) if l_arr.size else 0.0
    r_sum = float(np.sum(r_arr)) if r_arr.size else 0.0
    return l_sum, r_sum, l_sum + r_sum


def verify_tactile_hold_proof(
    bot: Optional[RobotPlatform],
    *,
    task_started_perf: float,
    gst: Optional[GripperState] = None,
    max_age_s: float = TACTILE_PROOF_MAX_AGE_S,
    min_hold_floor_mn: float = TACTILE_PROOF_MIN_HOLD_FLOOR_MN,
    min_hold_ceil_mn: float = TACTILE_PROOF_MIN_HOLD_CEIL_MN,
    target_force_ratio: float = 0.25,
    sample_count: int = 5,
    sample_interval_s: float = 0.025,
    now_perf: Optional[float] = None,
) -> TactileHoldProof:
    """
    通过独立压触通道 `bot.tactile.get_frame()` 多帧采样中值防抖，校验三项夹稳实证：
      1. independent_sensor_channel : 独立压触传感器在线（非 disconnected）且可读出有效帧；
      2. current_task_scoped        : 帧时间戳晚于本次抓取起点 `task_started_perf`，排除旧任务陈旧读数；
      3. fresh_grasp_retention_measurement : 连续多帧（默认 5 帧 ~100ms）取中值消除单帧跳变，
         且双指净留存力满足 V3 最小充分力底线（兼容软物 140 mN 稳抓，同时可靠拦截空抓 0 mN 或合爪顶死）。
    """
    if bot is None or bot.tactile is None:
        return TactileHoldProof(
            verified=False,
            missing_criteria=UNSATISFIED_GRIP_PROOF_CRITERIA,
            reason="未装配独立压触传感器适配器",
        )

    n_tries = max(1, int(sample_count)) if now_perf is None else 1
    valid_samples: List[Tuple[float, float, float, float, float, str]] = []  # (l, r, tot, age, ts, src)
    last_err = ""
    any_online = False

    for i in range(n_tries):
        if i > 0 and sample_interval_s > 0.0:
            time.sleep(float(sample_interval_s))
        try:
            tactile_online = bool(bot.tactile.is_connected)
            tf: Optional[TactileFrame] = bot.tactile.get_frame()
        except Exception as exc:
            last_err = f"读取独立压触帧异常: {type(exc).__name__}: {exc}"
            continue

        if not tactile_online or tf is None or not bool(getattr(tf, "connected", False)) or str(getattr(tf, "source", "")) == "disconnected":
            continue

        any_online = True
        now = float(time.perf_counter() if now_perf is None else now_perf)
        ts = float(getattr(tf, "timestamp", 0.0) or 0.0)
        age_s = (now - ts) if (math.isfinite(ts) and ts > 0.0) else float("inf")
        l_s, r_s, tot_s = _sum_tactile_frame_mn(tf)
        valid_samples.append((l_s, r_s, tot_s, age_s, ts, str(getattr(tf, "source", "unknown"))))

    if not any_online or not valid_samples:
        return TactileHoldProof(
            verified=False,
            missing_criteria=UNSATISFIED_GRIP_PROOF_CRITERIA,
            source="disconnected",
            reason=last_err or "独立压触通道离线或未连接",
        )

    # 多帧中值抗单帧跳变
    l_sum = float(np.median([s[0] for s in valid_samples]))
    r_sum = float(np.median([s[1] for s in valid_samples]))
    tot_sum = float(np.median([s[2] for s in valid_samples]))
    age_s = float(np.median([s[3] for s in valid_samples]))
    ts = float(max(s[4] for s in valid_samples))
    src = valid_samples[-1][5]

    missing: List[str] = []
    if not (math.isfinite(ts) and ts > 0.0 and ts >= float(task_started_perf) - 0.005):
        missing.append("current_task_scoped")

    target_f = float(getattr(gst, "target_force_mn", 0.0) or 0.0) if gst is not None else 0.0
    if target_f > 0.0:
        min_req = max(float(min_hold_floor_mn), min(float(min_hold_ceil_mn), target_f * float(target_force_ratio)))
    else:
        min_req = float(min_hold_floor_mn)

    grip_pos = float(getattr(gst, "position", 1000.0)) if gst is not None else 1000.0
    fresh_ok = (0.0 <= age_s <= float(max_age_s))
    force_ok = (tot_sum >= min_req) and (grip_pos > TACTILE_PROOF_EMPTY_GRIP_POS)
    if not (fresh_ok and force_ok):
        missing.append("fresh_grasp_retention_measurement")

    if missing:
        detail_parts = []
        if not fresh_ok:
            detail_parts.append(f"帧过期(age={age_s:.2f}s > {max_age_s:.2f}s)")
        if tot_sum < min_req:
            detail_parts.append(f"中值留存力不足({tot_sum:.0f}mN < {min_req:.0f}mN, n={len(valid_samples)})")
        if grip_pos <= TACTILE_PROOF_EMPTY_GRIP_POS:
            detail_parts.append(f"夹爪已闭合至空抓底限({grip_pos:.0f}u)")
        return TactileHoldProof(
            verified=False,
            missing_criteria=tuple(missing),
            total_force_mn=tot_sum,
            left_force_mn=l_sum,
            right_force_mn=r_sum,
            min_required_mn=min_req,
            frame_age_s=age_s,
            frame_timestamp=ts,
            source=src,
            reason="; ".join(detail_parts) or "未满足独立压触夹稳条件",
        )

    return TactileHoldProof(
        verified=True,
        missing_criteria=(),
        total_force_mn=tot_sum,
        left_force_mn=l_sum,
        right_force_mn=r_sum,
        min_required_mn=min_req,
        frame_age_s=age_s,
        frame_timestamp=ts,
        source=src,
        reason="独立压触多帧中值夹稳实证通过",
    )


def evaluate_pick_admission(
    step: str = "grip_verification_admission",
    *,
    task_name: str = "",
    bot: Optional[RobotPlatform] = None,
    max_age_s: float = TACTILE_PROOF_MAX_AGE_S,
) -> StepOutcome:
    """
    非 dry_run 自动抓放（pick/grasp/抓/抓取）执行前准入判定：
      - 校验独立压触传感器通道 (`bot.tactile`) 已在线且产出新鲜帧（最多重试 3 次防单帧抖动）；
      - 若未传入 `bot` 或独立压触通道离线/过期，必须在任何设备调用、定位、规划、运动之前拒绝（`grip_unverified`）。
    """
    prefix = f"[{task_name}] " if task_name else ""
    if bot is not None and bot.tactile is not None:
        for attempt in range(3):
            if attempt > 0:
                time.sleep(0.02)
            try:
                if bool(bot.tactile.is_connected):
                    tf = bot.tactile.get_frame()
                    now = time.perf_counter()
                    ts = float(getattr(tf, "timestamp", 0.0) or 0.0) if tf is not None else 0.0
                    age_s = (now - ts) if (math.isfinite(ts) and ts > 0.0) else float("inf")
                    if (
                        tf is not None
                        and bool(getattr(tf, "connected", False))
                        and str(getattr(tf, "source", "")) != "disconnected"
                        and 0.0 <= age_s <= float(max_age_s)
                    ):
                        return StepOutcome(
                            ok=True,
                            step=step,
                            reason=f"independent_tactile_channel_ready (source={tf.source}, age={age_s*1000.0:.0f}ms)",
                            action_status="succeeded",
                            error_code="none",
                        )
            except Exception:
                pass

    missing = ", ".join(UNSATISFIED_GRIP_PROOF_CRITERIA)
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


def evaluate_grasp_outcome(
    step: str,
    gst: Optional[GripperState],
    *,
    tactile_proof: Optional[TactileHoldProof] = None,
) -> StepOutcome:
    """
    自适应抓取完成判据：
      - 仅当夹爪 `connected=True` + `HOLDING` 且提供通过校验的独立压触夹稳证明 `tactile_proof.verified=True` 时判成功；
      - 若仅上报 `HOLDING` 但无独立压触证明或证明未通过，必须判失败并说明 `grip_unverified`；
      - 未返回状态、`EMPTY`、`SAFETY_STOP`、`IDLE`、进行中或断联一律保留原失败判据。
    """
    if gst is None:
        return StepOutcome(ok=False, step=step, reason="未返回夹爪状态", action_status="unknown", error_code="feedback_unavailable")
    st_name = str(getattr(gst, "force_ctrl_state", "UNKNOWN") or "UNKNOWN").upper()
    connected = bool(getattr(gst, "connected", False))
    msg = str(getattr(gst, "force_ctrl_msg", "") or "")
    if connected and st_name == "HOLDING":
        if tactile_proof is not None and tactile_proof.verified:
            detail = f" | {msg}" if msg else ""
            return StepOutcome(
                ok=True,
                step=step,
                reason=f"HOLDING + 独立压触实证 ({tactile_proof.summary}){detail}",
                action_status="succeeded",
                error_code="none",
                gripper_state=gst,
            )
        detail = f": {msg}" if msg else ""
        missing_list = tactile_proof.missing_criteria if (tactile_proof is not None and tactile_proof.missing_criteria) else UNSATISFIED_GRIP_PROOF_CRITERIA
        missing = ", ".join(missing_list)
        proof_note = f" [{tactile_proof.reason}]" if (tactile_proof is not None and tactile_proof.reason) else ""
        return StepOutcome(
            ok=False,
            step=step,
            reason=(
                f"{GRIP_UNVERIFIED_ERROR_CODE}: 夹爪上报 HOLDING，但未通过独立、当前任务且新鲜的"
                f"夹稳传感证明（缺失: {missing}）{proof_note}，禁止认定夹稳或继续搬运{detail}"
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
