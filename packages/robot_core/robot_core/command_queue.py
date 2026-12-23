"""
command_queue.py — RealRobotController 双通道优先级指令队列与动作生命周期管理器（P0-03B）

设计目标：
  1. 普通指令通道有界（默认 maxsize=64），队满时显式拒绝新项（返回 False），绝不静默丢弃已受理动作；
  2. 高优先级控制通道（estop / cancel_motion / shutdown / adaptive_grasp_stop）不受普通队列满载阻塞，
     总能优先被工作线程消费；
  3. 使用单调取消代际号 `_cancel_gen` 区分“入队前取消 / 入队后执行前取消 / 执行中取消”，
     被取消或急停/关闭清理的待执行动作零下发，且其等待方必然收到唯一一次终态回调；
  4. 严禁在持有内部锁时调用任何外部回调（防止回调重入死锁），且回调抛错不影响其他待结算项。
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple


# 会触发运动或占用力控生命周期的命令类型（取消/急停时会从普通队列中清退并回调失败）
MOTION_COMMAND_TYPES = frozenset(
    {
        "move_target",
        "stream_path",
        "adaptive_grasp_start",
        "adaptive_grasp_release",
        "custom_task",
    }
)


@dataclass
class QueuedCommand:
    """单条驱动命令的生命周期记录（关联内部 cmd_id 与上层可选 action_id）。"""

    cmd_id: str
    cmd_type: str
    payload: Dict[str, Any]
    enqueued_gen: int
    action_id: Optional[str] = None
    on_done: Optional[Callable[[Any], None]] = None
    cancel_value: Any = False
    enqueued_at: float = field(default_factory=time.monotonic)
    state: str = "QUEUED"  # QUEUED | RUNNING | COMPLETED | FAILED | CANCELLED
    _settled: bool = False


class DriverCommandQueue:
    """线程安全双通道驱动指令队列（纯标准库，无 UI / 无硬件 SDK 依赖）。"""

    def __init__(self, maxsize: int = 64) -> None:
        self._maxsize = max(1, int(maxsize))
        self._lock = threading.Lock()
        self._control_q: Deque[QueuedCommand] = deque()
        self._normal_q: Deque[QueuedCommand] = deque()
        self._seq: int = 0
        self._cancel_gen: int = 0
        self._workspace_gen: int = 0
        self._motion_blocked: bool = False
        self._motion_block_reason: Optional[str] = None
        self._accepting: bool = True
        self._active_cmd: Optional[QueuedCommand] = None
        self._last_reject_reason: Optional[str] = None
        self._trace: Deque[Dict[str, Any]] = deque(maxlen=256)

    @property
    def maxsize(self) -> int:
        return self._maxsize

    @property
    def last_reject_reason(self) -> Optional[str]:
        with self._lock:
            return self._last_reject_reason

    @property
    def cancel_gen(self) -> int:
        with self._lock:
            return self._cancel_gen

    @property
    def workspace_gen(self) -> int:
        with self._lock:
            return self._workspace_gen

    @property
    def motion_blocked(self) -> bool:
        with self._lock:
            return self._motion_blocked

    @property
    def motion_block_reason(self) -> Optional[str]:
        with self._lock:
            return self._motion_block_reason

    def qsize(self) -> int:
        with self._lock:
            return len(self._normal_q)

    def control_qsize(self) -> int:
        with self._lock:
            return len(self._control_q)

    def empty(self) -> bool:
        with self._lock:
            return not self._normal_q and not self._control_q

    def can_accept_normal(self) -> bool:
        with self._lock:
            return self._accepting and not self._motion_blocked and len(self._normal_q) < self._maxsize

    def get_trace(self) -> List[Dict[str, Any]]:
        with self._lock:
            return list(self._trace)

    def _next_cmd_id_locked(self) -> str:
        self._seq += 1
        return f"drv-{self._seq:06d}"

    def _record_locked(self, cmd: QueuedCommand, event: str, reason: str = "") -> None:
        self._trace.append(
            {
                "cmd_id": cmd.cmd_id,
                "action_id": cmd.action_id,
                "cmd_type": cmd.cmd_type,
                "event": event,
                "state": cmd.state,
                "reason": reason,
                "t": time.monotonic(),
            }
        )

    @staticmethod
    def _invoke_callbacks(callbacks: List[Tuple[Callable[[Any], None], Any]]) -> None:
        """在锁外逐一安全派发回调；单个回调抛错不得阻断其余通知。"""
        for cb, arg in callbacks:
            try:
                cb(arg)
            except Exception:
                pass

    def _collect_settle_locked(
        self,
        cmd: QueuedCommand,
        new_state: str,
        value: Any,
        reason: str,
        out_cbs: List[Tuple[Callable[[Any], None], Any]],
    ) -> bool:
        if cmd._settled:
            return False
        cmd._settled = True
        cmd.state = new_state
        self._record_locked(cmd, new_state.lower(), reason)
        if callable(cmd.on_done):
            out_cbs.append((cmd.on_done, value))
        return True

    def enqueue_normal(
        self,
        cmd_type: str,
        payload: Optional[Dict[str, Any]] = None,
        *,
        on_done: Optional[Callable[[Any], None]] = None,
        cancel_value: Any = False,
        action_id: Optional[str] = None,
        expected_workspace_gen: Optional[int] = None,
    ) -> Tuple[bool, Optional[QueuedCommand]]:
        """
        向普通队列入队：
          - 队列已关闭、运动被工作区切换/故障禁入、代际不匹配或满载时显式拒绝并返回 `(False, None)`；
          - 受理时返回 `(True, QueuedCommand)`。
        """
        ctype = str(cmd_type)
        with self._lock:
            if not self._accepting:
                self._last_reject_reason = "closed"
                return False, None
            if ctype in MOTION_COMMAND_TYPES and self._motion_blocked:
                self._last_reject_reason = self._motion_block_reason or "workspace_blocked"
                return False, None
            if expected_workspace_gen is not None and int(expected_workspace_gen) != self._workspace_gen:
                self._last_reject_reason = "workspace_gen_mismatch"
                return False, None
            if len(self._normal_q) >= self._maxsize:
                self._last_reject_reason = "queue_full"
                return False, None
            self._last_reject_reason = None
            cmd = QueuedCommand(
                cmd_id=self._next_cmd_id_locked(),
                cmd_type=ctype,
                payload=dict(payload or {}),
                enqueued_gen=self._cancel_gen,
                action_id=action_id,
                on_done=on_done,
                cancel_value=cancel_value,
            )
            self._normal_q.append(cmd)
            self._record_locked(cmd, "enqueued")
            return True, cmd

    def enqueue_control(
        self,
        cmd_type: str,
        payload: Optional[Dict[str, Any]] = None,
        *,
        cancel_pending_motion: bool = False,
        cancel_types: Optional[frozenset[str]] = None,
        close_normal: bool = False,
        reason: str = "",
    ) -> QueuedCommand:
        """
        向高优先级控制通道入队（绝不受普通队列满载阻塞）：
          - `cancel_pending_motion=True` 时递增取消代际号并立即清退普通队列中的待执行运动命令；
          - `cancel_types` 可指定仅清退特定类型的待执行命令（例如 `stop_adaptive_grasp` 仅清退旧抓取/释放）；
          - `close_normal=True` 时关闭普通队列接收并清退全部待执行命令；
          - 所有被清退命令的回调在释放锁后派发。
        """
        callbacks: List[Tuple[Callable[[Any], None], Any]] = []
        with self._lock:
            if close_normal:
                self._accepting = False
            if cancel_pending_motion or close_normal or cancel_types:
                if cancel_pending_motion or close_normal:
                    self._cancel_gen += 1
                kept: Deque[QueuedCommand] = deque()
                while self._normal_q:
                    item = self._normal_q.popleft()
                    should_cancel = (
                        close_normal
                        or (cancel_pending_motion and item.cmd_type in MOTION_COMMAND_TYPES)
                        or (cancel_types is not None and item.cmd_type in cancel_types)
                    )
                    if should_cancel:
                        self._collect_settle_locked(
                            item,
                            "CANCELLED",
                            item.cancel_value,
                            reason or cmd_type,
                            callbacks,
                        )
                    else:
                        kept.append(item)
                self._normal_q = kept

            ctrl_cmd = QueuedCommand(
                cmd_id=self._next_cmd_id_locked(),
                cmd_type=str(cmd_type),
                payload=dict(payload or {}),
                enqueued_gen=self._cancel_gen,
            )
            self._control_q.append(ctrl_cmd)
            self._record_locked(ctrl_cmd, "control_enqueued", reason)

        self._invoke_callbacks(callbacks)
        return ctrl_cmd

    def set_motion_blocked(self, blocked: bool, reason: Optional[str] = None) -> None:
        """Enable or clear motion admission gating (e.g. during workspace switch/fault)."""
        with self._lock:
            self._motion_blocked = bool(blocked)
            self._motion_block_reason = str(reason) if (blocked and reason) else None

    def begin_workspace_switch(self, reason: str = "workspace_switching") -> Tuple[int, int]:
        """Atomically block motion, advance workspace & cancel generations, and drain pending motion.

        Returns ``(workspace_gen, cancelled_count)``. Callbacks run outside the lock.
        """
        callbacks: List[Tuple[Callable[[Any], None], Any]] = []
        cancelled_count = 0
        with self._lock:
            self._motion_blocked = True
            self._motion_block_reason = str(reason)
            self._workspace_gen += 1
            self._cancel_gen += 1
            ws_gen = self._workspace_gen
            kept: Deque[QueuedCommand] = deque()
            while self._normal_q:
                item = self._normal_q.popleft()
                if item.cmd_type in MOTION_COMMAND_TYPES:
                    if self._collect_settle_locked(item, "CANCELLED", item.cancel_value, reason, callbacks):
                        cancelled_count += 1
                else:
                    kept.append(item)
            self._normal_q = kept
        self._invoke_callbacks(callbacks)
        return ws_gen, cancelled_count

    def cancel_motion(self, reason: str = "cancel_motion") -> int:
        """递增取消代际号并清退全部排队中的运动命令，锁外触发唯一取消回调；返回清退数量。"""
        callbacks: List[Tuple[Callable[[Any], None], Any]] = []
        cancelled_count = 0
        with self._lock:
            self._cancel_gen += 1
            kept: Deque[QueuedCommand] = deque()
            while self._normal_q:
                item = self._normal_q.popleft()
                if item.cmd_type in MOTION_COMMAND_TYPES:
                    if self._collect_settle_locked(item, "CANCELLED", item.cancel_value, reason, callbacks):
                        cancelled_count += 1
                else:
                    kept.append(item)
            self._normal_q = kept
        self._invoke_callbacks(callbacks)
        return cancelled_count

    def pop_next(self) -> Optional[QueuedCommand]:
        """工作线程取下一条待执行命令（控制通道严格优先于普通通道）。"""
        with self._lock:
            if self._control_q:
                cmd = self._control_q.popleft()
                cmd.state = "RUNNING"
                self._record_locked(cmd, "dequeued_control")
                return cmd
            if self._normal_q:
                cmd = self._normal_q.popleft()
                cmd.state = "RUNNING"
                self._active_cmd = cmd
                self._record_locked(cmd, "dequeued")
                return cmd
            return None

    def is_cancelled(self, cmd: Optional[QueuedCommand]) -> bool:
        """判断指定命令在入队后是否已被取消/急停/关闭。"""
        if cmd is None:
            return False
        with self._lock:
            return cmd._settled or (self._cancel_gen > cmd.enqueued_gen)

    def complete_command(
        self,
        cmd: Optional[QueuedCommand],
        value: Any,
        *,
        succeeded: Optional[bool] = None,
        reason: str = "",
    ) -> bool:
        """对指定命令做唯一终态落定并在锁外通知回调；重复调用无副作用。"""
        if cmd is None:
            return False
        callbacks: List[Tuple[Callable[[Any], None], Any]] = []
        with self._lock:
            if self._active_cmd is cmd:
                self._active_cmd = None
            ok_flag = bool(value) if succeeded is None else bool(succeeded)
            # Cancel can win even after the SDK returns and before terminal settlement.
            if ok_flag and cmd.cmd_type in MOTION_COMMAND_TYPES and self._cancel_gen > cmd.enqueued_gen:
                ok_flag = False
                value = cmd.cancel_value
                reason = "cancelled_before_completion"
            new_state = "COMPLETED" if ok_flag else ("CANCELLED" if self._cancel_gen > cmd.enqueued_gen else "FAILED")
            settled_now = self._collect_settle_locked(cmd, new_state, value, reason, callbacks)
        self._invoke_callbacks(callbacks)
        return settled_now

    def fail_all_pending(self, reason: str = "disconnected", *, close_normal: bool = True) -> int:
        """
        断联、关闭或工作线程异常退出时清理全部未结算命令（含运行中与排队中），
        保证所有等待方都能在锁外收到唯一一次失败/取消通知。
        """
        callbacks: List[Tuple[Callable[[Any], None], Any]] = []
        count = 0
        with self._lock:
            if close_normal:
                self._accepting = False
            self._cancel_gen += 1
            if self._active_cmd is not None:
                if self._collect_settle_locked(
                    self._active_cmd, "CANCELLED", self._active_cmd.cancel_value, reason, callbacks
                ):
                    count += 1
                self._active_cmd = None
            while self._normal_q:
                item = self._normal_q.popleft()
                if self._collect_settle_locked(item, "CANCELLED", item.cancel_value, reason, callbacks):
                    count += 1
            self._control_q.clear()
        self._invoke_callbacks(callbacks)
        return count

    def reset_for_connect(self, *, preserve_motion_block: bool = False) -> None:
        """重连前清空历史残留队列与状态，确保绝不重放上次会话的旧命令。"""
        self.fail_all_pending(reason="reset_before_connect", close_normal=False)
        with self._lock:
            self._workspace_gen += 1
            if preserve_motion_block:
                self._motion_blocked = True
                if not self._motion_block_reason:
                    self._motion_block_reason = "workspace_fault_persisted"
            else:
                self._motion_blocked = False
                self._motion_block_reason = None
            self._accepting = True
            self._last_reject_reason = None
