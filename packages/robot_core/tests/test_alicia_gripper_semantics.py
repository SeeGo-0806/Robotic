"""
P0-01 离线单元测试：`AliciaMGripperAdapter.set_position` 完成语义与平台转发回归。

覆盖场景（全部使用可控假控制器与可控事件替身，零硬件、零 studio/SDK 依赖、无长时睡眠）：
  1. 公开 API 签名兼容（pos_0_1000, speed=None, wait=False）与布尔返回；
  2. 未连接 / 未绑定机械臂：返回 False，零控制指令下发，不触发 studio 延迟导入；
  3. 同步成功回调 & 后台线程成功回调：返回 True；
  4. 同步失败回调、重复回调与显式提交拒绝：返回 False，无伪成功；
  5. 等待超时（无回调）：返回 False，且校验 8.0s 等待超时；
  6. 超时后迟到回调（在下一条之前或等待期间到达）：被忽略且不污染下一条结果；
  7. 提交或等待期间异常：保留明确异常（无伪成功），且异常后迟到回调不污染状态；
  8. 非等待异步调用（wait=False）：不阻塞、不创建等待事件，仅表达已提交状态；
  9. `RobotPlatform.set_gripper_position` 转发语义一致性。
"""

from __future__ import annotations

import inspect
import sys
import threading
import time
import unittest
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional
from unittest import mock

# 允许从任意工作目录直接运行本测试
_CORE_ROOT = Path(__file__).resolve().parents[1]
if str(_CORE_ROOT) not in sys.path:
    sys.path.insert(0, str(_CORE_ROOT))

import robot_core.adapters.alicia_m as alicia_m_mod
from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter
from robot_core.platform import RobotPlatform


class FakeGripperController:
    """可控假控制器，模拟 `RealRobotController` 的夹爪控制调用面。"""

    def __init__(self, *, connected: bool = True) -> None:
        self.is_connected: bool = connected
        self.stop_calls: int = 0
        self.calls: List[Dict[str, Any]] = []
        self.saved_callbacks: List[Optional[Callable[[bool], None]]] = []
        self.stop_error: Optional[BaseException] = None
        self.send_error: Optional[BaseException] = None
        self.send_return: Any = None
        self.on_send: Optional[Callable[[Dict[str, Any]], Any]] = None

    def stop_adaptive_grasp(self) -> None:
        self.stop_calls += 1
        if self.stop_error is not None:
            raise self.stop_error

    def send_joint_target(
        self,
        joints_deg: Any = None,
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait_done: bool = False,
        on_done: Optional[Callable[[bool], None]] = None,
    ) -> Any:
        record = {
            "joints_deg": joints_deg,
            "gripper": gripper,
            "speed": speed,
            "wait_done": wait_done,
            "on_done": on_done,
            "stop_calls_before": self.stop_calls,
        }
        self.calls.append(record)
        self.saved_callbacks.append(on_done)
        if self.send_error is not None:
            raise self.send_error
        if self.on_send is not None:
            ret = self.on_send(record)
            if ret is not None:
                return ret
        return self.send_return


class ControllableEvent:
    """可控等待事件替身：记录 timeout 并在未置位时立即返回超时，避免真实等待 8 秒。"""

    def __init__(
        self,
        *,
        on_wait: Optional[Callable[[Optional[float]], Optional[bool]]] = None,
        raise_on_wait: Optional[BaseException] = None,
    ) -> None:
        self._flag = False
        self.wait_timeouts: List[Optional[float]] = []
        self._on_wait = on_wait
        self._raise_on_wait = raise_on_wait

    def is_set(self) -> bool:
        return self._flag

    def set(self) -> None:
        self._flag = True

    def clear(self) -> None:
        self._flag = False

    def wait(self, timeout: Optional[float] = None) -> bool:
        self.wait_timeouts.append(timeout)
        if self._raise_on_wait is not None:
            raise self._raise_on_wait
        if self._on_wait is not None:
            override = self._on_wait(timeout)
            if override is not None:
                return bool(override)
        return self._flag


def _make_bound_pair(
    connected: bool = True,
) -> tuple[AliciaMArmAdapter, AliciaMGripperAdapter, FakeGripperController]:
    ctrl = FakeGripperController(connected=connected)
    arm = AliciaMArmAdapter()
    arm._ctrl = ctrl
    gripper = AliciaMGripperAdapter(arm_adapter=arm)
    return arm, gripper, ctrl


class TestAliciaMGripperSetPositionSemantics(unittest.TestCase):
    """P0-01：`AliciaMGripperAdapter.set_position` 独立离线回归测试。"""

    def test_public_signature_preserved(self) -> None:
        sig = inspect.signature(AliciaMGripperAdapter.set_position)
        params = list(sig.parameters.values())
        self.assertEqual([p.name for p in params], ["self", "pos_0_1000", "speed", "wait"])
        self.assertIsNone(params[2].default)
        self.assertIs(params[3].default, False)

    def test_unbound_or_disconnected_returns_false_with_zero_send(self) -> None:
        # 1) 未绑定机械臂
        gripper_no_arm = AliciaMGripperAdapter()
        self.assertIs(gripper_no_arm.set_position(500.0, wait=True), False)
        self.assertIs(gripper_no_arm.set_position(500.0, wait=False), False)

        # 2) 已绑定机械臂但 _ctrl 为 None（不应触发 _ensure_ctrl / studio 导入）
        arm_empty = AliciaMArmAdapter()
        gripper_empty = AliciaMGripperAdapter(arm_adapter=arm_empty)
        self.assertIs(gripper_empty.set_position(400.0, wait=True), False)
        self.assertIsNone(arm_empty._ctrl)

        # 3) 已注入控制器但 is_connected=False：零 stop、零 send
        _, gripper_off, ctrl_off = _make_bound_pair(connected=False)
        self.assertIs(gripper_off.set_position(300.0, speed=25.0, wait=True), False)
        self.assertIs(gripper_off.set_position(300.0, speed=25.0, wait=False), False)
        self.assertEqual(ctrl_off.stop_calls, 0)
        self.assertEqual(ctrl_off.calls, [])

    def test_sync_success_callback_returns_true(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)
        ctrl.on_send = lambda rec: rec["on_done"](True)

        ok = gripper.set_position(620, speed=35.0, wait=True)

        self.assertIs(ok, True)
        self.assertEqual(ctrl.stop_calls, 1)
        self.assertEqual(len(ctrl.calls), 1)
        call = ctrl.calls[0]
        self.assertIsNone(call["joints_deg"])
        self.assertEqual(call["gripper"], 620.0)
        self.assertEqual(call["speed"], 35.0)
        self.assertIs(call["wait_done"], True)
        self.assertTrue(callable(call["on_done"]))
        self.assertEqual(call["stop_calls_before"], 1)

    def test_background_thread_success_callback_returns_true(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)
        worker_threads: List[threading.Thread] = []

        def _dispatch(rec: Dict[str, Any]) -> None:
            cb = rec["on_done"]

            def _run() -> None:
                time.sleep(0.01)
                cb(True)

            t = threading.Thread(target=_run, daemon=True)
            worker_threads.append(t)
            t.start()

        ctrl.on_send = _dispatch
        ok = gripper.set_position(750.0, wait=True)
        for t in worker_threads:
            t.join(timeout=1.0)

        self.assertIs(ok, True)
        self.assertEqual(len(ctrl.calls), 1)

    def test_sync_failure_callback_returns_false(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)
        ctrl.on_send = lambda rec: rec["on_done"](False)

        ok = gripper.set_position(200.0, speed=20.0, wait=True)

        self.assertIs(ok, False)
        self.assertEqual(ctrl.stop_calls, 1)
        self.assertEqual(len(ctrl.calls), 1)

    def test_duplicate_callback_keeps_first_failure_result(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)

        def _double_cb(rec: Dict[str, Any]) -> None:
            rec["on_done"](False)
            rec["on_done"](True)

        ctrl.on_send = _double_cb
        self.assertIs(gripper.set_position(180.0, wait=True), False)

    def test_explicit_submission_rejection_returns_false(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)
        ctrl.send_return = False

        # wait=True：显式拒绝时应直接返回 False，不等待也不伪成功
        ev = ControllableEvent(raise_on_wait=AssertionError("提交已拒绝时不应进入 wait"))
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev):
            self.assertIs(gripper.set_position(250.0, wait=True), False)

        # wait=False：显式拒绝同样返回 False
        self.assertIs(gripper.set_position(250.0, wait=False), False)

    def test_timeout_without_callback_returns_false(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)
        ev = ControllableEvent()

        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev):
            ok = gripper.set_position(320.0, speed=15.0, wait=True)

        self.assertIs(ok, False)
        self.assertEqual(ev.wait_timeouts, [8.0])
        self.assertEqual(len(ctrl.calls), 1)

    def test_late_callback_after_timeout_does_not_affect_next_call(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)
        ev1 = ControllableEvent()

        # 第 1 次调用超时，保留其迟到回调 cb1
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev1):
            ok1 = gripper.set_position(100.0, wait=True)
        self.assertIs(ok1, False)
        cb1 = ctrl.saved_callbacks[0]
        self.assertIsNotNone(cb1)

        # 迟到回调 cb1(True) 在第 2 次调用前到达：应被忽略，不应置位 ev1
        assert cb1 is not None
        cb1(True)
        self.assertFalse(ev1.is_set())

        # 第 2 次调用收到失败回调 -> 仍必须返回 False
        ctrl.on_send = lambda rec: rec["on_done"](False)
        ev2 = ControllableEvent()
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev2):
            ok2 = gripper.set_position(200.0, wait=True)
        self.assertIs(ok2, False)

        # 第 3 次调用等待期间，再次触发更早的迟到回调 cb1(True)，且本次无自身回调 -> 仍必须超时返回 False
        ctrl.on_send = None
        ev3 = ControllableEvent(on_wait=lambda _t: (cb1(True), False)[1])
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev3):
            ok3 = gripper.set_position(300.0, wait=True)
        self.assertIs(ok3, False)
        cb3 = ctrl.saved_callbacks[2]
        assert cb3 is not None

        # 第 4 次调用自身成功，期间第 3 次的迟到失败回调 cb3(False) 到达 -> 不影响第 4 次返回 True
        ctrl.on_send = lambda rec: rec["on_done"](True)
        ev4 = ControllableEvent(on_wait=lambda _t: (cb3(False), None)[1])
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev4):
            ok4 = gripper.set_position(400.0, wait=True)
        self.assertIs(ok4, True)

    def test_exceptions_propagate_without_false_success(self) -> None:
        # 1) stop_adaptive_grasp 抛出异常：明确传播且不发送运动指令
        _, gripper1, ctrl1 = _make_bound_pair(connected=True)
        ctrl1.stop_error = RuntimeError("stop force control failed")
        with self.assertRaisesRegex(RuntimeError, "stop force control failed"):
            gripper1.set_position(500.0, wait=True)
        self.assertEqual(ctrl1.calls, [])

        # 2) send_joint_target 抛出异常：明确传播（wait=True / wait=False 均无伪成功）
        _, gripper2, ctrl2 = _make_bound_pair(connected=True)
        ctrl2.send_error = RuntimeError("queue dispatch error")
        with self.assertRaisesRegex(RuntimeError, "queue dispatch error"):
            gripper2.set_position(500.0, wait=True)
        with self.assertRaisesRegex(RuntimeError, "queue dispatch error"):
            gripper2.set_position(500.0, wait=False)

        # 3) 等待期间发生异常：明确传播，且之后迟到回调被忽略不影响后续调用
        _, gripper3, ctrl3 = _make_bound_pair(connected=True)
        ev_err = ControllableEvent(raise_on_wait=RuntimeError("wait interrupted"))
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev_err):
            with self.assertRaisesRegex(RuntimeError, "wait interrupted"):
                gripper3.set_position(500.0, wait=True)

        cb_after_err = ctrl3.saved_callbacks[0]
        assert cb_after_err is not None
        cb_after_err(True)
        self.assertFalse(ev_err.is_set())

        ctrl3.on_send = lambda rec: rec["on_done"](False)
        self.assertIs(gripper3.set_position(510.0, wait=True), False)

    def test_async_non_waiting_call_submits_without_blocking(self) -> None:
        _, gripper, ctrl = _make_bound_pair(connected=True)

        def _forbid_event() -> Any:
            raise AssertionError("wait=False 不应创建或阻塞于 threading.Event")

        with mock.patch.object(alicia_m_mod.threading, "Event", side_effect=_forbid_event):
            ok_default = gripper.set_position(880.0, speed=40.0)
            ok_explicit = gripper.set_position(120.0, speed=20.0, wait=False)

        self.assertIs(ok_default, True)
        self.assertIs(ok_explicit, True)
        self.assertEqual(ctrl.stop_calls, 2)
        self.assertEqual(len(ctrl.calls), 2)
        for call, expected_g, expected_spd in (
            (ctrl.calls[0], 880.0, 40.0),
            (ctrl.calls[1], 120.0, 20.0),
        ):
            self.assertIsNone(call["joints_deg"])
            self.assertEqual(call["gripper"], expected_g)
            self.assertEqual(call["speed"], expected_spd)
            self.assertIs(call["wait_done"], False)
            self.assertIsNone(call["on_done"])

    def test_platform_set_gripper_position_forwarding(self) -> None:
        # 1) 未配置夹爪时平台返回 False
        bot_no_gripper = RobotPlatform(robot_id="no_gripper_bot")
        self.assertIs(bot_no_gripper.set_gripper_position(500.0, wait=True), False)

        # 2) 绑定 AliciaMArmAdapter + AliciaMGripperAdapter，验证所有语义经由平台原样转发
        arm, gripper, ctrl = _make_bound_pair(connected=True)
        bot = RobotPlatform(robot_id="p0_01_test_bot", arm=arm, gripper=gripper)

        # 同步成功
        ctrl.on_send = lambda rec: rec["on_done"](True)
        self.assertIs(bot.set_gripper_position(650.0, speed=30.0, wait=True), True)
        self.assertEqual(ctrl.calls[-1]["gripper"], 650.0)
        self.assertEqual(ctrl.calls[-1]["speed"], 30.0)
        self.assertIs(ctrl.calls[-1]["wait_done"], True)

        # 同步失败
        ctrl.on_send = lambda rec: rec["on_done"](False)
        self.assertIs(bot.set_gripper_position(180.0, speed=25.0, wait=True), False)

        # 超时
        ctrl.on_send = None
        ev_timeout = ControllableEvent()
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev_timeout):
            self.assertIs(bot.set_gripper_position(220.0, wait=True), False)
        self.assertEqual(ev_timeout.wait_timeouts, [8.0])

        # 异步非等待
        self.assertIs(bot.set_gripper_position(900.0, speed=50.0, wait=False), True)
        self.assertIs(ctrl.calls[-1]["wait_done"], False)
        self.assertIsNone(ctrl.calls[-1]["on_done"])

        # 未连接
        ctrl.is_connected = False
        calls_before = len(ctrl.calls)
        self.assertIs(bot.set_gripper_position(500.0, wait=True), False)
        self.assertEqual(len(ctrl.calls), calls_before)

        # 异常透传
        ctrl.is_connected = True
        ctrl.send_error = RuntimeError("platform forward error")
        with self.assertRaisesRegex(RuntimeError, "platform forward error"):
            bot.set_gripper_position(500.0, wait=True)


if __name__ == "__main__":
    unittest.main()
