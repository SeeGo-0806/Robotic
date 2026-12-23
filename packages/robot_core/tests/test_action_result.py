"""
P0-03A 离线单元测试：统一动作执行结果与状态契约 (`ActionResult`) 及平台/适配器接入回归。

覆盖 22+ 项核心场景（零硬件、零 UI、零 Studio/原厂 SDK 依赖、无长时睡眠）：
  01-16: ActionStatus / CompletionLevel / ActionErrorCode / ExecutionStopped / 一致性约束 /
         ActionSettlement 终态守卫 / 时钟与持续时间 / JSON 往返与非法值拒绝 / 禁止隐式 bool；
  17-22: Mock 动作接入 / Alicia-M 夹爪单一路径 / 旧接口兼容 / 同一动作只发送一次 /
         RobotPlatform 转发 / 模拟新 7-DOF 适配器通用性 / 零 UI 零 SDK 独立导入。
"""

from __future__ import annotations

import inspect
import json
import math
import sys
import threading
import unittest
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
from unittest import mock

import numpy as np

# 允许从任意工作目录直接运行本测试
_CORE_ROOT = Path(__file__).resolve().parents[1]
if str(_CORE_ROOT) not in sys.path:
    sys.path.insert(0, str(_CORE_ROOT))

import robot_core.adapters.alicia_m as alicia_m_mod
from robot_core import (
    ACTION_RESULT_SCHEMA_VERSION,
    ActionErrorCode,
    ActionResult,
    ActionSettlement,
    ActionSource,
    ActionStatus,
    ArmAdapter,
    ArmState,
    CompletionLevel,
    ExecutionStopped,
    GripperAdapter,
    GripperState,
    RobotPlatform,
)
from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter
from robot_core.adapters.mock_sim import MockArmAdapter, MockGripperAdapter


class _FakeClock:
    def __init__(self, start: float = 10.0) -> None:
        self.t = float(start)

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += float(dt)


class _FakeGripperCtrl:
    """可控假控制器，用于验证 AliciaMGripperAdapter.set_position_result 单一路径。"""

    def __init__(self, *, connected: bool = True) -> None:
        self.is_connected = connected
        self.stop_calls = 0
        self.calls: List[Dict[str, Any]] = []
        self.saved_callbacks: List[Optional[Callable[[bool], None]]] = []
        self.send_return: Any = None
        self.send_error: Optional[BaseException] = None
        self.on_send: Optional[Callable[[Dict[str, Any]], Any]] = None

    def stop_adaptive_grasp(self) -> None:
        self.stop_calls += 1

    def send_joint_target(
        self,
        joints_deg: Any = None,
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait_done: bool = False,
        on_done: Optional[Callable[[bool], None]] = None,
    ) -> Any:
        rec = {
            "joints_deg": joints_deg,
            "gripper": gripper,
            "speed": speed,
            "wait_done": wait_done,
            "on_done": on_done,
        }
        self.calls.append(rec)
        self.saved_callbacks.append(on_done)
        if self.send_error is not None:
            raise self.send_error
        if self.on_send is not None:
            ret = self.on_send(rec)
            if ret is not None:
                return ret
        return self.send_return


class _InstantTimeoutEvent:
    """立即返回超时的事件替身，避免真实等待 8 秒。"""

    def __init__(self, *, raise_on_wait: Optional[BaseException] = None) -> None:
        self._flag = False
        self.timeouts: List[Optional[float]] = []
        self._raise_on_wait = raise_on_wait

    def is_set(self) -> bool:
        return self._flag

    def set(self) -> None:
        self._flag = True

    def wait(self, timeout: Optional[float] = None) -> bool:
        self.timeouts.append(timeout)
        if self._raise_on_wait is not None:
            raise self._raise_on_wait
        return self._flag


class TestActionResultContract(unittest.TestCase):
    """P0-03A：ActionResult 数据契约与一致性约束单测。"""

    def test_01_succeeded_construction_and_properties(self) -> None:
        res = ActionResult(
            action_type="move_joints",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            error_code=ActionErrorCode.NONE,
            message="driver done",
            source=ActionSource.REAL,
            started_at=100.0,
            finished_at=100.4,
            execution_stopped=ExecutionStopped.UNKNOWN,
        )
        self.assertTrue(res.succeeded)
        self.assertFalse(res.failed)
        self.assertTrue(res.submitted)
        self.assertTrue(res.accepted)
        self.assertTrue(res.is_call_terminal)
        self.assertTrue(res.is_execution_terminal)
        self.assertTrue(res.is_terminal)
        self.assertFalse(res.has_verified_feedback)
        self.assertAlmostEqual(res.duration_s or 0.0, 0.4, places=9)
        self.assertEqual(res.schema_version, ACTION_RESULT_SCHEMA_VERSION)
        self.assertEqual(res.clock_domain, "monotonic")

    def test_02_explicit_failure(self) -> None:
        res = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.FAILED,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.EXECUTION_FAILED,
            message="motor fault",
            source=ActionSource.REAL,
            started_at=10.0,
            finished_at=10.2,
            execution_stopped=ExecutionStopped.UNKNOWN,
        )
        self.assertFalse(res.succeeded)
        self.assertTrue(res.failed)
        self.assertFalse(res.submitted)
        self.assertFalse(res.accepted)
        self.assertTrue(res.is_call_terminal)
        self.assertTrue(res.is_execution_terminal)

    def test_03_rejected_before_execution(self) -> None:
        res = ActionResult(
            action_type="move_cartesian",
            status=ActionStatus.REJECTED,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.SAFETY_REJECTED,
            message="table collision blocked",
            source=ActionSource.REAL,
            started_at=20.0,
            finished_at=20.01,
            execution_stopped=ExecutionStopped.TRUE,
        )
        self.assertFalse(res.succeeded)
        self.assertTrue(res.failed)
        self.assertFalse(res.submitted)
        self.assertFalse(res.accepted)
        self.assertEqual(res.execution_stopped, ExecutionStopped.TRUE)
        self.assertTrue(res.is_execution_terminal)

    def test_04_submitted_not_completed_or_accepted(self) -> None:
        res = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.SUBMITTED,
            completion_level=CompletionLevel.SUBMISSION,
            error_code=ActionErrorCode.NONE,
            source=ActionSource.REAL,
            started_at=30.0,
            finished_at=30.001,
            execution_stopped=ExecutionStopped.UNKNOWN,
        )
        self.assertTrue(res.submitted)
        self.assertFalse(res.accepted)
        self.assertFalse(res.succeeded)
        self.assertFalse(res.failed)
        self.assertTrue(res.is_call_terminal)
        self.assertFalse(res.is_execution_terminal)

        acc = ActionResult(
            action_type="move_joints",
            status=ActionStatus.ACCEPTED,
            completion_level=CompletionLevel.CONTROLLER_ACK,
            error_code=ActionErrorCode.NONE,
            source=ActionSource.REAL,
            started_at=31.0,
            finished_at=31.005,
        )
        self.assertTrue(acc.accepted)
        self.assertFalse(acc.succeeded)
        self.assertFalse(acc.has_verified_feedback)
        self.assertFalse(acc.is_execution_terminal)

    def test_05_driver_reported_vs_feedback_verified(self) -> None:
        drv = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            source=ActionSource.REAL,
            started_at=1.0,
            finished_at=1.35,
        )
        self.assertTrue(drv.succeeded)
        self.assertFalse(drv.has_verified_feedback)

        fb = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.FEEDBACK_VERIFIED,
            source=ActionSource.REAL,
            started_at=2.0,
            finished_at=2.40,
            execution_stopped=ExecutionStopped.TRUE,
            feedback_evidence={"measured_pos": 182.0, "target_pos": 180.0, "tol": 5.0},
        )
        self.assertTrue(fb.succeeded)
        self.assertTrue(fb.has_verified_feedback)
        self.assertEqual(fb.feedback_evidence["measured_pos"], 182.0)

    def test_06_timeout_does_not_mean_execution_stopped(self) -> None:
        res = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.TIMED_OUT,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.TIMEOUT,
            message="wait timeout",
            source=ActionSource.REAL,
            started_at=50.0,
            finished_at=58.0,
            execution_stopped=ExecutionStopped.UNKNOWN,
        )
        self.assertFalse(res.succeeded)
        self.assertTrue(res.failed)
        self.assertTrue(res.is_call_terminal)
        self.assertFalse(res.is_execution_terminal)
        self.assertEqual(res.execution_stopped, ExecutionStopped.UNKNOWN)

        with self.assertRaises(ValueError):
            ActionResult(
                action_type="set_gripper_position",
                status=ActionStatus.TIMED_OUT,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.TIMEOUT,
                started_at=50.0,
                finished_at=58.0,
                execution_stopped=ExecutionStopped.TRUE,
            )

    def test_07_cancel_requested_vs_cancelled(self) -> None:
        # 取消请求已发出但仍在运行，不能算已取消完成
        cancelling = ActionResult(
            action_type="move_cartesian",
            status=ActionStatus.RUNNING,
            completion_level=CompletionLevel.CONTROLLER_ACK,
            error_code=ActionErrorCode.NONE,
            source=ActionSource.REAL,
            started_at=60.0,
            finished_at=None,
            execution_stopped=ExecutionStopped.FALSE,
            cancel_requested=True,
        )
        self.assertTrue(cancelling.cancel_requested)
        self.assertEqual(cancelling.status, ActionStatus.RUNNING)
        self.assertFalse(cancelling.is_call_terminal)
        self.assertFalse(cancelling.is_execution_terminal)

        # 明确完成取消
        cancelled = ActionResult(
            action_type="move_cartesian",
            status=ActionStatus.CANCELLED,
            completion_level=CompletionLevel.CONTROLLER_ACK,
            error_code=ActionErrorCode.CANCELLED,
            source=ActionSource.REAL,
            started_at=60.0,
            finished_at=60.5,
            execution_stopped=ExecutionStopped.TRUE,
            cancel_requested=True,
        )
        self.assertEqual(cancelled.status, ActionStatus.CANCELLED)
        self.assertTrue(cancelled.is_execution_terminal)
        self.assertFalse(cancelled.succeeded)
        self.assertFalse(cancelled.failed)

    def test_08_not_connected_result(self) -> None:
        res = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.REJECTED,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.NOT_CONNECTED,
            source=ActionSource.REAL,
            started_at=1.0,
            finished_at=1.0,
            execution_stopped=ExecutionStopped.TRUE,
        )
        self.assertEqual(res.error_code, ActionErrorCode.NOT_CONNECTED)
        self.assertFalse(res.succeeded)
        self.assertEqual(res.execution_stopped, ExecutionStopped.TRUE)

    def test_09_illegal_state_combinations_rejected(self) -> None:
        bad_cases: List[Dict[str, Any]] = [
            # SUCCEEDED 但无足够完成证据
            dict(action_type="a", status=ActionStatus.SUCCEEDED, completion_level=CompletionLevel.SUBMISSION, started_at=1.0, finished_at=2.0),
            # SUCCEEDED 但缺少 finished_at
            dict(action_type="a", status=ActionStatus.SUCCEEDED, completion_level=CompletionLevel.DRIVER_REPORTED, started_at=1.0, finished_at=None),
            # SUCCEEDED 但带错误码
            dict(action_type="a", status=ActionStatus.SUCCEEDED, completion_level=CompletionLevel.DRIVER_REPORTED, error_code=ActionErrorCode.EXECUTION_FAILED, started_at=1.0, finished_at=2.0),
            # FEEDBACK_VERIFIED 但缺少 feedback_evidence
            dict(action_type="a", status=ActionStatus.SUCCEEDED, completion_level=CompletionLevel.FEEDBACK_VERIFIED, started_at=1.0, finished_at=2.0),
            # REJECTED 但错误码为 NONE
            dict(action_type="a", status=ActionStatus.REJECTED, error_code=ActionErrorCode.NONE, started_at=1.0, finished_at=1.0),
            # REJECTED 但 completion_level 非 NONE
            dict(action_type="a", status=ActionStatus.REJECTED, completion_level=CompletionLevel.SUBMISSION, error_code=ActionErrorCode.QUEUE_FULL, started_at=1.0, finished_at=1.0),
            # REJECTED 但 execution_stopped=FALSE
            dict(action_type="a", status=ActionStatus.REJECTED, error_code=ActionErrorCode.SAFETY_REJECTED, execution_stopped=ExecutionStopped.FALSE, started_at=1.0, finished_at=1.0),
            # FAILED 但错误码为 NONE
            dict(action_type="a", status=ActionStatus.FAILED, error_code=ActionErrorCode.NONE, started_at=1.0, finished_at=1.5),
            # RUNNING 但伪造 finished_at
            dict(action_type="a", status=ActionStatus.RUNNING, started_at=1.0, finished_at=1.5),
            # RUNNING 但声明 execution_stopped=TRUE
            dict(action_type="a", status=ActionStatus.RUNNING, started_at=1.0, execution_stopped=ExecutionStopped.TRUE),
            # SUBMITTED 但 completion_level 越级
            dict(action_type="a", status=ActionStatus.SUBMITTED, completion_level=CompletionLevel.DRIVER_REPORTED, started_at=1.0, finished_at=1.1),
            # ACCEPTED 但 completion_level 越级
            dict(action_type="a", status=ActionStatus.ACCEPTED, completion_level=CompletionLevel.FEEDBACK_VERIFIED, feedback_evidence={"ok": True}, started_at=1.0, finished_at=1.1),
            # TIMED_OUT 但错误码不是 TIMEOUT
            dict(action_type="a", status=ActionStatus.TIMED_OUT, error_code=ActionErrorCode.UNKNOWN, started_at=1.0, finished_at=9.0),
            # CANCELLED 但错误码为 NONE
            dict(action_type="a", status=ActionStatus.CANCELLED, error_code=ActionErrorCode.NONE, started_at=1.0, finished_at=1.2),
            # 空 action_type
            dict(action_type="  ", status=ActionStatus.UNKNOWN, started_at=1.0),
        ]
        for kwargs in bad_cases:
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    ActionResult(**kwargs)

    def test_10_duplicate_terminal_and_late_callback_guard(self) -> None:
        clk = _FakeClock(100.0)
        settlement = ActionSettlement("set_gripper_position", source=ActionSource.REAL, clock=clk)
        clk.advance(0.25)
        r1, first = settlement.settle(
            ActionStatus.FAILED,
            error_code=ActionErrorCode.EXECUTION_FAILED,
            message="first failure",
        )
        self.assertTrue(first)
        self.assertEqual(r1.status, ActionStatus.FAILED)

        # 后续重复成功回调不得覆盖已落定的 FAILED 终态
        clk.advance(1.0)
        r2, second = settlement.settle(
            ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            message="late success",
        )
        self.assertFalse(second)
        self.assertIs(r2, r1)
        self.assertEqual(settlement.result.status, ActionStatus.FAILED)  # type: ignore[union-attr]

    def test_11_action_id_uniqueness(self) -> None:
        a = ActionResult(action_type="move_joints", status=ActionStatus.UNKNOWN, started_at=1.0)
        b = ActionResult(action_type="move_joints", status=ActionStatus.UNKNOWN, started_at=1.0)
        self.assertNotEqual(a.action_id, b.action_id)
        self.assertTrue(len(a.action_id) >= 16)

    def test_12_timestamps_and_duration_validation(self) -> None:
        # 负持续时间被拒
        with self.assertRaises(ValueError):
            ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=10.0, finished_at=9.5)
        with self.assertRaises(ValueError):
            ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=10.0, finished_at=10.5, duration_s=-0.1)

        ok = ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=10.0, finished_at=10.75)
        self.assertAlmostEqual(ok.duration_s or 0.0, 0.75, places=9)

    def test_13_json_serialization_and_round_trip(self) -> None:
        orig = ActionResult(
            action_type="set_gripper_position",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.FEEDBACK_VERIFIED,
            error_code=ActionErrorCode.NONE,
            message="ok",
            source=ActionSource.REAL,
            started_at=12.5,
            finished_at=13.0,
            execution_stopped=ExecutionStopped.TRUE,
            feedback_evidence={"measured_pos": 500.0, "err": 1.2},
            details={"target_pos": 500.0, "nested": {"retry": 0}},
        )
        raw_json = orig.to_json()
        parsed = json.loads(raw_json)
        self.assertEqual(parsed["schema_version"], ACTION_RESULT_SCHEMA_VERSION)
        self.assertEqual(parsed["status"], "succeeded")
        self.assertEqual(parsed["completion_level"], "feedback_verified")
        self.assertEqual(parsed["execution_stopped"], "true")

        rebuilt = ActionResult.from_json(raw_json)
        self.assertEqual(rebuilt, orig)
        self.assertEqual(rebuilt.to_dict(), orig.to_dict())

    def test_14_reject_invalid_json_numbers_and_large_arrays(self) -> None:
        for bad_num in (math.nan, math.inf, -math.inf):
            with self.assertRaises(ValueError):
                ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=bad_num)
            with self.assertRaises(ValueError):
                ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=1.0, details={"x": bad_num})

        # 反序列化含 NaN/Infinity 的 JSON 文本也被拒绝
        bad_json = json.dumps(
            {
                "action_type": "a",
                "status": "unknown",
                "started_at": 1.0,
                "details": {"v": 1.0},
            }
        ).replace("1.0", "NaN", 1)
        with self.assertRaises(ValueError):
            ActionResult.from_json(bad_json)

        # 禁止将图像/深度图 ndarray 或 bytes 直接塞入 details
        with self.assertRaises(TypeError):
            ActionResult(
                action_type="a",
                status=ActionStatus.UNKNOWN,
                started_at=1.0,
                details={"rgb": np.zeros((16, 16, 3), dtype=np.uint8)},
            )
        with self.assertRaises(TypeError):
            ActionResult(
                action_type="a",
                status=ActionStatus.UNKNOWN,
                started_at=1.0,
                details={"raw": b"\x00\x01"},
            )

    def test_15_mutable_fields_not_shared(self) -> None:
        src_details = {"nested": {"k": 1}}
        r1 = ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=1.0, details=src_details)
        r2 = ActionResult(action_type="a", status=ActionStatus.UNKNOWN, started_at=1.0)
        src_details["nested"]["k"] = 999
        self.assertEqual(r1.details["nested"]["k"], 1)
        self.assertEqual(r2.details, {})

        exported = r1.to_dict()
        exported["details"]["nested"]["k"] = 777
        self.assertEqual(r1.details["nested"]["k"], 1)

    def test_16_implicit_bool_forbidden(self) -> None:
        res_ok = ActionResult(
            action_type="move_joints",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.DRIVER_REPORTED,
            started_at=1.0,
            finished_at=1.1,
        )
        res_fail = ActionResult(
            action_type="move_joints",
            status=ActionStatus.FAILED,
            error_code=ActionErrorCode.EXECUTION_FAILED,
            started_at=1.0,
            finished_at=1.1,
        )
        for obj in (res_ok, res_fail):
            with self.assertRaises(TypeError):
                bool(obj)


class TestActionResultAdaptersAndPlatform(unittest.TestCase):
    """P0-03A：Mock、Alicia-M 夹爪、RobotPlatform 转发与新适配器兼容回归。"""

    def test_17_mock_backend_structured_actions(self) -> None:
        arm = MockArmAdapter(dof=6)
        gripper = MockGripperAdapter()

        # 未连接 -> REJECTED / NOT_CONNECTED / source=MOCK
        r_arm_off = arm.move_joints_result([0.0] * 6)
        self.assertEqual(r_arm_off.status, ActionStatus.REJECTED)
        self.assertEqual(r_arm_off.error_code, ActionErrorCode.NOT_CONNECTED)
        self.assertEqual(r_arm_off.source, ActionSource.MOCK)

        r_grip_off = gripper.set_position_result(500.0, wait=True)
        self.assertEqual(r_grip_off.status, ActionStatus.REJECTED)
        self.assertEqual(r_grip_off.error_code, ActionErrorCode.NOT_CONNECTED)
        self.assertEqual(r_grip_off.source, ActionSource.MOCK)

        arm.connect()
        gripper.connect()

        # 未使能 -> REJECTED / NOT_ENABLED
        arm.set_enabled(False)
        r_dis = arm.move_cartesian_result([0.3, 0.0, 0.2])
        self.assertEqual(r_dis.status, ActionStatus.REJECTED)
        self.assertEqual(r_dis.error_code, ActionErrorCode.NOT_ENABLED)

        arm.set_enabled(True)
        # 同步成功 -> SUCCEEDED / DRIVER_REPORTED / source=MOCK
        r_mj = arm.move_joints_result([1.0, -40.0, -50.0, 0.0, -30.0, 5.0], wait=True)
        self.assertTrue(r_mj.succeeded)
        self.assertEqual(r_mj.source, ActionSource.MOCK)
        self.assertEqual(r_mj.completion_level, CompletionLevel.DRIVER_REPORTED)

        # 非等待 -> SUBMITTED / SUBMISSION
        r_async = gripper.set_position_result(320.0, wait=False)
        self.assertEqual(r_async.status, ActionStatus.SUBMITTED)
        self.assertEqual(r_async.completion_level, CompletionLevel.SUBMISSION)
        self.assertTrue(r_async.submitted)
        self.assertFalse(r_async.succeeded)

        # 非法参数 NaN -> REJECTED / INVALID_ARGUMENT
        r_nan = gripper.set_position_result(float("nan"), wait=True)
        self.assertEqual(r_nan.status, ActionStatus.REJECTED)
        self.assertEqual(r_nan.error_code, ActionErrorCode.INVALID_ARGUMENT)

    def test_18_and_19_alicia_gripper_single_path_and_legacy_compat(self) -> None:
        # 旧签名保持兼容
        sig = inspect.signature(AliciaMGripperAdapter.set_position)
        self.assertEqual([p.name for p in sig.parameters.values()], ["self", "pos_0_1000", "speed", "wait"])

        ctrl = _FakeGripperCtrl(connected=True)
        arm = AliciaMArmAdapter()
        arm._ctrl = ctrl
        gripper = AliciaMGripperAdapter(arm_adapter=arm)

        # 同步成功：只发送一次
        ctrl.on_send = lambda rec: rec["on_done"](True)
        r_ok = gripper.set_position_result(600.0, speed=30.0, wait=True)
        self.assertTrue(r_ok.succeeded)
        self.assertEqual(r_ok.completion_level, CompletionLevel.DRIVER_REPORTED)
        self.assertEqual(r_ok.source, ActionSource.REAL)
        self.assertEqual(len(ctrl.calls), 1)

        # 旧接口也只发送一次且返回 bool
        legacy_ok = gripper.set_position(610.0, speed=30.0, wait=True)
        self.assertIs(legacy_ok, True)
        self.assertEqual(len(ctrl.calls), 2)

        # 同步失败回调 -> FAILED / EXECUTION_FAILED
        ctrl.on_send = lambda rec: rec["on_done"](False)
        r_fail = gripper.set_position_result(200.0, wait=True)
        self.assertEqual(r_fail.status, ActionStatus.FAILED)
        self.assertEqual(r_fail.error_code, ActionErrorCode.EXECUTION_FAILED)

        # 超时 + 迟到回调 -> TIMED_OUT / TIMEOUT / execution_stopped=UNKNOWN，迟到回调无效
        ctrl.on_send = None
        ev = _InstantTimeoutEvent()
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev):
            r_to = gripper.set_position_result(250.0, wait=True)
        self.assertEqual(r_to.status, ActionStatus.TIMED_OUT)
        self.assertEqual(r_to.error_code, ActionErrorCode.TIMEOUT)
        self.assertEqual(r_to.execution_stopped, ExecutionStopped.UNKNOWN)
        self.assertEqual(ev.timeouts, [8.0])
        late_cb = ctrl.saved_callbacks[-1]
        assert late_cb is not None
        late_cb(True)
        self.assertFalse(ev.is_set())

        # 非等待调用 -> SUBMITTED / SUBMISSION
        r_sub = gripper.set_position_result(800.0, wait=False)
        self.assertEqual(r_sub.status, ActionStatus.SUBMITTED)
        self.assertEqual(r_sub.completion_level, CompletionLevel.SUBMISSION)
        self.assertFalse(r_sub.succeeded)

        # 显式拒绝 -> REJECTED / SUBMISSION_FAILED
        ctrl.send_return = False
        r_rej = gripper.set_position_result(800.0, wait=False)
        self.assertEqual(r_rej.status, ActionStatus.REJECTED)
        self.assertEqual(r_rej.error_code, ActionErrorCode.SUBMISSION_FAILED)

    def test_20_platform_structured_forwarding_and_missing_device(self) -> None:
        empty_bot = RobotPlatform(robot_id="empty_bot")
        r_no_g = empty_bot.set_gripper_position_result(500.0, wait=True)
        self.assertEqual(r_no_g.status, ActionStatus.REJECTED)
        self.assertEqual(r_no_g.error_code, ActionErrorCode.DEVICE_UNAVAILABLE)
        self.assertIs(empty_bot.last_action_result, r_no_g)

        r_no_a = empty_bot.move_joints_result([0.0] * 6)
        self.assertEqual(r_no_a.status, ActionStatus.REJECTED)
        self.assertEqual(r_no_a.error_code, ActionErrorCode.DEVICE_UNAVAILABLE)

        # 绑定 Alicia-M 假控制器，验证平台转发与单次发送
        ctrl = _FakeGripperCtrl(connected=True)
        ctrl.on_send = lambda rec: rec["on_done"](True)
        arm = AliciaMArmAdapter()
        arm._ctrl = ctrl
        gripper = AliciaMGripperAdapter(arm_adapter=arm)
        bot = RobotPlatform(robot_id="alicia_fwd_bot", arm=arm, gripper=gripper)

        res = bot.set_gripper_position_result(450.0, speed=25.0, wait=True)
        self.assertTrue(res.succeeded)
        self.assertEqual(len(ctrl.calls), 1)
        self.assertIs(bot.last_action_result, res)

    def test_21_generic_custom_7dof_adapter_default_fallback(self) -> None:
        class _Legacy7DofArm(ArmAdapter):
            def __init__(self) -> None:
                self.calls = 0
                self.next_ok = True

            def connect(self, **_kw: Any) -> Tuple[bool, str]:
                return True, "ok"

            def disconnect(self, park_first: bool = True) -> None:
                pass

            @property
            def is_connected(self) -> bool:
                return True

            def get_state(self) -> ArmState:
                return ArmState(connected=True, enabled=True, dof=7)

            def set_enabled(self, enabled: bool) -> None:
                pass

            def estop(self) -> None:
                pass

            def set_speed(self, speed: float) -> Tuple[float, str]:
                return float(speed), "7dof"

            def move_joints(self, joints_deg: Sequence[float], gripper=None, speed=None, wait=True, timeout_s=15.0) -> bool:
                self.calls += 1
                return self.next_ok

            def move_cartesian(self, xyz_m: Sequence[float], mode="MoveL", arch_clearance_m=0.06, gripper_end=None, speed=None, wait=True, timeout_s=20.0) -> Tuple[bool, str]:
                self.calls += 1
                return self.next_ok, "legacy msg"

        class _LegacyGripper(GripperAdapter):
            def __init__(self) -> None:
                self.calls = 0
                self.next_ok = False

            def connect(self, **_kw: Any) -> Tuple[bool, str]:
                return True, "ok"

            def disconnect(self) -> None:
                pass

            def get_state(self) -> GripperState:
                return GripperState(connected=True)

            def set_position(self, pos_0_1000: float, speed: Optional[float] = None, wait: bool = False) -> bool:
                self.calls += 1
                return self.next_ok

        arm7 = _Legacy7DofArm()
        grip = _LegacyGripper()
        bot = RobotPlatform(robot_id="custom_7dof", arm=arm7, gripper=grip)

        # 成功：仅调用 1 次，如实标注 DRIVER_REPORTED 且 source=UNKNOWN
        r_ok = bot.move_joints_result([1, 2, 3, 4, 5, 6, 7], wait=True)
        self.assertTrue(r_ok.succeeded)
        self.assertEqual(r_ok.completion_level, CompletionLevel.DRIVER_REPORTED)
        self.assertEqual(r_ok.source, ActionSource.UNKNOWN)
        self.assertEqual(r_ok.details["dof"], 7)
        self.assertEqual(arm7.calls, 1)

        # 失败：仅调用 1 次，如实标注 UNKNOWN 且不视为执行终态（R1：未知原因 False 不能证明执行结束）
        arm7.next_ok = False
        r_fail = bot.move_cartesian_result([0.3, 0.0, 0.2], wait=True)
        self.assertEqual(r_fail.status, ActionStatus.UNKNOWN)
        self.assertEqual(r_fail.error_code, ActionErrorCode.UNKNOWN)
        self.assertFalse(r_fail.is_execution_terminal)
        self.assertEqual(arm7.calls, 2)

        r_g_fail = bot.set_gripper_position_result(300.0, wait=True)
        self.assertEqual(r_g_fail.status, ActionStatus.UNKNOWN)
        self.assertEqual(r_g_fail.error_code, ActionErrorCode.UNKNOWN)
        self.assertFalse(r_g_fail.is_execution_terminal)
        self.assertEqual(grip.calls, 1)

    def test_22_zero_ui_zero_vendor_sdk_isolation(self) -> None:
        self.assertNotIn("PySide6", sys.modules)
        self.assertNotIn("alicia_m_sdk", sys.modules)
        self.assertNotIn("studio", sys.modules)

    def test_23_r1_alicia_arm_joints_and_cartesian_timeout_fail_late_callback(self) -> None:
        # 1) 关节运动：无回调超时 -> TIMED_OUT，is_execution_terminal=False，迟到回调无效
        ctrl = _FakeGripperCtrl(connected=True)
        arm = AliciaMArmAdapter()
        arm._ctrl = ctrl

        ev_j = _InstantTimeoutEvent()
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev_j):
            r_to = arm.move_joints_result([0.0] * 6, wait=True, timeout_s=0.001)
        self.assertEqual(len(ctrl.calls), 1)
        self.assertEqual(r_to.status, ActionStatus.TIMED_OUT)
        self.assertEqual(r_to.error_code, ActionErrorCode.TIMEOUT)
        self.assertFalse(r_to.is_execution_terminal)
        self.assertEqual(r_to.execution_stopped, ExecutionStopped.UNKNOWN)
        late_j = ctrl.saved_callbacks[-1]
        assert late_j is not None
        late_j(True)
        self.assertFalse(ev_j.is_set())

        # 旧接口超时返回 False
        ev_j2 = _InstantTimeoutEvent()
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev_j2):
            self.assertIs(arm.move_joints([0.0] * 6, wait=True, timeout_s=0.001), False)

        # 关节明确失败 -> FAILED / EXECUTION_FAILED
        ctrl.on_send = lambda rec: rec["on_done"](False)
        r_j_fail = arm.move_joints_result([0.0] * 6, wait=True, timeout_s=1.0)
        self.assertEqual(r_j_fail.status, ActionStatus.FAILED)
        self.assertEqual(r_j_fail.error_code, ActionErrorCode.EXECUTION_FAILED)

        # 2) 笛卡尔路径：无回调超时 -> TIMED_OUT，is_execution_terminal=False；明确失败 -> FAILED
        stream_cbs: List[Optional[Callable[[bool], None]]] = []
        stream_ctrl = mock.Mock(is_connected=True)
        stream_ctrl.get_telemetry.return_value = mock.Mock(angles_deg=[0.0] * 6)
        stream_ctrl.stream_joint_path.side_effect = lambda **kw: stream_cbs.append(kw.get("on_done"))
        arm._ctrl = stream_ctrl
        arm._safety = mock.Mock(block_unsafe=True)
        arm._planner = mock.Mock()
        arm._planner.plan_cartesian.return_value = mock.Mock(ok=True, q_path_rad=[np.zeros(6)], reason="ok")

        ev_c = _InstantTimeoutEvent()
        with mock.patch.object(alicia_m_mod.threading, "Event", return_value=ev_c):
            r_c_to = arm.move_cartesian_result([0.3, 0.0, 0.2], wait=True, timeout_s=0.001)
        self.assertEqual(r_c_to.status, ActionStatus.TIMED_OUT)
        self.assertFalse(r_c_to.is_execution_terminal)
        self.assertEqual(r_c_to.execution_stopped, ExecutionStopped.UNKNOWN)
        assert stream_cbs[-1] is not None
        stream_cbs[-1](True)
        self.assertFalse(ev_c.is_set())

        stream_ctrl.stream_joint_path.side_effect = lambda **kw: kw["on_done"](False)
        r_c_fail = arm.move_cartesian_result([0.3, 0.0, 0.2], wait=True, timeout_s=1.0)
        self.assertEqual(r_c_fail.status, ActionStatus.FAILED)
        self.assertEqual(r_c_fail.error_code, ActionErrorCode.EXECUTION_FAILED)

    def test_24_r2_submission_rejection_after_sync_callback_cannot_succeed(self) -> None:
        ctrl = _FakeGripperCtrl(connected=True)
        arm = AliciaMArmAdapter()
        arm._ctrl = ctrl
        gripper = AliciaMGripperAdapter(arm_adapter=arm)

        # 矛盾信号：提交函数内先触发 on_done(True) 再返回 False
        def _cb_then_reject(rec: Dict[str, Any]) -> Any:
            rec["on_done"](True)
            return False

        ctrl.on_send = _cb_then_reject
        r_rej = gripper.set_position_result(300.0, wait=True)
        self.assertEqual(r_rej.status, ActionStatus.REJECTED)
        self.assertEqual(r_rej.error_code, ActionErrorCode.SUBMISSION_FAILED)
        self.assertFalse(r_rej.succeeded)
        self.assertEqual(len(ctrl.calls), 1)

        # 拒绝后迟到回调不改变状态
        late_cb = ctrl.saved_callbacks[-1]
        assert late_cb is not None
        late_cb(True)

        # 旧接口也必须返回 False 且仅下发一次
        self.assertIs(gripper.set_position(300.0, wait=True), False)
        self.assertEqual(len(ctrl.calls), 2)

    def test_25_r3_invalid_arguments_have_zero_side_effects(self) -> None:
        # 1) MockGripper 非法 speed=NaN 不改变位置
        grip = MockGripperAdapter()
        grip.connect()
        before_pos = grip.get_state().position
        r_g = grip.set_position_result(123.0, speed=float("nan"), wait=True)
        self.assertEqual(r_g.status, ActionStatus.REJECTED)
        self.assertEqual(r_g.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(grip.get_state().position, before_pos)

        # 2) AliciaMArm 非法 timeout_s=inf 零下发
        ctrl = _FakeGripperCtrl(connected=True)
        arm = AliciaMArmAdapter()
        arm._ctrl = ctrl
        r_a = arm.move_joints_result([0.0] * 6, wait=False, timeout_s=float("inf"))
        self.assertEqual(r_a.status, ActionStatus.REJECTED)
        self.assertEqual(r_a.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(len(ctrl.calls), 0)

        # 3) MockArm 维度不匹配（多一轴 / 少一轴）不截断且不改状态（H2）
        m_arm = MockArmAdapter(dof=6)
        m_arm.connect()
        before_q = list(m_arm.get_state().joint_positions_deg)
        r_over = m_arm.move_joints_result([1.0] * 7, wait=True)
        r_under = m_arm.move_joints_result([1.0] * 5, wait=True)
        self.assertEqual(r_over.status, ActionStatus.REJECTED)
        self.assertEqual(r_over.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(r_under.status, ActionStatus.REJECTED)
        self.assertEqual(r_under.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(m_arm.get_state().joint_positions_deg, before_q)

    def test_26_h1_and_h3_stop_evidence_immutability_and_strict_replay(self) -> None:
        # H1: 未连接未下发不得声称 execution_stopped=TRUE
        ctrl = _FakeGripperCtrl(connected=False)
        arm = AliciaMArmAdapter()
        arm._ctrl = ctrl
        r_off = AliciaMGripperAdapter(arm_adapter=arm).set_position_result(300.0, wait=True)
        self.assertEqual(r_off.execution_stopped, ExecutionStopped.UNKNOWN)
        self.assertIs(r_off.details.get("dispatched"), False)
        self.assertEqual(len(ctrl.calls), 0)

        # H3-1: 嵌套 feedback_evidence 不可原地清空且可 JSON 往返
        r_fb = ActionResult(
            action_type="a",
            status=ActionStatus.SUCCEEDED,
            completion_level=CompletionLevel.FEEDBACK_VERIFIED,
            source=ActionSource.REAL,
            started_at=1.0,
            finished_at=2.0,
            feedback_evidence={"encoder": [123]},
        )
        with self.assertRaises((TypeError, AttributeError)):
            r_fb.feedback_evidence.clear()  # type: ignore[union-attr]
        self.assertTrue(r_fb.feedback_evidence)
        self.assertEqual(ActionResult.from_json(r_fb.to_json()), r_fb)

        # H3-2: duration_s 与 finished_at - started_at 冲突被拒
        with self.assertRaises(ValueError):
            ActionResult(
                action_type="a",
                status=ActionStatus.SUCCEEDED,
                completion_level=CompletionLevel.DRIVER_REPORTED,
                started_at=1.0,
                finished_at=2.0,
                duration_s=99.0,
            )

        # H3-3: 回放拒绝字符串布尔值
        d_bad_bool = ActionResult(action_type="a", status=ActionStatus.UNKNOWN).to_dict()
        d_bad_bool["cancel_requested"] = "false"
        with self.assertRaises(TypeError):
            ActionResult.from_dict(d_bad_bool)

        # H3-4: 回放缺失 action_id 不得自动编造
        d_no_id = ActionResult(action_type="a", status=ActionStatus.UNKNOWN).to_dict()
        del d_no_id["action_id"]
        with self.assertRaises(KeyError):
            ActionResult.from_dict(d_no_id)

    def test_27_r3_required_none_and_runtime_timeout_max_across_entrypoints(self) -> None:
        # 1) AliciaMArm: 关节元素含 None 时不得调用 set_speed 或 send_joint_target
        mock_ctrl = mock.Mock(is_connected=True)
        arm = AliciaMArmAdapter()
        arm._ctrl = mock_ctrl
        r_none_axis = arm.move_joints_result([0.0] * 5 + [None], speed=12.0, wait=False)  # type: ignore[list-item]
        self.assertEqual(r_none_axis.status, ActionStatus.REJECTED)
        self.assertEqual(r_none_axis.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(r_none_axis.execution_stopped, ExecutionStopped.UNKNOWN)
        self.assertIs(r_none_axis.details.get("dispatched"), False)
        self.assertEqual(mock_ctrl.method_calls, [])

        # 2) AliciaMArm: 超出运行时 threading.TIMEOUT_MAX 在下发前拒绝（无 OverflowError）
        r_overflow = arm.move_joints_result([0.0] * 6, wait=True, timeout_s=threading.TIMEOUT_MAX * 2)
        self.assertEqual(r_overflow.status, ActionStatus.REJECTED)
        self.assertEqual(r_overflow.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(mock_ctrl.method_calls, [])

        # 3) AliciaMArm 笛卡尔: xyz 含 None / arch_clearance_m=None / 超大 timeout 零调用
        for bad_kw in (
            dict(xyz_m=[0.3, None, 0.2]),
            dict(xyz_m=[0.3, 0.0, 0.2], arch_clearance_m=None),
            dict(xyz_m=[0.3, 0.0, 0.2], timeout_s=threading.TIMEOUT_MAX * 2),
        ):
            r_cart = arm.move_cartesian_result(**bad_kw)  # type: ignore[arg-type]
            self.assertEqual(r_cart.status, ActionStatus.REJECTED)
            self.assertEqual(r_cart.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(mock_ctrl.method_calls, [])

        # 4) AliciaMGripper: 必填 pos_0_1000=None 零调用
        grip = AliciaMGripperAdapter(arm_adapter=arm)
        r_g_none = grip.set_position_result(None, speed=20.0, wait=False)  # type: ignore[arg-type]
        self.assertEqual(r_g_none.status, ActionStatus.REJECTED)
        self.assertEqual(r_g_none.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(mock_ctrl.method_calls, [])

        # 5) MockArm & MockGripper: 必填 timeout_s=None / 坐标 None / 夹爪 None 不修改状态
        m_arm = MockArmAdapter(dof=6)
        m_arm.connect()
        before_q = list(m_arm.get_state().joint_positions_deg)
        before_ee = list(m_arm.get_state().ee_pos_m)
        r_m_to = m_arm.move_joints_result([5.0] * 6, timeout_s=None)  # type: ignore[arg-type]
        self.assertEqual(r_m_to.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(m_arm.get_state().joint_positions_deg, before_q)

        r_m_cart = m_arm.move_cartesian_result([0.2, None, 0.2], timeout_s=1.0)  # type: ignore[list-item]
        self.assertEqual(r_m_cart.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(m_arm.get_state().ee_pos_m, before_ee)

        m_grip = MockGripperAdapter()
        m_grip.connect()
        before_g = m_grip.get_state().position
        r_mg_none = m_grip.set_position_result(None, wait=True)  # type: ignore[arg-type]
        self.assertEqual(r_mg_none.error_code, ActionErrorCode.INVALID_ARGUMENT)
        self.assertEqual(m_grip.get_state().position, before_g)

        # 6) 可选参数 None 仍正常放行
        self.assertTrue(m_arm.move_joints_result([1.0] * 6, gripper=None, speed=None, wait=True).succeeded)
        self.assertTrue(m_grip.set_position_result(400.0, speed=None, wait=True).succeeded)


if __name__ == "__main__":
    unittest.main()
