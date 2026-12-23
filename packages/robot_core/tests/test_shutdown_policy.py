"""
P0-03C 离线测试：robot_core 通用退出判定、急停与资源清理（纯无 UI / 零硬件 SDK）
"""

from __future__ import annotations

import json
import threading
import time
import unittest
from unittest.mock import Mock

from robot_core import (
    ArmState,
    ExitReason,
    GripperState,
    HoldingStatus,
    RobotPlatform,
    TactileFrame,
    TeardownStatus,
    assess_holding_status,
    evaluate_exit_policy,
)


class TestShutdownPolicyCore(unittest.TestCase):
    def test_01_normal_exit_park_requested_vs_unrequested(self) -> None:
        # 1) 默认 with 块（未显式请求停泊）-> 零停泊
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        with bot:
            ok, _ = bot.connect()
            self.assertTrue(ok)
        rep = bot.last_shutdown_result
        self.assertIsNotNone(rep)
        assert rep is not None
        self.assertTrue(rep.ok)
        self.assertFalse(rep.park_requested)
        self.assertFalse(rep.park_allowed)
        self.assertFalse(rep.park_executed)
        self.assertEqual(rep.exit_reason, ExitReason.NORMAL)
        self.assertFalse(rep.physical_stop_confirmed)
        # JSON 序列化与读回合法
        parsed = json.loads(rep.to_json())
        self.assertEqual(parsed["exit_reason"], "normal")
        self.assertTrue(parsed["ok"])

        # 2) 显式请求停泊 + 确认空手（Mock 压触零力 + IDLE + 在线空闲）-> 允许一次停泊并确认
        bot2 = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot2.request_park_on_exit(True)
        with bot2:
            ok2, _ = bot2.connect()
            self.assertTrue(ok2)
        rep2 = bot2.last_shutdown_result
        assert rep2 is not None
        self.assertTrue(rep2.ok)
        self.assertTrue(rep2.park_requested)
        self.assertTrue(rep2.park_allowed)
        self.assertTrue(rep2.park_executed)
        self.assertTrue(rep2.park_confirmed)
        self.assertEqual(rep2.holding_status, HoldingStatus.CONFIRMED_EMPTY)

    def test_02_abnormal_exception_ctrl_c_estop_never_park_and_preserve_original_exc(self) -> None:
        # 1) 业务异常：即使请求过停泊也禁止停泊，且保留原始异常
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.request_park_on_exit(True)
        with self.assertRaisesRegex(RuntimeError, "task boom"):
            with bot:
                bot.connect()
                raise RuntimeError("task boom")
        rep = bot.last_shutdown_result
        assert rep is not None
        self.assertEqual(rep.exit_reason, ExitReason.EXCEPTION)
        self.assertFalse(rep.park_allowed)
        self.assertFalse(rep.park_executed)
        self.assertEqual(rep.original_exception_type, "RuntimeError")
        self.assertEqual(rep.original_exception, "task boom")
        self.assertTrue(rep.manual_intervention_required)

        # 2) Ctrl+C (KeyboardInterrupt)：禁止停泊并保留原始 KeyboardInterrupt
        bot_kb = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_kb.request_park_on_exit(True)
        with self.assertRaises(KeyboardInterrupt):
            with bot_kb:
                bot_kb.connect()
                raise KeyboardInterrupt()
        rep_kb = bot_kb.last_shutdown_result
        assert rep_kb is not None
        self.assertEqual(rep_kb.exit_reason, ExitReason.KEYBOARD_INTERRUPT)
        self.assertFalse(rep_kb.park_allowed)
        self.assertFalse(rep_kb.park_executed)

        # 3) 急停后正常离开 with 块：急停锁存禁止停泊，且不宣称物理停止确认
        bot_es = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_es.request_park_on_exit(True)
        with bot_es:
            bot_es.connect()
            bot_es.estop()
        rep_es = bot_es.last_shutdown_result
        assert rep_es is not None
        self.assertEqual(rep_es.exit_reason, ExitReason.ESTOP)
        self.assertFalse(rep_es.park_allowed)
        self.assertFalse(rep_es.park_executed)
        self.assertFalse(rep_es.physical_stop_confirmed)
        self.assertTrue(rep_es.manual_intervention_required)

    def test_03_estop_never_skips_arm_when_gripper_stop_raises(self) -> None:
        arm = Mock()
        grip = Mock()
        grip.stop_force_control.side_effect = RuntimeError("gripper stop failed")
        bot = RobotPlatform("estop_iso", arm=arm, gripper=grip)
        bot.estop()
        arm.estop.assert_called_once()
        self.assertEqual(len(bot.last_estop_errors), 1)
        self.assertIn("gripper.stop_force_control", bot.last_estop_errors[0])

    def test_04_holding_suspected_stale_and_opening_only_never_park(self) -> None:
        now = time.perf_counter()

        # 1) HOLDING 状态 -> 禁止停泊，需人工处置
        st_hold = GripperState(connected=True, position=300.0, force_ctrl_state="HOLDING", timestamp=now)
        hs, fresh = assess_holding_status(st_hold, has_gripper=True, has_tactile=False, now_s=now)
        self.assertEqual(hs, HoldingStatus.HOLDING)
        self.assertTrue(fresh)
        dec = evaluate_exit_policy(
            exit_reason=ExitReason.USER_QUIT,
            park_requested=True,
            arm_connected=True,
            arm_enabled=True,
            arm_busy=False,
            inhibit_motion=False,
            holding_status=hs,
            feedback_fresh=fresh,
        )
        self.assertFalse(dec.allow_park)
        self.assertFalse(dec.allow_auto_release)
        self.assertTrue(dec.manual_intervention_required)

        # 2) 仅凭开度 (例如 900.0) 且无压触/未显式确认空手 -> UNKNOWN，不得推断空手
        st_open = GripperState(connected=True, position=900.0, force_ctrl_state="IDLE", timestamp=now)
        hs_open, fresh_open = assess_holding_status(st_open, has_gripper=True, has_tactile=False, now_s=now)
        self.assertEqual(hs_open, HoldingStatus.UNKNOWN)
        self.assertTrue(fresh_open)

        # 3) 压触检测到接触力 -> SUSPECTED_HOLDING
        tf_contact = TactileFrame(
            connected_left=True,
            connected_right=True,
            left_mn=[50.0] + [0.0] * 59,
            right_mn=[50.0] + [0.0] * 59,
            timestamp=now,
        )
        hs_tac, _ = assess_holding_status(st_open, tf_contact, has_gripper=True, has_tactile=True, now_s=now)
        self.assertEqual(hs_tac, HoldingStatus.SUSPECTED_HOLDING)

        # 4) 反馈过期 -> UNKNOWN, fresh=False
        st_stale = GripperState(connected=True, position=900.0, force_ctrl_state="IDLE", timestamp=now - 10.0)
        hs_stale, fresh_stale = assess_holding_status(st_stale, has_gripper=True, has_tactile=False, now_s=now)
        self.assertEqual(hs_stale, HoldingStatus.UNKNOWN)
        self.assertFalse(fresh_stale)

        # 5) RobotPlatform 持物状态下即使显式调用 disconnect(park_first=True) 也绝不停泊
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.connect()
        bot.tactile.set_synthetic_contact(320.0, active_taxels=10)
        bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)
        bot.disconnect(park_first=True)
        bot.arm.disconnect.assert_called_once_with(park_first=False)
        self.assertEqual(bot.last_shutdown_result.holding_status, HoldingStatus.SUSPECTED_HOLDING)

    def test_05_cleanup_substep_errors_isolated_and_borrowed_devices_preserved(self) -> None:
        arm = Mock()
        arm.is_connected = True
        arm.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        arm.last_disconnect_info = None
        grip = Mock()
        grip.shares_arm_controller = False
        grip.stop_force_control.side_effect = RuntimeError("stop err")
        cam_owned = Mock()
        cam_owned.disconnect.side_effect = OSError("cam err")
        cam_borrowed = Mock()
        tac = Mock()
        tac.disconnect.side_effect = ValueError("tac err")

        bot = RobotPlatform(
            "iso_err",
            arm=arm,
            gripper=grip,
            cameras={"wrist": cam_owned, "ext": cam_borrowed},
            tactile=tac,
            borrowed_devices=["camera:ext"],
        )
        rep = bot.shutdown(exit_reason=ExitReason.EXCEPTION, park_first=True, original_exception=KeyError("orig"))
        # 每个独立资源都尝试了清理，借用设备被保护跳过
        grip.disconnect.assert_called_once()
        cam_owned.disconnect.assert_called_once()
        cam_borrowed.disconnect.assert_not_called()
        tac.disconnect.assert_called_once()
        arm.disconnect.assert_called_once_with(park_first=False)
        self.assertEqual(rep.status, TeardownStatus.PARTIAL)
        self.assertFalse(rep.ok)
        self.assertEqual(len(rep.errors), 3)
        self.assertEqual(rep.original_exception_type, "KeyError")

        # 共享控制器夹爪不重复调用 gripper.disconnect()
        grip_shared = Mock()
        grip_shared.shares_arm_controller = True
        arm2 = Mock()
        arm2.is_connected = False
        arm2.last_disconnect_info = None
        bot2 = RobotPlatform("shared_g", arm=arm2, gripper=grip_shared)
        bot2.shutdown(park_first=False)
        grip_shared.stop_force_control.assert_called_once()
        grip_shared.disconnect.assert_not_called()

    def test_06_concurrent_disconnect_serialized_cleanly(self) -> None:
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.connect(connect_cameras=True)
        bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)
        errors = []

        def _worker():
            try:
                bot.disconnect(park_first=False)
            except Exception as exc:
                errors.append(exc)

        threads = [threading.Thread(target=_worker) for _ in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=3.0)
            self.assertFalse(t.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(bot.arm.disconnect.call_count, 1)
        self.assertIsNotNone(bot.last_shutdown_result)
        self.assertTrue(bot.last_shutdown_result.ok)

    def test_07_blocked_arm_thread_reports_incomplete_blocked(self) -> None:
        arm = Mock()
        arm.is_connected = True
        arm.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        arm.last_disconnect_info = {
            "completed": False,
            "thread_still_alive": True,
            "park_executed": False,
            "park_confirmed": False,
            "errors": ["worker_thread_join_timeout"],
        }
        bot = RobotPlatform("blocked_arm", arm=arm)
        rep = bot.shutdown(exit_reason=ExitReason.DISCONNECT_REQUEST, park_first=False)
        self.assertEqual(rep.status, TeardownStatus.INCOMPLETE_BLOCKED)
        self.assertFalse(rep.ok)
        self.assertIn("arm.worker_thread", rep.incomplete_resources)
        self.assertTrue(rep.manual_intervention_required)

    def test_08_c1_estop_during_cleanup_unresolved_timeout_and_invalid_timestamps(self) -> None:
        from robot_core import ActionResult

        def _fresh_bot():
            arm = Mock()
            arm.is_connected = True
            arm.get_state.side_effect = lambda: ArmState(
                connected=True, enabled=True, busy=False, timestamp=time.perf_counter()
            )
            arm.last_disconnect_info = None
            return RobotPlatform("c1", arm=arm)

        # 1) 清理回调期间触发急停 -> 撤销停泊许可
        bot1 = _fresh_bot()
        cam1 = Mock()
        cam1.disconnect.side_effect = bot1.estop
        bot1.cameras["wrist"] = cam1
        rep1 = bot1.shutdown(park_first=True)
        bot1.arm.estop.assert_called_once()
        bot1.arm.disconnect.assert_called_once_with(park_first=False)
        self.assertIn("inhibited_during_cleanup", rep1.motion_decision_reasons)

        # 2) 未解决超时动作 -> 禁止停泊
        bot2 = _fresh_bot()
        bot2.arm.move_joints_result.return_value = ActionResult("move_joints", "timed_out", error_code="timeout")
        bot2.move_joints_result([0.0] * 6)
        bot2.shutdown(park_first=True)
        bot2.arm.disconnect.assert_called_once_with(park_first=False)

        # 3) 缺失/NaN/Inf/未来时间戳 -> 均禁止停泊
        for bad_ts in (0.0, float("nan"), float("inf"), time.perf_counter() + 10.0):
            bot3 = _fresh_bot()
            bot3.arm.get_state.side_effect = None
            bot3.arm.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=bad_ts)
            bot3.shutdown(park_first=True)
            bot3.arm.disconnect.assert_called_once_with(park_first=False)

    def test_09_c2_repeated_disconnect_reentrant_callback_and_incomplete_retry(self) -> None:
        # 1) 同会话重复断开仅各释放一次
        arm1 = Mock()
        arm1.is_connected = True
        arm1.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        arm1.last_disconnect_info = None
        cam1 = Mock()
        bot1 = RobotPlatform("c2_rep", arm=arm1, cameras={"wrist": cam1})
        bot1.disconnect(park_first=False)
        bot1.disconnect(park_first=False)
        self.assertEqual((arm1.disconnect.call_count, cam1.disconnect.call_count), (1, 1))

        # 2) 清理回调重入不阻塞且不重复断开
        arm2 = Mock()
        arm2.is_connected = True
        arm2.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        arm2.last_disconnect_info = None
        cam2 = Mock()
        bot2 = RobotPlatform("c2_re", arm=arm2, cameras={"wrist": cam2})
        cam2.disconnect.side_effect = lambda: bot2.shutdown(park_first=False)
        t = threading.Thread(target=bot2.shutdown, daemon=True)
        t.start()
        t.join(timeout=1.5)
        self.assertFalse(t.is_alive())
        arm2.disconnect.assert_called_once()

        # 3) 首次部分失败后重试：仅重试未完成资源，不重复断开已成功资源
        arm3 = Mock()
        arm3.is_connected = True
        arm3.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        arm3.last_disconnect_info = None
        arm3.disconnect.side_effect = [OSError("first fail"), None]
        cam3 = Mock()
        bot3 = RobotPlatform("c2_retry", arm=arm3, cameras={"wrist": cam3})
        rep_a = bot3.shutdown(park_first=False)
        self.assertFalse(rep_a.ok)
        rep_b = bot3.shutdown(park_first=False)
        self.assertTrue(rep_b.ok)
        self.assertEqual(cam3.disconnect.call_count, 1)
        self.assertEqual(arm3.disconnect.call_count, 2)

    def test_10_r1_all_business_entries_rejected_during_shutdown_while_estop_preserved(self) -> None:
        from robot_core import ActionStatus
        from robot_core.adapters.mock_sim import MockArmAdapter, MockGripperAdapter

        arm = MockArmAdapter()
        arm.connect()
        grip = MockGripperAdapter()
        grip.connect()
        cam = Mock()
        bot = RobotPlatform("r1_all", arm=arm, gripper=grip, cameras={"wrist": cam})
        q_before = list(arm.get_state().joint_positions_deg)
        g_before = grip.get_state().position
        q_new = [5.0, -50.0, -50.0, 0.0, -40.0, 0.0]
        outcomes = {}

        def _during_close():
            outcomes["mj"] = bot.move_joints(q_new)
            outcomes["mjr"] = bot.move_joints_result(q_new).status
            outcomes["mc"] = bot.move_cartesian([0.25, 0.0, 0.18])[0]
            outcomes["mcr"] = bot.move_cartesian_result([0.25, 0.0, 0.18]).status
            outcomes["sg"] = bot.set_gripper_position(450.0, wait=True)
            outcomes["sgr"] = bot.set_gripper_position_result(450.0, wait=True).status
            outcomes["ag"] = bot.adaptive_grasp().force_ctrl_state
            outcomes["rel"] = bot.release().force_ctrl_state
            outcomes["park"] = bot.safe_park()
            # 急停仍可用
            bot.estop()

        cam.disconnect.side_effect = _during_close
        bot.shutdown(exit_reason=ExitReason.EXCEPTION, park_first=False)

        self.assertFalse(outcomes["mj"])
        self.assertEqual(outcomes["mjr"], ActionStatus.REJECTED)
        self.assertFalse(outcomes["mc"])
        self.assertEqual(outcomes["mcr"], ActionStatus.REJECTED)
        self.assertFalse(outcomes["sg"])
        self.assertEqual(outcomes["sgr"], ActionStatus.REJECTED)
        self.assertEqual(outcomes["ag"], "SAFETY_STOP")
        self.assertEqual(outcomes["rel"], "SAFETY_STOP")
        self.assertFalse(outcomes["park"])
        self.assertEqual(arm.get_state().joint_positions_deg, q_before)
        self.assertEqual(grip.get_state().position, g_before)

    def test_11_r2_in_flight_legacy_async_cross_resource_and_reconnect(self) -> None:
        from robot_core import ActionResult
        from robot_core.adapters.mock_sim import MockArmAdapter, MockGripperAdapter

        q = [4.0, -55.0, -55.0, 0.0, -45.0, 0.0]

        # 1) 在途动作尚未返回时并发退出 -> 禁止停泊
        arm1 = MockArmAdapter()
        arm1.connect()
        arm1.disconnect = Mock(wraps=arm1.disconnect)
        bot1 = RobotPlatform("r2_inflight", arm=arm1)
        entered, resume = threading.Event(), threading.Event()
        arm1.move_joints_result = lambda *a, **kw: (
            entered.set(),
            resume.wait(3.0),
            ActionResult("move_joints", "timed_out", error_code="timeout"),
        )[2]
        t = threading.Thread(target=lambda: bot1.move_joints_result(q))
        t.start()
        try:
            self.assertTrue(entered.wait(1.0))
            bot1.shutdown(park_first=True)
        finally:
            resume.set()
            t.join(timeout=3.0)
        self.assertFalse(t.is_alive())
        arm1.disconnect.assert_called_once_with(park_first=False)

        # 2) 旧接口 wait=False 提交 -> 禁止停泊
        arm2 = MockArmAdapter()
        arm2.connect()
        arm2.disconnect = Mock(wraps=arm2.disconnect)
        bot2 = RobotPlatform("r2_legacy_async", arm=arm2)
        self.assertTrue(bot2.move_joints(q, wait=False))
        bot2.shutdown(park_first=True)
        arm2.disconnect.assert_called_once_with(park_first=False)

        # 3) 关节超时不被无关夹爪成功清除
        arm3 = MockArmAdapter()
        arm3.connect()
        arm3.disconnect = Mock(wraps=arm3.disconnect)
        grip3 = MockGripperAdapter()
        grip3.connect()
        bot3 = RobotPlatform("r2_cross", arm=arm3, gripper=grip3)
        arm3.move_joints_result = Mock(return_value=ActionResult("move_joints", "timed_out", error_code="timeout"))
        bot3.move_joints_result(q)
        bot3.set_gripper_position_result(500.0, wait=True)
        bot3.shutdown(park_first=True, explicit_empty_confirmed=True)
        arm3.disconnect.assert_called_once_with(park_first=False)

        # 4) 重连新会话后复位并允许正常同步动作后的显式停泊
        bot4 = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot4.connect(connect_cameras=True)
        self.assertTrue(bot4.move_joints(q, wait=False))
        bot4.shutdown(park_first=False)
        ok_re, _ = bot4.connect(connect_cameras=True)
        self.assertTrue(ok_re)
        bot4.arm.disconnect = Mock(wraps=bot4.arm.disconnect)
        self.assertTrue(bot4.move_joints(q, wait=True))
        bot4.shutdown(park_first=True)
        bot4.arm.disconnect.assert_called_once_with(park_first=True)

    def test_12_legacy_sync_timeout_parity_and_zero_dispatch_rejection(self) -> None:
        from robot_core import ActionResult, ArmAdapter
        from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter

        # 1) 真实 AliciaMArmAdapter：旧 move_joints 等待超时禁止停泊，成功允许停泊，均仅下发一次
        for reply in (False, True):
            arm = AliciaMArmAdapter()
            ctrl = Mock(is_connected=True, last_disconnect_info=None)
            arm._ctrl = ctrl
            arm.get_state = lambda: ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())

            def _submit(**kw):
                if reply:
                    kw["on_done"](True)
                return True

            ctrl.send_joint_target.side_effect = _submit
            bot = RobotPlatform("p_alicia_j", arm=arm)
            self.assertIs(bot.move_joints([0.0] * 6, wait=True, timeout_s=0.001), reply)
            ctrl.send_joint_target.assert_called_once()
            bot.shutdown(park_first=True)
            ctrl.disconnect.assert_called_once_with(park_first=reply)

        # 2) 旧 move_cartesian 超时禁止停泊（单次下发）
        arm_c = AliciaMArmAdapter()
        ctrl_c = Mock(is_connected=True, last_disconnect_info=None)
        arm_c._ctrl = ctrl_c
        arm_c.get_state = lambda: ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        arm_c.move_cartesian_result = Mock(return_value=ActionResult("move_cartesian", "timed_out", error_code="timeout"))
        bot_c = RobotPlatform("p_alicia_c", arm=arm_c)
        ok_c, _ = bot_c.move_cartesian([0.25, 0.0, 0.18], wait=True)
        self.assertFalse(ok_c)
        arm_c.move_cartesian_result.assert_called_once()
        bot_c.shutdown(park_first=True)
        ctrl_c.disconnect.assert_called_once_with(park_first=False)

        # 3) 旧 set_gripper_position 超时禁止停泊（单次下发）
        arm_g = AliciaMArmAdapter()
        ctrl_g = Mock(is_connected=True, last_disconnect_info=None)
        arm_g._ctrl = ctrl_g
        arm_g.get_state = lambda: ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        grip_g = AliciaMGripperAdapter(arm_adapter=arm_g)
        grip_g.set_position_result = Mock(return_value=ActionResult("set_gripper_position", "timed_out", error_code="timeout"))
        bot_g = RobotPlatform("p_alicia_g", arm=arm_g, gripper=grip_g)
        self.assertIs(bot_g.set_gripper_position(500.0, wait=True), False)
        grip_g.set_position_result.assert_called_once()
        bot_g.shutdown(park_first=True, explicit_empty_confirmed=True)
        ctrl_g.disconnect.assert_called_once_with(park_first=False)

        # 4) 零下发参数拒绝 (REJECTED) 不得误杀正常显式停泊
        arm_r = AliciaMArmAdapter()
        ctrl_r = Mock(is_connected=True, last_disconnect_info=None)
        arm_r._ctrl = ctrl_r
        arm_r.get_state = lambda: ArmState(connected=True, enabled=True, busy=False, timestamp=time.perf_counter())
        bot_r = RobotPlatform("p_alicia_rej", arm=arm_r)
        self.assertIs(bot_r.move_joints([float("nan")] * 6, wait=True), False)
        ctrl_r.send_joint_target.assert_not_called()
        bot_r.shutdown(park_first=True)
        ctrl_r.disconnect.assert_called_once_with(park_first=True)

        # 5) 第三方仅实现旧 move_joints 的适配器：单次下发，False 保守禁止停泊，True 允许正常停泊
        class _LegacyOnlyArm(ArmAdapter):
            def __init__(self, ret: bool) -> None:
                self._ret = ret
                self._connected = True
                self.calls = 0
                self.disconnect_calls = []

            def connect(self, **kwargs):
                return True, "ok"

            def disconnect(self, park_first: bool = True) -> None:
                self.disconnect_calls.append(park_first)
                self._connected = False

            @property
            def is_connected(self) -> bool:
                return self._connected

            def get_state(self) -> ArmState:
                return ArmState(connected=self._connected, enabled=True, busy=False, timestamp=time.perf_counter())

            def set_enabled(self, enabled: bool) -> None:
                pass

            def estop(self) -> None:
                pass

            def set_speed(self, speed: float):
                return speed, "legacy"

            def move_joints(self, joints_deg, gripper=None, speed=None, wait=True, timeout_s=15.0) -> bool:
                self.calls += 1
                return self._ret

            def move_cartesian(self, xyz_m, mode="MoveL", arch_clearance_m=0.06, gripper_end=None, speed=None, wait=True, timeout_s=20.0):
                return self._ret, "legacy"

            def safe_park(self) -> bool:
                return True

        for ret in (False, True):
            la = _LegacyOnlyArm(ret)
            bot_l = RobotPlatform("legacy_3p", arm=la)
            self.assertIs(bot_l.move_joints([0.0] * 6, wait=True), ret)
            self.assertEqual(la.calls, 1)
            bot_l.shutdown(park_first=True)
            self.assertEqual(la.disconnect_calls, [ret])


if __name__ == "__main__":
    unittest.main(verbosity=2)
