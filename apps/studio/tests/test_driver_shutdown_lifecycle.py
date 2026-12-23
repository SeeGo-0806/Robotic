"""
P0-03C 离线故障注入测试：RealRobotController 退出清理、SDK 阻塞超时、会话隔离与回调重入（生产 _worker_loop）
"""

from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROBOTIC_ROOT = Path(__file__).resolve().parents[3]
if str(ROBOTIC_ROOT) not in sys.path:
    sys.path.insert(0, str(ROBOTIC_ROOT))
if str(ROBOTIC_ROOT / "apps") not in sys.path:
    sys.path.insert(0, str(ROBOTIC_ROOT / "apps"))

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03C 驱动退出与阻塞清理测试")

from studio.drivers.real_robot_worker import RealRobotController, SafetyGuard


def _make_fake_robot(angles_deg=(0.0, -35.0, -45.0, 0.0, -25.0, 0.0), gripper=420.0):
    import numpy as np

    robot = Mock()
    robot.control_mode.value = "POS"
    robot.set_robot_state.return_value = True
    st = SimpleNamespace(
        angles=np.deg2rad(list(angles_deg)).tolist(),
        velocities=[0.0] * 6,
        torques=[0.0] * 6,
        kps=[50.0] * 7,
        kds=[1.5] * 7,
        temperatures=[30.0] * 7,
        gripper=float(gripper),
        serial_number="SN-MOCK",
        hardware_version="HW-MOCK",
        firmware_version="FW-MOCK",
    )
    robot.get_robot_state.return_value = st
    robot.get_version.return_value = st
    robot.get_pose.return_value = None
    return robot


class TestDriverShutdownLifecycle(unittest.TestCase):
    def _make_ctrl(self, *, queue_maxsize: int = 32):
        ctrl = RealRobotController(SafetyGuard.load(), queue_maxsize=queue_maxsize)
        from studio.tests.test_driver_queue_lifecycle import _fixed_axis_pose_fixture
        ctrl._ensure_fk = Mock()
        ctrl.safety.evaluate_pose_under_workspace = _fixed_axis_pose_fixture(ctrl.safety.safe_park_joints_deg)
        ctrl._update_fk_fields = Mock(return_value=([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1, 0, 0, 0, 1, 0, 0, 0, 1]))
        ctrl.compute_gravity_torque_7 = Mock(return_value=[0.0] * 7)
        ctrl.read_fast_cached_state = Mock(return_value=None)
        return ctrl

    def test_01_normal_shutdown_park_first_preserves_gripper_and_confirms(self) -> None:
        ctrl = self._make_ctrl()
        park_q = list(ctrl.safety.safe_park_joints_deg)
        robot = _make_fake_robot(angles_deg=park_q, gripper=420.0)
        state = robot.get_robot_state.return_value
        robot.get_robot_state.side_effect = lambda key: SimpleNamespace(**vars(state), timestamp=time.time())
        sdk = SimpleNamespace(create_robot=lambda **_kw: robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ok, _ = ctrl.connect("fake", "fake", timeout_sec=3.0)
            self.assertTrue(ok)
            ctrl.disconnect(park_first=True, join_timeout_s=3.0)

        info = ctrl.last_disconnect_info
        self.assertTrue(info["completed"])
        self.assertFalse(info["thread_still_alive"])
        self.assertTrue(info["park_executed"])
        self.assertTrue(info["park_confirmed"])
        # 停泊不得隐式把夹爪覆写为 900.0（应维持当前 420.0）
        sent_g = [c.kwargs["gripper_value"] for c in robot.set_robot_state.call_args_list]
        self.assertTrue(sent_g)
        self.assertTrue(all(abs(g - 420.0) < 1e-3 for g in sent_g), sent_g)
        robot.disconnect.assert_called_once()

    def test_02_blocked_sdk_timeout_preserves_handle_blocks_reconnect_and_unblocks_cleanly(self) -> None:
        ctrl = self._make_ctrl()
        entered_block = threading.Event()
        release_block = threading.Event()
        robot = _make_fake_robot()
        orig_st = robot.get_robot_state.return_value

        def _blocking_send(**_kw):
            entered_block.set()
            release_block.wait(5.0)
            return True

        robot.set_robot_state.side_effect = _blocking_send
        sdk = SimpleNamespace(create_robot=lambda **_kw: robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ok, _ = ctrl.connect("fake", "fake", timeout_sec=3.0)
            self.assertTrue(ok)
            self.assertTrue(ctrl.send_joint_target(gripper=410.0, wait_done=False))
            self.assertTrue(entered_block.wait(2.0))

            # 1) 有界等待超时：保留活跃线程句柄，标记未完成，禁止误报已断开
            t0 = time.perf_counter()
            ctrl.disconnect(park_first=False, join_timeout_s=0.15)
            dt = time.perf_counter() - t0
            self.assertLess(dt, 1.5)
            self.assertTrue(ctrl.shutdown_incomplete)
            self.assertIsNotNone(ctrl._thread)
            self.assertTrue(ctrl._thread.is_alive())
            info = ctrl.last_disconnect_info
            self.assertFalse(info["completed"])
            self.assertTrue(info["thread_still_alive"])
            self.assertIn("worker_thread_join_timeout", info["errors"])
            self.assertNotEqual(ctrl.get_telemetry().status_msg, "真机已断开")

            # 2) 阻塞期间禁止重连覆盖旧会话
            ok_re, msg_re = ctrl.connect("fake", "fake", timeout_sec=1.0)
            self.assertFalse(ok_re)
            self.assertIn("禁止重连", msg_re)

            # 3) 解除模拟阻塞后，旧线程可干净收尾退出
            old_thr = ctrl._thread
            release_block.set()
            old_thr.join(timeout=3.0)
            self.assertFalse(old_thr.is_alive())
            self.assertFalse(ctrl.shutdown_incomplete)
            self.assertIsNone(ctrl._thread)
            self.assertFalse(ctrl.is_connected)
            robot.disconnect.assert_called_once()
        _ = orig_st

    def test_03_reentrant_disconnect_from_callback_no_self_join_deadlock(self) -> None:
        ctrl = self._make_ctrl()
        robot = _make_fake_robot()
        cb_errors = []
        cb_done = threading.Event()

        def _cb(_ok):
            try:
                ctrl.disconnect(park_first=True, join_timeout_s=1.0)
            except Exception as exc:
                cb_errors.append(exc)
            finally:
                cb_done.set()

        sdk = SimpleNamespace(create_robot=lambda **_kw: robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ok, _ = ctrl.connect("fake", "fake", timeout_sec=3.0)
            self.assertTrue(ok)
            thr = ctrl._thread
            self.assertTrue(ctrl.send_joint_target(gripper=430.0, wait_done=False, on_done=_cb))
            self.assertTrue(cb_done.wait(3.0))
            self.assertEqual(cb_errors, [])
            thr.join(timeout=3.0)
            self.assertFalse(thr.is_alive())
            self.assertFalse(ctrl.is_connected)

    def test_04_full_queue_shutdown_settles_all_pending_once_zero_dispatch(self) -> None:
        ctrl = self._make_ctrl(queue_maxsize=4)
        robot = _make_fake_robot()
        gate = threading.Event()
        entered = threading.Event()

        def _hold_once(**_kw):
            entered.set()
            gate.wait(3.0)
            return True

        robot.set_robot_state.side_effect = _hold_once
        sdk = SimpleNamespace(create_robot=lambda **_kw: robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ok, _ = ctrl.connect("fake", "fake", timeout_sec=3.0)
            self.assertTrue(ok)
            # 先发 1 条卡住 worker，再填满 4 条普通队列
            first_cb = []
            self.assertTrue(ctrl.send_joint_target(gripper=350.0, wait_done=False, on_done=first_cb.append))
            self.assertTrue(entered.wait(2.0))
            queued_cbs = []
            for i in range(4):
                self.assertTrue(
                    ctrl.send_joint_target(gripper=float(400 + i), wait_done=False, on_done=lambda r, idx=i: queued_cbs.append((idx, r)))
                )
            self.assertFalse(ctrl.send_joint_target(gripper=999.0))
            gate.set()
            ctrl.disconnect(park_first=False, join_timeout_s=3.0)

        self.assertEqual(len(first_cb), 1)
        self.assertEqual(queued_cbs, [(0, False), (1, False), (2, False), (3, False)])
        self.assertEqual(robot.set_robot_state.call_count, 1)

    def test_05_session_isolation_late_old_thread_never_clobbers_new_session(self) -> None:
        ctrl = self._make_ctrl()
        old_robot = _make_fake_robot()
        new_robot = _make_fake_robot()
        ctrl._session_id = 2
        ctrl._robot = new_robot
        ctrl._telemetry.connected = True

        # 模拟旧会话 (session_id=1) 在新会话已建立后退出 finally
        ctrl._stop_evt.set()
        sdk = SimpleNamespace(create_robot=lambda **_kw: old_robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ctrl._worker_loop("fake", "fake", session_id=1)

        old_robot.disconnect.assert_called_once()
        # 新会话状态未被旧线程覆写
        self.assertIs(ctrl._robot, new_robot)
        self.assertTrue(ctrl.is_connected)

    def test_06_c3_sdk_disconnect_exception_reported_and_preserved(self) -> None:
        ctrl = self._make_ctrl()
        robot = _make_fake_robot()
        robot.disconnect.side_effect = OSError("injected serial close error")
        sdk = SimpleNamespace(create_robot=lambda **_kw: robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ok, _ = ctrl.connect("fake", "fake", timeout_sec=3.0)
            self.assertTrue(ok)
            ctrl.disconnect(park_first=False, join_timeout_s=3.0)

        robot.disconnect.assert_called_once()
        info1 = ctrl.last_disconnect_info
        self.assertFalse(info1["completed"])
        self.assertFalse(info1["thread_still_alive"])
        self.assertTrue(any("injected serial close error" in e for e in info1["errors"]), info1)
        self.assertNotEqual(ctrl.get_telemetry().status_msg, "真机已断开")

        # 重复断开不得抹掉已记录的 SDK 断开错误
        ctrl.disconnect(park_first=False, join_timeout_s=1.0)
        info2 = ctrl.last_disconnect_info
        self.assertFalse(info2["completed"])
        self.assertTrue(info2["errors"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
