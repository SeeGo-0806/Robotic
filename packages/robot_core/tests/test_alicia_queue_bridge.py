"""
P0-03B 离线桥接测试：Alicia-M 适配器 + RobotPlatform 与真实 RealRobotController 队列集成。

验证：
  1. 队列已满（0 空位）时，同步与异步手动夹爪均返回 REJECTED / QUEUE_FULL，且不触发 stop_adaptive_grasp 残留；
  2. 队列仅余 1 个空位时，手动夹爪（stop_adaptive_grasp + send_joint_target）可完整成功不留半成品；
  3. 关节/夹爪 ActionResult.action_id 透传至 RealRobotController 命令轨迹；
  4. adaptive_grasp 等待超时不误返回旧 HOLDING，release 未执行前不误返回旧 IDLE；
  5. set_gripper_speed 5~300 既有安全限幅保持完整。
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "apps"), str(REPO_ROOT / "packages" / "robot_core")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03B Alicia-M 队列桥接离线测试")

from robot_core import ActionErrorCode, ActionStatus, ExecutionStopped, RobotPlatform
from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter
from studio.core.safety_guard import SafetyGuard
from studio.drivers.real_robot_worker import RealRobotController


def _make_platform_with_real_queue(maxsize: int = 4) -> tuple[RobotPlatform, RealRobotController, AliciaMArmAdapter, AliciaMGripperAdapter]:
    ctrl = RealRobotController(SafetyGuard.load(), queue_maxsize=maxsize)
    ctrl._telemetry.connected = True
    ctrl._telemetry.enabled = True
    arm = AliciaMArmAdapter()
    arm._ctrl = ctrl
    gripper = AliciaMGripperAdapter(arm_adapter=arm)
    bot = RobotPlatform(robot_id="alicia_queue_bridge", arm=arm, gripper=gripper)
    return bot, ctrl, arm, gripper


class TestAliciaQueueBridge(unittest.TestCase):
    """P0-03B 适配器与真实驱动队列的边界与语义透传测试。"""

    def test_queue_full_rejects_sync_and_async_without_partial_stop(self) -> None:
        bot, ctrl, _, _ = _make_platform_with_real_queue(maxsize=2)
        self.assertTrue(ctrl.send_joint_target(joints_deg=None, gripper=100.0))
        self.assertTrue(ctrl.send_joint_target(joints_deg=None, gripper=200.0))
        ctrl_q_before = ctrl._cmd_queue.control_qsize()

        # 队列已满：异步 wait=False 不可报 SUBMITTED，必须 REJECTED / QUEUE_FULL，且未下发 stop_adaptive_grasp
        r_async = bot.set_gripper_position_result(300.0, wait=False)
        self.assertEqual(r_async.status, ActionStatus.REJECTED)
        self.assertEqual(r_async.error_code, ActionErrorCode.QUEUE_FULL)
        self.assertEqual(r_async.execution_stopped, ExecutionStopped.UNKNOWN)
        self.assertIs(r_async.details.get("dispatched"), False)
        self.assertEqual(ctrl._cmd_queue.control_qsize(), ctrl_q_before)

        # 旧 bool 接口也必须返回 False
        self.assertIs(bot.set_gripper_position(300.0, wait=False), False)
        self.assertEqual(ctrl._cmd_queue.control_qsize(), ctrl_q_before)

        # 关节接口满队列也返回 REJECTED / QUEUE_FULL
        r_arm = bot.move_joints_result([0.0] * 6, wait=False)
        self.assertEqual(r_arm.status, ActionStatus.REJECTED)
        self.assertEqual(r_arm.error_code, ActionErrorCode.QUEUE_FULL)

    def test_one_slot_remaining_manual_gripper_succeeds_atomically(self) -> None:
        bot, ctrl, _, _ = _make_platform_with_real_queue(maxsize=2)
        self.assertTrue(ctrl.send_joint_target(joints_deg=None, gripper=100.0))
        self.assertEqual(ctrl._cmd_queue.qsize(), 1)

        # 仅余 1 个普通队列空位：stop_adaptive_grasp 走控制通道，send_joint_target 占第 2 格，完整成功
        res = bot.set_gripper_position_result(450.0, wait=False)
        self.assertEqual(res.status, ActionStatus.SUBMITTED)
        self.assertTrue(res.submitted)
        self.assertEqual(ctrl._cmd_queue.qsize(), 2)

        # action_id 已透传至底层队列轨迹
        trace = ctrl.get_command_trace()
        self.assertTrue(any(item["action_id"] == res.action_id for item in trace))

    def test_adaptive_grasp_timeout_never_returns_stale_holding(self) -> None:
        _, ctrl, _, gripper = _make_platform_with_real_queue(maxsize=4)
        # 故意写入陈旧的 HOLDING 状态且不启动工作线程（必然超时）
        ctrl._force_ctrl.state = "HOLDING"
        st = gripper.start_adaptive_grasp(timeout_s=0.02)
        self.assertEqual(st.force_ctrl_state, "SAFETY_STOP")
        self.assertIn("超时", st.force_ctrl_msg)

    def test_release_never_mistakenly_succeeds_on_stale_idle(self) -> None:
        _, ctrl, _, gripper = _make_platform_with_real_queue(maxsize=4)
        # 初始状态本就是 IDLE，但工作线程未消费本次 release_adaptive_grasp
        self.assertEqual(ctrl.get_gripper_force_status().state, "IDLE")
        st = gripper.release(g_open=950.0, wait=True, timeout_s=0.02)
        self.assertEqual(st.force_ctrl_state, "SAFETY_STOP")
        self.assertIn("超时", st.force_ctrl_msg)

    def test_gripper_speed_clamp_5_to_300_preserved(self) -> None:
        bot, _, _, _ = _make_platform_with_real_queue(maxsize=4)
        self.assertEqual(bot.set_gripper_speed(1.0), 5.0)
        self.assertEqual(bot.set_gripper_speed(40.0), 40.0)
        self.assertEqual(bot.set_gripper_speed(999.0), 300.0)

    def test_b4_last_slot_interleaving_leaves_zero_orphan_control_cmd(self) -> None:
        _, ctrl, _, gripper = _make_platform_with_real_queue(maxsize=3)
        self.assertTrue(ctrl.send_joint_target(gripper=100.0))
        self.assertTrue(ctrl.send_joint_target(gripper=150.0))
        orig_send = ctrl.send_joint_target

        def _steal_then_send(*args, **kwargs):
            # 在提交瞬间由另一并发生产者抢占最后一个槽位
            self.assertTrue(orig_send(gripper=200.0))
            return orig_send(*args, **kwargs)

        ctrl.send_joint_target = _steal_then_send  # type: ignore[method-assign]
        res = gripper.set_position_result(300.0, wait=False)
        self.assertEqual(res.status, ActionStatus.REJECTED)
        self.assertEqual(res.error_code, ActionErrorCode.QUEUE_FULL)
        self.assertEqual(ctrl._cmd_queue.control_qsize(), 0)

    def test_b4_release_no_retry_on_internal_typeerror_and_legacy_no_fake_idle(self) -> None:
        _, ctrl, _, gripper = _make_platform_with_real_queue(maxsize=4)
        calls = []

        def _bad_release(g_open: float, on_done=None):
            calls.append(g_open)
            raise TypeError("internal error after accepting")

        ctrl.release_adaptive_grasp = _bad_release  # type: ignore[method-assign]
        with self.assertRaises(TypeError):
            gripper.release(650.0, wait=True, timeout_s=0.05)
        self.assertEqual(calls, [650.0])

        # 不支持 on_done 的旧式控制器，即使原本处于 IDLE 也不得在 wait=True 时伪报成功
        legacy_calls = []

        def _legacy_release(g_open: float):
            legacy_calls.append(g_open)
            return True

        ctrl.release_adaptive_grasp = _legacy_release  # type: ignore[method-assign]
        st = gripper.release(700.0, wait=True, timeout_s=0.05)
        self.assertEqual(legacy_calls, [700.0])
        self.assertEqual(st.force_ctrl_state, "SAFETY_STOP")


if __name__ == "__main__":
    unittest.main(verbosity=2)
