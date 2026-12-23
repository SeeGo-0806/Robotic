"""Handoff 024: platform shutdown admission and pending actions, mock only."""
import threading
import unittest
from unittest.mock import Mock
from p0_03c_review_probe import ActionResult, ExitReason, RobotPlatform, require_env
from robot_core.adapters.mock_sim import MockArmAdapter, MockGripperAdapter

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03C second review")


class Admission(unittest.TestCase):
    def setUp(self):
        self.arm = MockArmAdapter()
        self.arm.connect()
        self.arm.disconnect = Mock(wraps=self.arm.disconnect)
        self.bot = RobotPlatform("offline", arm=self.arm)
        self.q = [4., -55., -55., 0., -45., 0.]

    def test_normal_motion_before_shutdown(self):
        self.assertTrue(self.bot.move_joints(self.q, wait=True))
        self.assertEqual(self.arm.get_state().joint_positions_deg, self.q)
        self.bot.shutdown(park_first=True)
        self.arm.disconnect.assert_called_once_with(park_first=True)

    def during_cleanup(self, structured):
        cam = Mock()
        self.bot.cameras["wrist"] = cam
        before = self.arm.get_state().joint_positions_deg
        entered = []
        def on_close():
            entered.append(True)
            if structured:
                self.bot.move_joints_result(self.q)
            else:
                self.bot.move_joints(self.q)
        cam.disconnect.side_effect = on_close
        self.bot.shutdown(exit_reason=ExitReason.EXCEPTION, park_first=False)
        self.assertEqual(entered, [True])
        self.assertEqual(self.arm.get_state().joint_positions_deg, before)

    def test_legacy_entry_during_shutdown(self):
        self.during_cleanup(False)

    def test_result_entry_during_shutdown(self):
        self.during_cleanup(True)

    def test_structured_submission_inhibits_park(self):
        self.assertTrue(self.bot.move_joints_result(self.q, wait=False).submitted)
        self.bot.shutdown(park_first=True)
        self.arm.disconnect.assert_called_once_with(park_first=False)

    def test_legacy_submission_inhibits_park(self):
        self.assertTrue(self.bot.move_joints(self.q, wait=False))
        self.bot.shutdown(park_first=True)
        self.arm.disconnect.assert_called_once_with(park_first=False)

    def test_in_flight_before_result(self):
        entered, resume = threading.Event(), threading.Event()
        results = []
        def pending(*args, **kwargs):
            entered.set()
            resume.wait(3)
            return ActionResult("move_joints", "timed_out", error_code="timeout")
        self.arm.move_joints_result = pending
        t = threading.Thread(target=lambda: results.append(self.bot.move_joints_result(self.q)))
        t.start()
        try:
            self.assertTrue(entered.wait(1))
            self.bot.shutdown(park_first=True)
        finally:
            resume.set()
            t.join(4)
        self.assertFalse(t.is_alive())
        self.assertEqual(len(results), 1)
        self.arm.disconnect.assert_called_once_with(park_first=False)

    def test_gripper_cannot_confirm_timed_out_arm(self):
        self.bot.gripper = MockGripperAdapter()
        self.bot.gripper.connect()
        self.arm.move_joints_result = Mock(return_value=ActionResult(
            "move_joints", "timed_out", error_code="timeout"))
        self.bot.move_joints_result(self.q)
        self.bot.set_gripper_position_result(500., wait=True)
        self.bot.shutdown(park_first=True, explicit_empty_confirmed=True)
        self.arm.disconnect.assert_called_once_with(park_first=False)


if __name__ == "__main__":
    unittest.main(verbosity=2)
