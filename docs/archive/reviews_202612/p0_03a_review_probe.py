"""Independent P0-03A acceptance cases. No hardware, SDK or network."""
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "packages/robot_core")]
from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03A offline review")

from robot_core import ActionResult, RobotPlatform
from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter
from robot_core.adapters.mock_sim import MockGripperAdapter, MockArmAdapter


def fake_arm():
    arm = AliciaMArmAdapter()
    arm._ctrl = Mock(is_connected=True)
    return arm


class ContractReview(unittest.TestCase):
    def test_missing_callback_does_not_prove_execution_ended(self):
        arm = fake_arm()
        result = arm.move_joints_result([0] * 6, wait=True, timeout_s=0.001)
        arm._ctrl.send_joint_target.assert_called_once()
        self.assertFalse(result.is_execution_terminal, result.status)

    def test_submission_rejection_cannot_turn_into_success(self):
        arm = fake_arm()
        def reject(**kwargs):
            kwargs["on_done"](True)
            return False
        arm._ctrl.send_joint_target.side_effect = reject
        gripper = AliciaMGripperAdapter(arm)
        self.assertFalse(gripper.set_position(300, wait=True))

    def test_unconnected_does_not_confirm_stop(self):
        arm = fake_arm()
        arm._ctrl.is_connected = False
        result = AliciaMGripperAdapter(arm).set_position_result(300, wait=True)
        arm._ctrl.send_joint_target.assert_not_called()
        self.assertNotEqual(result.execution_stopped.value, "true")

    def test_mock_invalid_speed_preserves_state(self):
        grip = MockGripperAdapter()
        grip.connect()
        before = grip.get_state().position
        try:
            result = grip.set_position_result(123, speed=float("nan"))
        except (ValueError, TypeError):
            pass
        else:
            self.assertFalse(result.succeeded)
        self.assertEqual(grip.get_state().position, before)

    def test_nonfinite_timeout_never_dispatched(self):
        arm = fake_arm()
        try:
            arm.move_joints_result([0] * 6, wait=False, timeout_s=float("inf"))
        except (ValueError, TypeError):
            pass
        arm._ctrl.send_joint_target.assert_not_called()

    def test_wrong_dof_not_silently_truncated(self):
        arm = MockArmAdapter()
        arm.connect()
        dof = arm.get_state().dof
        self.assertFalse(arm.move_joints_result([1] * (dof + 1), wait=True).succeeded)

    def test_verified_evidence_cannot_vanish(self):
        result = ActionResult("a", "succeeded", completion_level="feedback_verified",
                              source="real", started_at=1, finished_at=2,
                              feedback_evidence={"encoder": [123]})
        try:
            result.feedback_evidence.clear()
        except (TypeError, AttributeError):
            pass
        self.assertTrue(result.feedback_evidence)
        self.assertEqual(ActionResult.from_json(result.to_json()), result)

    def test_inconsistent_duration(self):
        with self.assertRaises((TypeError, ValueError)):
            ActionResult("a", "succeeded", completion_level="driver_reported",
                         started_at=1, finished_at=2, duration_s=99)

    def test_replay_rejects_text_boolean(self):
        data = ActionResult("a", "unknown").to_dict()
        data["cancel_requested"] = "false"
        with self.assertRaises((TypeError, ValueError)):
            ActionResult.from_dict(data)

    def test_missing_id_not_invented_on_replay(self):
        data = ActionResult("a", "unknown").to_dict()
        del data["action_id"]
        with self.assertRaises((KeyError, TypeError, ValueError)):
            ActionResult.from_dict(data)

    def test_positive_control_success_once(self):
        arm = fake_arm()
        arm._ctrl.send_joint_target.side_effect = lambda **kw: kw["on_done"](True)
        bot = RobotPlatform("fake", gripper=AliciaMGripperAdapter(arm))
        result = bot.set_gripper_position_result(300, wait=True)
        arm._ctrl.send_joint_target.assert_called_once()
        self.assertTrue(result.succeeded)
        self.assertFalse(result.has_verified_feedback)
        self.assertEqual(ActionResult.from_json(result.to_json()), result)


if __name__ == "__main__":
    unittest.main(verbosity=2)
