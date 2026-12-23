"""Additional offline checks for handoff 010. No device connection."""
import threading
import unittest

from p0_03a_review_probe import MockArmAdapter, fake_arm, require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03A revision review")


class RevisionReview(unittest.TestCase):
    def check_invalid(self, arm, target, **kwargs):
        try:
            res = arm.move_joints_result(target, **kwargs)
        except (ValueError, TypeError, OverflowError) as exc:
            outcome = type(exc).__name__
        else:
            outcome = res.error_code.value
        return outcome

    def test_missing_timeout_does_not_mutate_mock(self):
        arm = MockArmAdapter()
        arm.connect()
        before = list(arm.get_state().joint_positions_deg)
        outcome = self.check_invalid(arm, [5.] * 6, timeout_s=None)
        self.assertEqual(arm.get_state().joint_positions_deg, before, outcome)
        self.assertEqual(outcome, "invalid_argument")

    def test_missing_axis_does_not_change_speed_or_send(self):
        arm = fake_arm()
        outcome = self.check_invalid(arm, [0.] * 5 + [None], speed=12., wait=False)
        self.assertEqual(arm._ctrl.method_calls, [], outcome)
        self.assertEqual(outcome, "invalid_argument")

    def test_wait_overflow_does_not_send(self):
        arm = fake_arm()
        outcome = self.check_invalid(arm, [0.] * 6, timeout_s=threading.TIMEOUT_MAX * 2)
        self.assertEqual(arm._ctrl.method_calls, [], outcome)
        self.assertEqual(outcome, "invalid_argument")

    def test_nan_control(self):
        arm = fake_arm()
        outcome = self.check_invalid(arm, [0.] * 5 + [float("nan")], speed=12.)
        self.assertEqual(arm._ctrl.method_calls, [])
        self.assertEqual(outcome, "invalid_argument")


if __name__ == "__main__":
    unittest.main(verbosity=2)
