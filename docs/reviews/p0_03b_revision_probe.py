"""Handoff 016. Deterministic offline transitions using the production worker."""
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import p0_03b_review_probe as base

if __name__ == "__main__":
    base.require_env("msdk", task_name="P0-03B revision review")


class Transitions(unittest.TestCase):
    setUp = base.Review.setUp
    consume = base.Review.consume

    def test_release_after_grasp_without_cancel(self):
        old = []
        self.assertTrue(self.c.start_adaptive_grasp(old.append))
        self.assertTrue(self.c.release_adaptive_grasp(506., self.events.append))
        self.consume(4)
        self.assertEqual(len(old), 1)
        self.robot.set_robot_state.assert_called_once()
        self.assertEqual(self.events, [True])

    def test_cancel_from_superseded_grasp_callback(self):
        cancelled_at = []
        def superseded(status):
            self.c.cancel_motion()
            cancelled_at.append(self.robot.set_robot_state.call_count)
        self.assertTrue(self.c.start_adaptive_grasp(superseded))
        self.assertTrue(self.c.release_adaptive_grasp(506., self.events.append))
        self.consume(4)
        self.assertEqual(cancelled_at, [0])
        targets = [x.kwargs["gripper_value"] for x in self.robot.set_robot_state.call_args_list]
        self.assertEqual((targets, self.events), ([], [False]))

    def test_manual_takeover_settles_release_before_exit(self):
        self.assertTrue(self.c.release_adaptive_grasp(900., self.events.append))
        manual = self.grip.set_position_result(400., wait=False)
        self.assertTrue(manual.submitted)
        observations = []
        original = self.c._settle_active_release_cmd
        def observe(*args, **kwargs):
            if kwargs.get("reason") == "worker_exit":
                observations.extend(self.events)
            return original(*args, **kwargs)
        with patch.object(self.c, "_settle_active_release_cmd", observe):
            self.consume(4)
        self.assertEqual(self.robot.set_robot_state.call_args.kwargs["gripper_value"], 400.)
        self.assertEqual(observations, [False], f"after worker exit: {self.events}")
        self.assertEqual(self.events, [False])

    def stream(self, accepted):
        c = self.c
        c._telemetry.angles_deg = [0., -55., -55., 0., -45., 0.]
        self.robot.control_mode.value = "MIT"
        self.robot.send_mit_command.return_value = True
        self.robot.set_robot_state.return_value = accepted
        c.compute_full_feedforward_torque_7 = Mock(return_value=[0.] * 7)
        self.assertTrue(c.stream_joint_path([[3., -55., -55., 0., -45., 0.]],
                                             gripper_end=650., on_done=self.events.append))
        sdk = SimpleNamespace(create_robot=lambda **kw: self.robot, MitParams=SimpleNamespace)
        clock = Mock()
        clock.perf_counter.side_effect = (i * .01 for i in range(10000))
        polls = 0
        def poll(**kw):
            nonlocal polls
            polls += 1
            if self.events or polls > 100:
                c._stop_evt.set()
        c._poll_once = poll
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}), patch.object(base.engine, "time", clock), \
                patch.object(base.engine, "precise_wait_until"):
            c._worker_loop("fake", "fake")
        self.assertGreater(self.robot.send_mit_command.call_count, 0)
        self.robot.set_robot_state.assert_called_once()
        self.assertEqual(self.robot.set_robot_state.call_args.kwargs["gripper_value"], 650.)
        self.assertEqual(self.events, [accepted])

    def test_stream_end_accepted(self):
        self.stream(True)

    def test_stream_end_rejected(self):
        self.stream(False)


if __name__ == "__main__":
    unittest.main(verbosity=2)
