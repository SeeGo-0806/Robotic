"""Handoff 018: production worker with simulated feedback and a memory-only SDK."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import p0_03b_review_probe as base

if __name__ == "__main__":
    base.require_env("msdk", task_name="P0-03B handoff review")


class Handoff(unittest.TestCase):
    setUp = base.Review.setUp
    consume = base.Review.consume

    def targets(self):
        return [call.kwargs["gripper_value"] for call in self.robot.set_robot_state.call_args_list]

    def takeover(self, combined):
        c = self.c
        q = [0., -55., -55., 0., -45., 0.]
        c._telemetry.angles_deg = q.copy()
        safety = c.safety
        c.safety = Mock(wraps=safety, soft_min_deg=safety.soft_min_deg,
                        soft_max_deg=safety.soft_max_deg, real_max_speed=safety.real_max_speed)
        c.safety.check_fk_pose_safety.return_value = SimpleNamespace(blocked=False, clamped_joints_deg=None)
        old, new = [], []
        self.assertTrue(c.release_adaptive_grasp(900., old.append))
        self.assertTrue(c.send_joint_target(joints_deg=q if combined else None,
                                            gripper=400., on_done=new.append))
        self.consume(15)
        self.assertEqual((self.targets(), old, new), ([400.], [False], [True]))

    def test_manual_only(self):
        self.takeover(False)

    def test_manual_with_joint_target(self):
        self.takeover(True)

    def run_release(self, cancel):
        c = self.c
        entered, resume = threading.Event(), threading.Event()
        checkpoints = []
        def read():
            if not entered.is_set():
                entered.set()
                if not resume.wait(3):
                    raise TimeoutError("missing peer")
            return None
        def peer():
            if entered.wait(3):
                if cancel:
                    c.cancel_motion()
                checkpoints.append(self.targets())
            resume.set()
        c.read_fast_cached_state.side_effect = read
        self.assertTrue(c.release_adaptive_grasp(506., self.events.append))
        t = threading.Thread(target=peer, daemon=True)
        t.start()
        try:
            self.consume(4)
        finally:
            resume.set()
            t.join(4)
        self.assertFalse(t.is_alive())
        self.assertEqual(checkpoints, [[]])
        self.assertEqual((self.targets(), self.events), ([], [False]) if cancel else ([506.], [True]))

    def test_release_read_control(self):
        self.run_release(False)

    def test_cancel_during_release_read(self):
        self.run_release(True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
