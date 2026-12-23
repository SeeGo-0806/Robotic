"""P0-03B independent offline review. Run as a standalone msdk process."""
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03B independent offline review")

from studio.core.safety_guard import SafetyGuard
from studio.drivers import real_robot_worker as worker
from robot_core import alicia_controller as engine
from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter


class Review(unittest.TestCase):
    def setUp(self):
        self.c = c = worker.RealRobotController(SafetyGuard.load())
        self.robot = Mock()
        self.robot.control_mode.value = "POS"
        self.robot.set_robot_state.return_value = True
        c._ensure_fk = Mock()
        c.compute_gravity_torque_7 = Mock(return_value=[0.] * 7)
        c.read_fast_cached_state = Mock(return_value=None)
        c._telemetry.connected = True
        c._telemetry.gripper = 500.
        self.events = []
        arm = AliciaMArmAdapter()
        arm._ctrl = c
        self.grip = AliciaMGripperAdapter(arm)

    def consume(self, cycles=1, after=None):
        # Run production dispatch synchronously. Replace only SDK, sensors and time.
        c = self.c
        ticks = 0
        def poll(**kwargs):
            nonlocal ticks
            ticks += 1
            if ticks == 2 and after:
                after()
            if ticks > cycles:
                c._stop_evt.set()
        c._poll_once = poll
        clock = Mock()
        clock.perf_counter.side_effect = (i * .02 for i in range(10000))
        sdk = SimpleNamespace(create_robot=lambda **kwargs: self.robot)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}), patch.object(engine, "time", clock):
            c._worker_loop("fake", "fake")
        self.robot.disconnect.assert_called_once()

    def test_normal_release(self):
        self.assertTrue(self.c.release_adaptive_grasp(506., self.events.append))
        self.consume(3)
        self.assertEqual(self.events, [True])
        self.robot.set_robot_state.assert_called_once()

    def test_release_sdk_false(self):
        self.robot.set_robot_state.return_value = False
        self.assertTrue(self.c.release_adaptive_grasp(506., self.events.append))
        self.consume(3)
        self.robot.set_robot_state.assert_called_once()
        self.assertEqual(self.events, [False])

    def test_cancel_during_release(self):
        self.assertTrue(self.c.release_adaptive_grasp(900., self.events.append))
        counts = []
        def cancel():
            self.c.cancel_motion()
            counts.append(self.robot.set_robot_state.call_count)
        self.consume(5, cancel)
        self.assertEqual(self.events, [False])
        targets = [call.kwargs["gripper_value"] for call in self.robot.set_robot_state.call_args_list]
        self.assertTrue(counts[0] and targets)
        self.assertFalse(any(g > targets[counts[0]-1] for g in targets[counts[0]:]), targets)

    def test_release_exception_notifies_before_shutdown(self):
        self.robot.set_robot_state.side_effect = RuntimeError("injected")
        self.assertTrue(self.c.release_adaptive_grasp(506., self.events.append))
        before_exit = []
        actual = self.c._cmd_queue.fail_all_pending
        def observe(*args, **kwargs):
            before_exit.extend(self.events)
            return actual(*args, **kwargs)
        with patch.object(self.c._cmd_queue, "fail_all_pending", observe):
            self.consume(4)
        self.assertEqual(before_exit, [False], f"after exit: {self.events}")

    def test_failed_target_not_replayed_by_gripper(self):
        c = self.c
        c._robot = self.robot
        c._telemetry.control_mode = "POS"
        c._latched_target_deg = [0.] * 6
        self.robot.set_robot_state.side_effect = [False, True]
        self.assertFalse(c._execute_firmware_move([10.] * 6, None, 10., wait_done=False))
        c._send_latched_gripper_only(500., 10.)
        if self.robot.set_robot_state.call_count > 1:
            self.assertEqual(self.robot.set_robot_state.call_args.kwargs["target_joints"], [0.] * 6)

    def test_worker_init_failure(self):
        c = self.c
        c._telemetry.connected = False
        accepted = c.send_joint_target(gripper=450., on_done=self.events.append)
        sdk = SimpleNamespace(create_robot=Mock(side_effect=RuntimeError("injected")))
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            c._worker_loop("fake", "fake")
        self.assertTrue(c._cmd_queue.empty(), self.events)
        if accepted:
            self.assertEqual(self.events, [False])

    def test_stop_before_start_consumed(self):
        self.assertTrue(self.c.start_adaptive_grasp(self.events.append))
        self.c.stop_adaptive_grasp()
        fc = self.c._force_ctrl
        with patch.object(fc, "start_grasp", wraps=fc.start_grasp) as start:
            self.consume()
        self.assertEqual(len(self.events), 1)
        start.assert_not_called()

    def test_joint_timeout_is_not_success(self):
        c = self.c
        c._telemetry.angles_deg = [0.] * 6
        c.safety = Mock(wraps=c.safety, soft_min_deg=[-90.] * 6, soft_max_deg=[90.] * 6,
                        real_max_speed=50.)
        c.safety.check_fk_pose_safety.return_value = SimpleNamespace(blocked=False, clamped_joints_deg=None)
        self.assertTrue(c.send_joint_target([10.] * 6, on_done=self.events.append))
        self.consume(300, lambda: None)
        self.robot.set_robot_state.assert_called_once()
        self.assertEqual(self.events, [False])

    def test_last_slot_interleaving(self):
        c = self.c
        for _ in range(c._cmd_queue.maxsize - 1):
            self.assertTrue(c.send_joint_target(gripper=100.))
        original = c.can_accept_command
        def preflight():
            snapshot = original()
            self.assertTrue(c.send_joint_target(gripper=200.))
            return snapshot
        c.can_accept_command = preflight
        result = self.grip.set_position_result(300., wait=False)
        if not result.submitted:
            self.assertEqual(c._cmd_queue.control_qsize(), 0)

    def test_no_retry_after_internal_typeerror(self):
        def submit(g_open, on_done=None):
            self.events.append(g_open)
            raise TypeError("internal error after accepting request")
        self.c.release_adaptive_grasp = submit
        try:
            self.grip.release(650., timeout_s=0.)
        except TypeError:
            pass
        self.assertEqual(self.events, [650.])


if __name__ == "__main__":
    unittest.main(verbosity=2)
