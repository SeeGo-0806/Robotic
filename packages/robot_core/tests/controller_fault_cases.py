"""Cases loaded exclusively by controller_baseline.py --group edges."""
import sys

if not (sys.flags.isolated and sys.flags.no_site and sys.dont_write_bytecode
        and getattr(getattr(sys.modules["__main__"], "args", None), "group", None) == "edges"):
    raise RuntimeError("Use the isolated controller_baseline.py runner")

from contextlib import nullcontext
from types import SimpleNamespace as NS
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np
from robot_core import alicia_controller as worker
from studio.tests import test_driver_shutdown_lifecycle as shutdown
from studio.tests.test_driver_queue_lifecycle import TestProductionWorkerLoopRegressions as Production

# Hold helper instances only. Do not collect existing TestCase classes twice.
prod = Production()
del Production


def motion(ctrl):
    queue = ctrl._cmd_queue
    ok, cmd = queue.enqueue_normal("move_target")
    assert ok and queue.pop_next() is cmd
    return cmd


class CancelEdges(unittest.TestCase):
    def test_cancel_after_send_before_terminal_commit(self):
        ctrl, _, _ = prod._make_prod_ctrl()
        for kind in ("move_target", "stream_path", "adaptive_grasp_start", "adaptive_grasp_release"):
            with self.subTest(kind=kind):
                calls = []
                q = ctrl._cmd_queue
                token = object()
                ok, cmd = q.enqueue_normal(kind, on_done=calls.append, cancel_value=token)
                self.assertTrue(ok)
                self.assertIs(q.pop_next(), cmd)
                ctrl.cancel_motion()
                self.assertTrue(q.complete_command(cmd, True, succeeded=True))
                self.assertFalse(q.complete_command(cmd, True))
                self.assertEqual((calls, cmd.state), ([token], "CANCELLED"))

    def test_cancel_during_mit_preparation(self):
        ctrl, robot, _ = prod._make_prod_ctrl()
        robot.control_mode.value = "MIT"
        start = [0., -55., -55., 0., -45., 0.]
        ctrl._telemetry.angles_deg = start.copy()
        result = []

        def interrupt(*a, **kw):
            ctrl.cancel_motion()
            return [0.] * 7

        ctrl.compute_full_feedforward_torque_7 = Mock(side_effect=interrupt)
        self.assertTrue(ctrl.stream_joint_path([[5., *start[1:]]], on_done=result.append))
        with patch.object(worker, "windows_high_res_timer", nullcontext), patch.object(worker, "precise_wait_until"):
            prod._run_prod_loop(ctrl, robot)
        self.assertTrue(ctrl.compute_full_feedforward_torque_7.called)
        self.assertEqual(result, [False])
        robot.send_mit_command.assert_not_called()
        robot.set_robot_state.assert_not_called()
        self.assertEqual(ctrl.get_latched_target_deg(), start)

    def test_cancel_during_gravity_then_next_generation(self):
        ctrl, robot, _ = prod._make_prod_ctrl()
        values = []

        def cancel_and_replace(_):
            ctrl.cancel_motion()
            ctrl.compute_gravity_torque_7.side_effect = None
            ctrl.send_joint_target(gripper=490., on_done=values.append)
            return [0.] * 7

        ctrl.compute_gravity_torque_7.side_effect = cancel_and_replace
        ctrl.send_joint_target(gripper=430., on_done=values.append)
        prod._run_prod_loop(ctrl, robot)
        self.assertEqual(values, [False, True])
        self.assertEqual([c.kwargs["gripper_value"] for c in robot.set_robot_state.call_args_list], [490.])

    def test_stop_force_during_preparation(self):
        ctrl, robot, _ = prod._make_prod_ctrl()
        calls = []

        def stop(_):
            ctrl.stop_adaptive_grasp()
            return [0.] * 7

        ctrl.compute_gravity_torque_7.side_effect = stop
        ctrl.release_adaptive_grasp(900., on_done=calls.append)
        prod._run_prod_loop(ctrl, robot, cycles=6)
        self.assertEqual(calls, [False])
        self.assertTrue(ctrl.compute_gravity_torque_7.called)
        robot.set_robot_state.assert_not_called()

    def test_release_without_owner_cannot_resume_in_cancel_callback(self):
        ctrl, robot, _ = prod._make_prod_ctrl()
        ctrl._robot = robot
        ctrl._telemetry.enabled = True
        ctrl._force_ctrl.start_release(500., g_open=900.)
        ctrl._m7_last_sent_g = 500.
        self.assertIsNone(ctrl._step_adaptive_gripper_once(.1))
        robot.set_robot_state.assert_not_called()

    def test_reentrant_cancel_cannot_ack_inside_sdk(self):
        ctrl, robot, _ = prod._make_prod_ctrl()
        seen, done = [], []

        def send(**kw):
            seen.append(ctrl.cancel_motion())
            return True

        robot.set_robot_state.side_effect = send
        ctrl.send_joint_target(gripper=420., on_done=done.append)
        prod._run_prod_loop(ctrl, robot)
        self.assertEqual(seen, [False])
        self.assertEqual(done, [False])
        robot.set_robot_state.assert_called_once()

    def inflight(self, blocked):
        ctrl, robot, _ = prod._make_prod_ctrl()
        entered, resume, invalidated, finished = (threading.Event() for _ in range(4))
        outcomes, callbacks, errors = [], [], []
        orig = ctrl._cmd_queue.cancel_motion

        def mark(**kw):
            result = orig(**kw)
            invalidated.set()
            return result

        def send(**kw):
            entered.set()
            if not resume.wait(3.):
                errors.append("send timeout")
            return True

        def cancel():
            try:
                outcomes.append(ctrl.cancel_motion())
            finally:
                finished.set()

        ctrl._cmd_queue.cancel_motion = mark
        robot.set_robot_state.side_effect = send
        ctrl.send_joint_target(gripper=420., on_done=callbacks.append)
        task = threading.Thread(target=prod._run_prod_loop, args=(ctrl, robot), daemon=True)
        other = threading.Thread(target=cancel, daemon=True)
        task.start()
        try:
            self.assertTrue(entered.wait(2.))
            other.start()
            self.assertTrue(invalidated.wait(2.))
            if blocked:
                self.assertTrue(finished.wait(2.))
            else:
                self.assertFalse(finished.wait(.025))
        finally:
            resume.set()
            task.join(3.)
            if other.ident is not None:
                other.join(3.)
        self.assertFalse(task.is_alive() or other.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(outcomes, [not blocked])
        if blocked:
            self.assertIn("无法确认", ctrl.get_telemetry().status_msg)
        self.assertEqual(callbacks, [False])
        self.assertEqual(robot.set_robot_state.call_count, 1)

    def test_already_inside_send(self):
        self.inflight(False)

    def test_blocked_send_cannot_ack(self):
        self.inflight(True)


class Clock:
    def __init__(self):
        self.t = 1.

    def time(self):
        return 1700000000. + self.t

    def perf_counter(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds


class ParkEdges(unittest.TestCase):
    def check_park(self, script, want, *, mit=False, reject=False):
        ctrl = shutdown.TestDriverShutdownLifecycle()._make_ctrl()
        goal = list(ctrl.safety.safe_park_joints_deg)
        ctrl._telemetry.angles_deg = goal.copy()
        ctrl._telemetry.gripper = 420.
        ctrl._telemetry.control_mode = "MIT" if mit else "POS"
        robot = shutdown._make_fake_robot(goal)
        ctrl._robot = robot
        cmd = motion(ctrl)
        if mit:
            from studio.tests.test_driver_queue_lifecycle import _attach_device_cache
            _attach_device_cache(ctrl, robot)
            ctrl._telemetry.angles_deg[0] += 5.
            ctrl.compute_full_feedforward_torque_7 = Mock(return_value=[0.] * 7)
            robot.send_mit_command.return_value = not reject
        clock = Clock()
        initial = clock.time()
        reads = []
        sdk = NS(MitParams=lambda **kw: kw)

        def read(key):
            tag = script[min(len(reads), len(script)-1)]
            reads.append(tag)
            clock.sleep(.001)
            if tag == "loss":
                return None
            if tag == "exception":
                raise OSError("fake read")
            state = NS(**vars(robot.get_robot_state.return_value))
            state.timestamp = clock.time()
            if tag == "stale":
                state.timestamp = initial
            if tag == "repeat":
                state.timestamp = initial + .001
            if tag == "old":
                state.timestamp -= .2
            if tag == "future":
                state.timestamp += 5.
            if tag == "unstamped":
                del state.timestamp
            if tag == "nonfinite":
                state.angles = [float("nan")] * 6
            if tag == "short":
                state.angles = state.angles[:-1]
            if tag == "speed":
                state.velocities = [float(np.deg2rad(10))] * 7
            if tag == "unknown_speed":
                state.velocities = None
            if tag == "off":
                state.angles = [v + .25 for v in state.angles]
            if tag == "cancel":
                ctrl.cancel_motion()
            if tag == "late":
                clock.sleep(2.)
                state.timestamp = clock.time()
            return state

        robot.get_robot_state.side_effect = read
        with patch.dict(sys.modules, alicia_m_sdk=sdk), patch.object(worker, "time", clock), \
             patch.object(worker, "windows_high_res_timer", nullcontext), patch.object(worker, "precise_wait_until"):
            self.assertEqual(ctrl._safe_park(cmd=cmd), want)
        self.assertEqual(ctrl._last_park_confirmed, want)
        self.assertFalse(ctrl.get_telemetry().traj_busy)
        if mit:
            self.assertTrue(robot.send_mit_command.called)
        if not reject:
            self.assertTrue(reads)
            self.assertTrue(robot.set_robot_state.called)
            self.assertTrue(all(c.kwargs["gripper_value"] == 420. for c in robot.set_robot_state.call_args_list))
        return reads

    def test_stale_missing_or_unusable(self):
        for tag in ("stale", "repeat", "old", "future", "unstamped", "loss", "exception",
                    "nonfinite", "short", "speed", "unknown_speed", "off"):
            with self.subTest(case=tag):
                self.check_park([tag], False)

    def test_dropout_resets_consecutive_count(self):
        for tag in ("loss", "repeat", "off", "nonfinite"):
            with self.subTest(case=tag):
                self.check_park(["good", "good", tag, "good", "good", "loss"], False)
        reads = self.check_park(["good", "good", "loss", "good", "good", "good"], True)
        self.assertGreaterEqual(len(reads), 6)

    def test_cancel_or_deadline_during_final_read(self):
        for tag in ("cancel", "late"):
            with self.subTest(case=tag):
                self.check_park(["good", "good", tag], False)

    def test_mit_end_is_not_arrival(self):
        self.check_park(["loss"], False, mit=True)
        self.check_park(["repeat"], False, mit=True)
        self.check_park(["good"], True, mit=True)
        self.check_park(["good"], False, mit=True, reject=True)
