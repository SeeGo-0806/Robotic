"""Codex R06 execution boundary regressions. Only fake SDK + frozen numerical FK."""
import sys
import unittest
from unittest.mock import patch

import numpy as np

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="R06 execution boundary review")

import test_controller_workspace_transition as fixture


class ExecutionBoundary(unittest.TestCase):
    def setUp(self):
        self.fx = fixture.ControllerWorkspaceTransitionTests()
        self.fx.setUp()
        self.addCleanup(self.fx.tearDown)

    def controller(self, mode="MIT"):
        c, _, f = self.fx._make_ctrl(mode=mode)
        self.assertTrue(c.switch_workspace("small", "small", -.42, .54, -.04, .04, .02).ok)
        self.fx._advance_clock(.02)
        return c, f

    def run_path(self, c, target):
        cb = []
        self.assertTrue(c.stream_joint_path([target], on_done=cb.append, workspace_gen=c.workspace_gen))
        cmd = c._cmd_queue.pop_next()
        ok = c._execute_stream_path(cmd.payload["q_path_deg"], None, 30., cmd=cmd)
        c._cmd_queue.complete_command(cmd, ok, succeeded=ok)
        self.assertEqual(cb, [ok])
        return ok

    def test_pos_single_checks_fence_and_stream_never_falls_back(self):
        c, f = self.controller("POS")
        for j1, expected in [(45., False), (1., True)]:
            q = [j1, *fixture.READY_DEG[1:]]
            self.assertEqual(c._execute_firmware_move(q, None, 18., wait_done=False), expected)
            self.assertEqual(len(f.state_frames), int(expected))
        self.assertFalse(self.run_path(c, fixture.READY_DEG))
        self.assertEqual(len(f.state_frames), 1)

    def test_reject_bool_before_conversion(self):
        c, f = self.controller()
        for value in [True, np.bool_(False)]:
            q = [value, *fixture.READY_DEG[1:]]
            self.assertFalse(c.send_joint_target(q))
            self.assertFalse(c.stream_joint_path([q]))
        self.assertEqual(c._cmd_queue.qsize(), 0)
        self.assertFalse(f.state_frames or f.mit_frames)

    def test_no_cached_telemetry_fallback(self):
        c, f = self.controller()
        self.fx._advance_clock(2.)
        f.get_robot_state = lambda *args: None
        self.assertFalse(self.run_path(c, [2., *fixture.READY_DEG[1:]]))
        self.assertFalse(f.state_frames or f.mit_frames)

    def test_stream_loss_stops_at_first_failed_read(self):
        c, f = self.controller()
        misses = []

        def lost(*args, **kw):
            misses.append(len(f.mit_frames))
            return None

        def drop(n, params):
            if n == 1:
                self.fx._advance_clock(2.)
                f.get_robot_state = lost
            return True

        f.on_mit_send = drop
        self.assertFalse(self.run_path(c, [2., *fixture.READY_DEG[1:]]))
        self.assertTrue(misses)
        self.assertGreater(misses[0], 0)
        self.assertEqual(len(f.mit_frames), misses[0])
        self.assertFalse(f.state_frames)

    def test_unsafe_third_sample_never_reaches_driver(self):
        from robot_core.alicia_controller import MultiAxisSCurveTrajectory
        original = MultiAxisSCurveTrajectory.sample
        for bad_j1 in (45., 400.):
            c, f = self.controller()
            ticks = []

            def inject(traj, t):
                ticks.append(t)
                q, v, a = original(traj, t)
                if len(ticks) == 3:
                    q = np.deg2rad([bad_j1, *fixture.READY_DEG[1:]])
                return q, v, a

            with patch.object(MultiAxisSCurveTrajectory, "sample", inject):
                self.assertFalse(self.run_path(c, [2., *fixture.READY_DEG[1:]]))
            self.assertEqual(len(f.mit_frames), 2)
            self.assertFalse(f.state_frames)


if __name__ == "__main__":
    unittest.main(verbosity=2)
