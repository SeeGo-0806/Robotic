"""Studio dispatch contracts without importing Qt, simulator workers or SDKs."""
from __future__ import annotations

import ast
from pathlib import Path
import queue
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from shared.env_guard import require_env
from robot_core.safety_config import finite_number
from robot_core.safety_guard import finite_vector
from robot_core.trajectory_planner import VALID_MODES


def functions(source, names):
    tree = ast.parse((Path(__file__).resolve().parents[1] / source).read_text("utf-8"))
    return "\n".join(ast.unparse(next(node for node in ast.walk(tree)
                                      if isinstance(node, ast.FunctionDef) and node.name == name))
                     for name in names)


class DispatchTests(unittest.TestCase):
    def setUp(self):
        methods = functions("ui_qt/main_window.py", (
            "_real_start", "_dispatch_joint_or_gripper", "_dispatch_cartesian", "_send_sim_cmd",
            "_jog_joint", "_jog_gripper", "_on_lesson_jog_joint_delta"))
        scope = dict(globals(), time=SimpleNamespace(perf_counter=lambda: 10.))
        self.clock = scope["time"]
        exec(compile(methods, "Studio UI methods", "exec"), scope)
        self.window = type("FakeWindow", (), {k: v for k, v in scope.items()
                                               if k.startswith("_") and not k.startswith("__")})()
        w = self.window
        w.is_enabled = w.is_real_mode = True
        w.real_ctrl = Mock(is_connected=True)
        w.real_ctrl.get_telemetry.return_value = SimpleNamespace(
            connected=True, timestamp=10., angles_deg=[0.]*6)
        w._real_planner = Mock()
        w.safety = Mock(real_max_speed=30)
        w.safety.check_cartesian_target.return_value.blocked = False
        w._override_safety_banner = Mock()
        w.speed_slider = Mock()
        w.speed_slider.value.return_value = 10
        w.adv_dialog = Mock()
        w.adv_dialog.read_mit_gains.return_value = (1, 2)
        w.latest_target_deg = [0]*6
        self.plan = SimpleNamespace(ok=True, reason="", q_path_rad=[np.zeros(6), np.ones(6)*.1])
        w._real_planner.plan_joint_sync.return_value = self.plan
        w._real_planner.plan_cartesian.return_value = self.plan

    def test_cartesian_bad_shapes_never_queued(self):
        w = self.window
        w.is_real_mode = w._closing = False
        w.cmd_q = queue.Queue()
        for xyz in ([.28,0,.14,np.nan], {0:.28,1:0,2:.14}, [.28,0], [0,0,False]):
            self.assertFalse(w._dispatch_cartesian(xyz, "MoveL", .05))
        w.safety.check_cartesian_target.return_value.blocked = True
        self.assertFalse(w._dispatch_cartesian([.28,0,-.05], "MoveL", .05))
        self.assertTrue(w.cmd_q.empty())
        w.safety.check_cartesian_target.return_value.blocked = False
        xyz = [.28,0,.14]
        self.assertTrue(w._dispatch_cartesian(xyz, "MoveL", .05))
        xyz[2] = -.05
        self.assertEqual(w.cmd_q.get_nowait()["xyz"], [.28,0,.14])

    def test_expired_cartesian_feedback_has_banner(self):
        self.clock.perf_counter = Mock(side_effect=[10.,10.12])
        w = self.window
        self.assertFalse(w._dispatch_cartesian([.28,0,.14], "MoveL", .05))
        self.assertIn("过期", w._override_safety_banner.call_args.args[1])
        w.real_ctrl.stream_joint_path.assert_not_called()

    def test_jog_feedback_only_on_acceptance(self):
        w = self.window
        w.safety.soft_min_deg, w.safety.soft_max_deg = [-45]*6, [45]*6
        w.real_ctrl.get_latched_target_deg.return_value = [0.]*6
        w.jog_mode_cb, w.statusBar, w.latest_gripper = Mock(), Mock(), 500
        for accepted in (False, True):
            w.real_ctrl.send_joint_target.return_value = accepted
            w._jog_joint(0,1)
            w._jog_gripper(80)
            w._on_lesson_jog_joint_delta(0,1)
            self.assertEqual(w.statusBar().showMessage.call_count, 3 if accepted else 0)

    def test_workspace_retry_before_motion(self):
        w = self.window
        w._closing = False
        w.cmd_q = queue.Queue(1)
        w.cmd_q.put_nowait({"type":"estop"})
        change = {"type":"set_active_workspace", "z_table_m":.18}
        self.assertFalse(w._send_sim_cmd(change))
        self.assertEqual(w.cmd_q.get_nowait()["type"], "estop")
        self.assertFalse(w._send_sim_cmd({"type":"set_state"}))
        self.assertTrue(w._send_sim_cmd(w._pending_sim_workspace))
        self.assertFalse(w._send_sim_cmd({"type":"set_speed"}))
        self.assertEqual(w.cmd_q.get_nowait(), change)
        self.assertTrue(w._send_sim_cmd({"type":"set_state"}))

    def test_estop_cannot_restore_obsolete_workspace(self):
        w = self.window
        w._closing = False
        w.cmd_q = queue.Queue(2)
        for height in (.01, .18):
            self.assertTrue(w._send_sim_cmd({"type":"set_active_workspace", "z_table_m":height}))
        self.assertTrue(w._send_sim_cmd({"type":"estop"}))
        self.assertEqual(w._pending_sim_workspace["z_table_m"], .18)
        self.assertEqual(w.cmd_q.get_nowait()["z_table_m"], .18)
        self.assertEqual(w.cmd_q.get_nowait()["type"], "estop")

    def test_queue_feedback_and_cache(self):
        w = self.window
        for mode in VALID_MODES:
            for channel in (w.real_ctrl.send_joint_target, w.real_ctrl.stream_joint_path):
                channel.return_value = False
            self.assertFalse(w._dispatch_cartesian([.21, 0, .1], mode, .05))
        for sync in (False, True):
            self.assertFalse(w._dispatch_joint_or_gripper([1]*6, sync_plan=sync))
        self.assertFalse(w._dispatch_joint_or_gripper(gripper=500))
        self.assertEqual(w.latest_target_deg, [0]*6)
        w.real_ctrl.send_joint_target.return_value = True
        self.assertTrue(w._dispatch_joint_or_gripper([1]*6, sync_plan=True))
        np.testing.assert_allclose(w.latest_target_deg, np.rad2deg(self.plan.q_path_rad[-1]))

    def test_reject_before_dispatch(self):
        w = self.window
        for stamp in (0., 9., 11., np.nan):
            w.real_ctrl.get_telemetry.return_value.timestamp = stamp
            self.assertFalse(w._dispatch_joint_or_gripper([1]*6))
        w._real_planner.plan_joint_sync.assert_not_called()
        w.real_ctrl.get_telemetry.return_value.timestamp = 10.
        self.plan.ok = False
        self.assertFalse(w._dispatch_joint_or_gripper([1]*6, 900, True))
        self.assertFalse(w._dispatch_cartesian([.21, 0, .1], "MoveL", .05))
        w.real_ctrl.send_joint_target.assert_not_called()
        w.real_ctrl.stream_joint_path.assert_not_called()
        self.assertEqual(w.latest_target_deg, [0]*6)

    def test_sim_queue_and_worker_commit(self):
        w = self.window
        w.is_real_mode = w._closing = False
        w.cmd_q = queue.Queue(1)
        self.assertTrue(w._dispatch_joint_or_gripper([1]*6, 900))
        self.assertFalse(w._dispatch_joint_or_gripper([2]*6, 500))
        cmd = w.cmd_q.get_nowait()
        self.assertEqual(cmd["gripper"], 900)
        self.assertEqual(w.latest_target_deg, [0]*6)
        import textwrap
        src = functions("sim/sim_workers.py", ["_apply_state"])
        accept = Mock(return_value=False)
        force = Mock()
        scope = dict(globals(), _execute_planned_joint_sync=accept,
                     _accept_direct_joint_target=accept, force_ctrl=force)
        exec("def factory():\n    panel_owns_pose, target_gripper = False, 123\n"
             + textwrap.indent(src, "    ")
             + "\n    return _apply_state, lambda: (panel_owns_pose, target_gripper)", scope)
        apply, state = scope["factory"]()
        for sync in (True, False):
            self.assertFalse(apply(dict(cmd, sync_plan=sync)))
            self.assertEqual(state(), (False, 123))
            force.stop.assert_not_called()
        accept.return_value = True
        self.assertTrue(apply(cmd))
        self.assertEqual(state(), (True, 900))
        force.stop.assert_called_once_with()


if __name__ == "__main__":
    require_env("msdk", task_name="Studio offline motion dispatch")
    unittest.main(verbosity=2)
