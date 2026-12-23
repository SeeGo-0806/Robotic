"""R06-B2 Studio UI real-mode workspace gating & consistency tests (no Qt / no hardware)."""
from __future__ import annotations

import ast
import json
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np

from shared.env_guard import require_env

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ROOT / "runtime_logs" / "p2044_before"
READY_DEG = [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]
READY_RAD = np.deg2rad(READY_DEG)
VIOLATE_018_RAD = np.array([
    -1.9035886784855647, -2.7025540359727875, -0.21174556480069517,
    2.439147677192987, 1.1624549694853723, -1.4863074170932864,
])


def _extract(source_rel: str, names: tuple[str, ...]) -> str:
    tree = ast.parse((ROOT / "apps" / "studio" / source_rel).read_text(encoding="utf-8"))
    return "\n".join(
        ast.unparse(next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name))
        for name in names
    )


class _FakeMitParams:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _FakeRobot:
    def __init__(self, angles_rad, clock_fn):
        self.angles_rad = list(angles_rad)
        self.clock_fn = clock_fn
        self.control_mode = NS(value="mit")

    def get_robot_state(self, kind="all"):
        return NS(
            angles=list(self.angles_rad),
            velocities=[0.0] * 6,
            torques=[0.0] * 6,
            kps=[150.0] * 7,
            kds=[2.0] * 7,
            temperatures=[30.0] * 7,
            gripper=1000.0,
            timestamp=self.clock_fn(),
        )

    def get_pose(self):
        return {"position": np.array([0.28, 0.0, 0.14]), "euler_xyz": np.zeros(3)}


class StudioWorkspaceRealGateTests(unittest.TestCase):
    def setUp(self):
        require_env("msdk", task_name="R06-B2 Studio real workspace gate")
        self._prev_sdk = sys.modules.get("alicia_m_sdk")
        sys.modules["alicia_m_sdk"] = NS(MitParams=_FakeMitParams)
        import mujoco
        from robot_core.alicia_controller import RealRobotController
        from robot_core.safety_config import finite_number
        from robot_core.safety_guard import SafetyGuard, finite_vector
        from robot_core.trajectory_planner import VALID_MODES, TrajectoryPlanner

        self.clock = {"wall": 100.0, "mono": 10.0}
        model = mujoco.MjModel.from_binary_path(str(FIXTURE / "model.mjb"))
        data = mujoco.MjData(model)
        data.qpos[:] = np.load(FIXTURE / "qpos.npy", allow_pickle=False)
        guard_cfg = json.loads((FIXTURE / "guard.json").read_bytes())
        self.guard = SafetyGuard(guard_cfg, 0.0)
        self.fake = _FakeRobot(READY_RAD, lambda: self.clock["wall"])
        self.ctrl = RealRobotController(
            self.guard,
            scene_factory=lambda: (model, data),
            wall_clock=lambda: self.clock["wall"],
            mono_clock=lambda: self.clock["mono"],
        )
        self.ctrl._ensure_fk()
        self.ctrl._robot = self.fake
        self.ctrl._telemetry.connected = True
        self.ctrl._telemetry.enabled = True
        self.ctrl._telemetry.control_mode = "MIT"
        self.ctrl._telemetry.angles_deg = list(READY_DEG)
        self.ctrl._telemetry.timestamp = self.clock["mono"]
        self.ctrl._latched_target_deg = list(READY_DEG)
        self.planner = TrajectoryPlanner(model, self.guard)

        from unittest.mock import patch
        camera = NS(CameraIntrinsics=object, unproject_roi_to_points_cam_cv=Mock())
        with patch.dict(sys.modules, {"studio.drivers.realsense_d405": camera}):
            from studio.calibration.workspace_manager import WorkspaceManager, WorkspaceZone
        self.manager_class = WorkspaceManager
        self.zone_class = WorkspaceZone
        self.messages = Mock()
        methods = _extract("ui_qt/main_window.py", (
            "_commit_workspace_mutation", "_execute_workspace_op", "_persist_workspace_op",
            "_is_real_connected", "_current_workspace_fault", "_show_status_message",
            "_update_workspace_retry_ui", "_clear_workspace_pending_and_fault",
            "_record_workspace_failure", "_handle_scan_done", "retry_pending_workspace",
            "_real_start", "_dispatch_joint_or_gripper", "_dispatch_cartesian",
            "_apply_active_workspace_to_all", "_on_top_ws_changed", "_on_activate_selected_ws",
        ))
        scope = {
            "WorkspaceManager": WorkspaceManager, "QMessageBox": self.messages,
            "np": np,
            "time": NS(perf_counter=lambda: self.clock["mono"]),
            "finite_number": finite_number,
            "finite_vector": finite_vector,
            "VALID_MODES": VALID_MODES,
        }
        exec(compile("from __future__ import annotations\nclass W:\n" + "\n".join("    " + ln for ln in methods.splitlines()), "mw_b2", "exec"), scope)
        self.win = scope["W"]()
        w = self.win
        w.is_enabled = True
        w.is_real_mode = True
        w._sim_started = False
        w.real_ctrl = self.ctrl
        w.safety = self.guard
        w._real_planner = self.planner
        w._override_safety_banner = Mock()
        w._send_sim_cmd = Mock(return_value=True)
        w._refresh_workspace_ui = Mock()
        w.speed_slider = Mock(); w.speed_slider.value.return_value = 20
        w.adv_dialog = Mock(); w.adv_dialog.read_mit_gains.return_value = ([100.0] * 7, [2.0] * 7)
        w.latest_target_deg = list(READY_DEG)
        w._real_workspace_fault = ""
        w._pending_real_workspace = None
        w._selected_workspace_id = ""
        w._active_workspace_id = ""
        w.ws_mgr = Mock()
        w.ws_mgr.zones = {
            "safe": NS(zone_id="safe", label="Safe", x_min=-0.42, x_max=0.54, y_min=-0.46, y_max=0.46, z_table_m=0.02, z_clearance_m=0.015),
            "bad": NS(zone_id="bad", label="Bad", x_min=2.0, x_max=3.0, y_min=-0.2, y_max=0.2, z_table_m=0.02, z_clearance_m=0.015),
            "high": NS(zone_id="high", label="High", x_min=-0.42, x_max=0.54, y_min=-0.46, y_max=0.46, z_table_m=0.18, z_clearance_m=0.015),
            "below_global": NS(zone_id="below_global", label="BelowGlobal", x_min=-0.42, x_max=0.54, y_min=-0.46, y_max=0.46, z_table_m=-0.10, z_clearance_m=0.015),
        }
        w.ws_mgr.zones = {k: WorkspaceZone(**vars(v)) for k, v in w.ws_mgr.zones.items()}
        w.top_ws_combo = Mock()

    def test_scan_rejection_and_storage_failure_require_explicit_retry(self):
        import tempfile
        w = self.win
        with tempfile.TemporaryDirectory() as tmp:
            w.ws_mgr = self.manager_class(Path(tmp) / "test.yaml")
            old = w.ws_mgr.active_zone_id
            w.ws_mgr.save = Mock()
            bad = self.zone_class("bad", "bad", 2., 3., -.4, .4, .02)
            w._handle_scan_done([bad], "scan")
            self.assertEqual(w.ws_mgr.active_zone_id, old)
            self.assertNotIn("bad", w.ws_mgr.zones)
            self.assertEqual(w._pending_real_workspace.zone_id, "bad")
            self.messages.information.assert_not_called()
            w.ws_mgr.save.assert_not_called()
            safe = self.zone_class("safe", "safe", -.42, .54, -.46, .46, .02)
            w.ws_mgr.save.side_effect = OSError("synthetic storage fault")
            self.clock["wall"] += .05
            w._handle_scan_done([safe], "scan")
            w.ws_mgr.save.assert_called_once()
            self.assertEqual(w.ws_mgr.active_zone_id, old)
            self.assertNotIn("safe", w.ws_mgr.zones)
            self.assertTrue(w._real_workspace_fault)
            self.assertFalse(w._dispatch_joint_or_gripper(READY_DEG))
            self.assertEqual(self.ctrl._cmd_queue.qsize(), 0)
            self.messages.information.assert_not_called()
            w.ws_mgr.save.side_effect = None
            self.clock["wall"] += .05
            self.assertTrue(w.retry_pending_workspace())
            self.assertEqual(w.ws_mgr.active_zone_id, "safe")
            self.assertEqual(w.ws_mgr.save.call_count, 2)
            self.assertFalse(w._real_workspace_fault)
            self.assertIsNone(w._pending_real_workspace)

    def tearDown(self):
        if self._prev_sdk is None:
            sys.modules.pop("alicia_m_sdk", None)
        else:
            sys.modules["alicia_m_sdk"] = self._prev_sdk

    def test_failed_switch_does_not_persist_or_fallback_to_sim(self):
        self.win.top_ws_combo.itemData.return_value = "bad"
        self.win._on_top_ws_changed(0)
        self.win.ws_mgr.set_active.assert_not_called()
        self.assertTrue(self.win.is_real_mode)
        self.assertEqual(self.win._selected_workspace_id, "bad")
        self.assertEqual(self.win._active_workspace_id, "")
        self.assertIsNotNone(self.win._pending_real_workspace)
        self.assertTrue(self.win._real_workspace_fault)
        self.assertEqual(self.guard.x_min, self.guard.global_x_min)
        self.assertFalse(self.win._dispatch_joint_or_gripper(READY_DEG))
        self.assertFalse(self.win._dispatch_cartesian([0.28, 0.0, 0.14], "MoveL", 0.05))
        self.win._send_sim_cmd.assert_not_called()

    def test_pose_violation_commits_stricter_bounds_blocks_motion_then_recovers(self):
        self.fake.angles_rad = list(VIOLATE_018_RAD)
        self.clock["wall"] += 0.02
        self.clock["mono"] += 0.02
        self.win.top_ws_combo.itemData.return_value = "high"
        self.win._on_top_ws_changed(0)
        self.win.ws_mgr.set_active.assert_not_called()
        self.assertEqual(self.guard.table_z_m, 0.18)
        self.assertEqual(self.win._active_workspace_id, "high")
        self.assertEqual(self.ctrl.workspace_state, "FAULT")
        self.assertFalse(self.win._dispatch_joint_or_gripper(READY_DEG))

        # Restore legal pose & explicitly retry safe workspace
        self.fake.angles_rad = list(READY_RAD)
        self.clock["wall"] += 0.02
        self.clock["mono"] += 0.02
        self.win.top_ws_combo.itemData.return_value = "safe"
        self.win._on_top_ws_changed(0)
        self.win.ws_mgr.set_active.assert_called_once_with("safe", save_yaml=True)
        self.assertEqual(self.ctrl.workspace_state, "ACTIVE")
        self.assertEqual(self.win._real_workspace_fault, "")
        self.assertIsNone(self.win._pending_real_workspace)
        self.assertEqual(self.guard.table_z_m, 0.02)  # explicit valid workspace >= global_table_z_m (0.0)
        self.ctrl._telemetry.angles_deg = list(READY_DEG)
        self.ctrl._telemetry.timestamp = self.clock["mono"]
        self.assertTrue(self.win._dispatch_joint_or_gripper(READY_DEG))

        # Switching to a workspace below global_table_z_m must clamp to the global floor (never loosen global safety)
        self.clock["wall"] += 0.02
        self.clock["mono"] += 0.02
        self.win.top_ws_combo.itemData.return_value = "below_global"
        self.win._on_top_ws_changed(0)
        self.assertEqual(self.ctrl.workspace_state, "ACTIVE")
        self.assertEqual(self.guard.table_z_m, self.guard.global_table_z_m)
        self.assertEqual(self.guard.table_z_m, 0.0)

    def test_cross_switch_stale_plan_rejected(self):
        stale_gen = self.ctrl.workspace_gen
        self.clock["wall"] += 0.02
        self.clock["mono"] += 0.02
        sr = self.ctrl.switch_workspace("safe", "Safe", -0.42, 0.54, -0.46, 0.46, 0.02)
        self.assertTrue(sr.ok)
        self.assertFalse(self.ctrl.stream_joint_path([READY_DEG], workspace_gen=stale_gen))
        self.assertEqual(self.ctrl.last_reject_reason, "workspace_gen_mismatch")
        self.assertTrue(self.ctrl.stream_joint_path([READY_DEG], workspace_gen=self.ctrl.workspace_gen))


if __name__ == "__main__":
    unittest.main(verbosity=2)
