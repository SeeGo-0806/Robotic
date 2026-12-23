"""Installed-only R06 probe. Supplied over stdin by the env-guarded verify_wheel."""
import importlib.util
import json
from pathlib import Path
import sys
import sysconfig
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if (__name__ != "__main__" or not sys.flags.isolated or sys.prefix == sys.base_prefix
        or sys.flags.optimize or sys.argv[0] != "-"):
    raise SystemExit("Use verify_wheel.py in msdk")
site = Path(sysconfig.get_path("purelib")).resolve()
absent = ("studio", "shared", "apps", "serial", "alicia_m_sdk", "pyrealsense2",
          "tactile_sdk", "mujoco", "PySide6")
if any(importlib.util.find_spec(name) for name in absent) or (site / "robotic_workspace.pth").exists():
    raise RuntimeError("Unexpected workspace or device dependencies")

import numpy as np
import yaml
from robot_core import alicia_workspace, alicia_scene
from robot_core.adapters.alicia_m import AliciaMArmAdapter
from robot_core.alicia_controller import RealRobotController
from robot_core.safety_guard import SafetyGuard


def synthetic_limits():
    return {
        "workspace_fence": dict(x_min_m=-.4, x_max_m=.4, y_min_m=-.3, y_max_m=.3,
                                max_reach_m=.52, z_max_m=.58, grasp_center_z_min_m=.015,
                                fingertip_z_min_m=.002, wrist_link_z_min_m=.045),
        "joints": dict(hard_min_deg=[-70]*6, hard_max_deg=[70]*6,
                       soft_min_deg=[-55]*6, soft_max_deg=[55]*6),
        "collision_monitor": dict(table_penetration_warn_m=.001, object_penetration_warn_m=.004,
                                  table_force_warn_n=5, contact_force_warn_n=22, block_unsafe_commands=True),
        "real_robot_safety": dict(default_speed=10, max_speed=20, max_single_step_deg=8,
                                  interp_step_deg=3, mit_kp_default=90, mit_kp_max=150,
                                  mit_kd_default=2, mit_kd_min=1, safe_park_joints_deg=[0]*6),
    }


class InstalledTableGuard(unittest.TestCase):
    def setUp(self):
        self.guard = SafetyGuard(synthetic_limits(), table_z_m=.037)
        self.limits = Path("synthetic_limits.yaml")
        self.calib = Path("synthetic_bench.yaml")
        self.limits.write_text(yaml.safe_dump(synthetic_limits()), encoding="utf8")
        self.calib.write_text("workbench: {table_z_offset_m: 0.037}", encoding="utf8")

    def test_file_roundtrip(self):
        for z in (.037, 0., -.0104):
            self.calib.write_text(f"workbench: {{table_z_offset_m: {z}}}", encoding="utf8")
            before = [p.read_bytes() for p in (self.limits, self.calib)]
            cfg, height = alicia_workspace.read_safety(self.limits, self.calib)
            self.assertEqual(height, z)
            g = SafetyGuard(cfg, height)
            self.assertEqual(g.check_cartesian_target([.3, 0, .03]).blocked, z == .037)
            low = g.check_cartesian_target([.3, 0, z + .0148])
            self.assertTrue(low.blocked)
            self.assertEqual(low.alerts[0].code, "TABLE_Z_FLOOR")
            self.assertFalse(g.check_cartesian_target([.3, 0, z + .015]).blocked)
            self.assertEqual(before, [p.read_bytes() for p in (self.limits, self.calib)])

    def test_bad_calibration(self):
        with self.assertRaisesRegex(ValueError, "missing.yaml.*table_z_offset_m"):
            alicia_workspace.read_safety(self.limits, Path("missing.yaml"))
        for text in ("", "[]", "workbench: [", "workbench: {}", "workbench: false",
                     "workbench: {table_z_offset_m: 0, table_z_offset_m: 1}",
                     *(f"workbench: {{table_z_offset_m: {v}}}" for v in
                       ("null", "false", "'0'", ".nan", ".inf", "-.inf", "1.0e+999"))):
            with self.subTest(text=text):
                self.calib.write_text(text, encoding="utf8")
                with self.assertRaisesRegex(ValueError, "synthetic_bench.yaml.*table_z_offset_m"):
                    alicia_workspace.read_safety(self.limits, self.calib)
                with self.assertRaisesRegex(ValueError, "table_z_offset_m"):
                    alicia_scene.load_sim2real_calibration(self.calib)

    def test_limits(self):
        for value in ({}, [], None):
            self.limits.write_text(yaml.safe_dump(value), encoding="utf8")
            with self.assertRaisesRegex(ValueError, "synthetic_limits.yaml.*workspace_fence"):
                alicia_workspace.read_safety(self.limits, self.calib)
        for bad in (None, False, np.nan, np.inf, -np.inf, -.01):
            cfg = synthetic_limits()
            cfg["workspace_fence"]["grasp_center_z_min_m"] = bad
            self.limits.write_text(yaml.safe_dump(cfg), encoding="utf8")
            with self.assertRaisesRegex(ValueError, "workspace_fence.grasp_center_z_min_m"):
                alicia_workspace.read_safety(self.limits, self.calib)
        cfg = synthetic_limits()
        cfg["collision_monitor"]["block_unsafe_commands"] = False
        self.limits.write_text(yaml.safe_dump(cfg), encoding="utf8")
        with self.assertRaisesRegex(ValueError, "block_unsafe_commands"):
            alicia_workspace.read_safety(self.limits, self.calib)

    def test_explicit_height(self):
        with self.assertRaises(TypeError):
            SafetyGuard(synthetic_limits())
        for bad in (None, True, np.nan, np.inf, -np.inf):
            with self.assertRaises(ValueError):
                SafetyGuard(synthetic_limits(), bad)

    def test_workspace_floor_and_reset(self):
        g = self.guard
        args = ("tray", "test", .1, .4, -.2, .2)
        g.apply_workspace_bounds(*args, -.2, .001)
        self.assertEqual((g.table_z_m, g.grasp_z_min), (.037, .015))
        g.apply_workspace_bounds(*args, .08, .02)
        self.assertTrue(g.check_cartesian_target([.3, 0, .09]).blocked)
        for pair in ((np.nan, .02), (.09, np.inf)):
            with self.assertRaises(ValueError):
                g.apply_workspace_bounds(*args, *pair)
            self.assertEqual((g.table_z_m, g.grasp_z_min), (.08, .02))
        g.reset_to_global_fence()
        self.assertEqual((g.table_z_m, g.grasp_z_min), (.037, .015))

    def test_invalid_runtime_data(self):
        for bad in (np.nan, np.inf, -np.inf):
            for axis in range(3):
                xyz = [.3, 0, .09]
                xyz[axis] = bad
                report = self.guard.check_cartesian_target(xyz)
                self.assertTrue(report.invalid_input and report.blocked)
            with patch.object(self.guard, "table_z_m", bad):
                report, path, *_ = self.guard.sanitize_real_command([0]*6, [1]*6, 10, 90, 2)
                self.assertTrue(report.invalid_input and report.blocked)
                self.assertEqual(path, [])

    def test_no_implicit_workspace_or_sdk(self):
        sdk = Mock()
        sdk.create_robot.side_effect = AssertionError("forbidden")
        arm = AliciaMArmAdapter(port="FAKE")
        with patch.dict(sys.modules, alicia_m_sdk=sdk):
            ok, message = arm.connect()
            self.assertFalse(ok)
            self.assertIn("explicit safety", message)
            self.assertIsNone(arm._ctrl)
            self.calib.write_text("workbench: {table_z_offset_m: .nan}", encoding="utf8")
            ctrl = RealRobotController(self.guard,
                scene_factory=lambda: alicia_scene.load_sim2real_calibration(self.calib))
            ctrl._worker_loop("FAKE", "auto")
            self.assertFalse(ctrl.is_connected)
            self.assertIn("table_z_offset_m", ctrl._connect_err)
        self.assertEqual(sdk.mock_calls, [])

    def test_fk_and_planner_fail_closed(self):
        # Only a no-op forward step. No real MuJoCo runtime in this environment.
        with patch.dict(sys.modules, mujoco=SimpleNamespace(mj_forward=Mock())):
            from robot_core.trajectory_planner import TrajectoryPlanner
            data = Mock()
            data.joint.return_value.qpos = [0.]
            planner = object.__new__(TrajectoryPlanner)
            planner.model, planner.fk_data, planner.safety = Mock(), data, self.guard
            start = Mock()
            start.site.return_value.xpos = start.body.return_value.xpos = [0., 0., .2]
            planner._current_grasp_pose_and_clearance = Mock(
                return_value=(np.zeros(3), np.ones(3), self.guard.check_table_clearance(start)))
            for broken in ("right_tip_site", "link6"):
                def pose(name):
                    return SimpleNamespace(xpos=np.array([0, 0, np.nan if name == broken else .037]))
                data.site.side_effect = data.body.side_effect = pose
                report = self.guard.check_fk_pose_safety(planner.model, data, np.zeros(6))
                self.assertTrue(report.invalid_input and report.blocked)
                self.assertIn(broken, report.summary_text)
                for enabled in (True, False):
                    plan = planner.plan_joint_sync([0]*6, [.1]*6, safety_block_enabled=enabled)
                    self.assertFalse(plan.ok)
                    self.assertIn(broken, plan.reason)
                    self.assertEqual(plan.q_path_rad, [])
                    self.assertFalse(planner.plan_cartesian(
                        [0]*6, [.3, 0, np.nan], safety_block_enabled=enabled).ok)


def check_origins():
    modules = {}
    for name, module in tuple(sys.modules.items()):
        if name == "robot_core" or name.startswith("robot_core."):
            path = Path(module.__file__).resolve()
            if not path.is_relative_to(site / "robot_core"):
                raise RuntimeError(str(path))
            modules[name] = str(path)
    return modules


result = unittest.main(exit=False, verbosity=2).result
if not result.wasSuccessful() or result.skipped or not result.testsRun:
    raise SystemExit(1)
print(json.dumps({"passed": result.testsRun, "origins": check_origins()}))
