"""R06. Synthetic YAML, fake controller, no hardware or configuration writes."""
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

from shared.env_guard import require_env
from robot_core import alicia_workspace as workspace
from robot_core.adapters.alicia_m import AliciaMArmAdapter
from robot_core.alicia_scene import load_sim2real_calibration
from robot_core.safety_guard import SafetyGuard
from robot_core.trajectory_planner import TrajectoryPlanner
from studio.core.safety_guard import SafetyGuard as StudioGuard


def limits():
    return dict(
        joints=dict(hard_min_deg=[-60]*6, hard_max_deg=[60]*6,
                    soft_min_deg=[-45]*6, soft_max_deg=[45]*6),
        workspace_fence=dict(x_min_m=-.4, x_max_m=.4, y_min_m=-.4, y_max_m=.4,
                             z_max_m=.6, max_reach_m=.55, grasp_center_z_min_m=.015,
                             fingertip_z_min_m=.002, wrist_link_z_min_m=.045),
        collision_monitor=dict(table_penetration_warn_m=.001, object_penetration_warn_m=.004,
                               table_force_warn_n=5, contact_force_warn_n=22, block_unsafe_commands=True),
        real_robot_safety=dict(default_speed=10, max_speed=20, max_single_step_deg=10,
                               interp_step_deg=3, mit_kp_default=100, mit_kp_max=150,
                               mit_kd_default=2, mit_kd_min=1, safe_park_joints_deg=[0]*6))


BENCH = "workbench: {table_z_offset_m: 0.037}"
BAD = (np.nan, np.inf, -np.inf)
ROOT = Path("synthetic")
LIMITS = ROOT / "configs/safety_limits.yaml"
CALIB = ROOT / "calibration/workbench_sim2real.yaml"


def files(safety, bench):
    def read(path, **kwargs):
        value = {LIMITS: safety, CALIB: bench}[path]
        if isinstance(value, Exception):
            raise value
        return value
    return patch.object(Path, "read_text", read)


class TableGuard(unittest.TestCase):
    def setUp(self):
        self.guard = SafetyGuard(limits(), .037)

    def reject(self, safety, bench, path, field):
        sdk = Mock()
        with (patch.object(workspace, "hardware_dir", return_value=ROOT),
              patch("robot_core.alicia_controller.RealRobotController") as controller,
              patch("robot_core.alicia_dynamics.DynamicsProfileManager") as dynamics,
              patch.dict(sys.modules, alicia_m_sdk=sdk), files(safety, bench)):
            controller.return_value.connect.side_effect = sdk.create_robot
            arm = AliciaMArmAdapter(port="FAKE")
            ok, reason = arm.connect()
            self.assertFalse(ok)
            self.assertIn(str(path), reason)
            self.assertIn(field, reason)
            with self.assertRaises(ValueError) as caught:
                StudioGuard.load(LIMITS, CALIB)
            self.assertEqual(str(caught.exception), reason)
            if path == CALIB:
                with self.assertRaisesRegex(ValueError, "table_z_offset_m"):
                    load_sim2real_calibration(CALIB)
            self.assertIsNone(arm._ctrl)
            dynamics.assert_not_called()
            controller.assert_not_called()
            controller.return_value.connect.assert_not_called()
            controller.return_value.send_joint_target.assert_not_called()
            sdk.create_robot.assert_not_called()
            self.assertEqual([], sdk.mock_calls)

    def test_bad_workbench(self):
        for text in (FileNotFoundError(), PermissionError(), "", "null", "[]", "{}", "workbench: [",
                     "workbench: false", "workbench: {}", BENCH + "\n" + BENCH,
                     "workbench: {table_z_offset_m: 0, table_z_offset_m: 1}"):
            with self.subTest(text=text):
                self.reject(json.dumps(limits()), text, CALIB, "workbench.table_z_offset_m")

    def test_corruption_before_first_fk_stops_worker_before_sdk(self):
        from robot_core.alicia_controller import RealRobotController
        sdk = Mock()
        sdk.create_robot.side_effect = AssertionError("unexpected device creation")
        ctrl = RealRobotController(self.guard, scene_factory=workspace.build_workbench_model)
        with (patch.object(workspace, "hardware_dir", return_value=ROOT),
              patch.dict(sys.modules, alicia_m_sdk=sdk), files("", "workbench: [")):
            ctrl._worker_loop("FAKE", "auto")
        self.assertTrue(ctrl._connect_done_evt.is_set())
        self.assertFalse(ctrl.is_connected)
        self.assertIn("workbench.table_z_offset_m", ctrl._connect_err)
        self.assertIn(str(CALIB), ctrl._connect_err)
        self.assertEqual([], sdk.mock_calls)

    def test_bad_offset(self):
        for token in ("null", "true", "'0.037'", "[]", "{}", ".nan", ".inf", "-.inf", "1.0e+999", "9"*400):
            with self.subTest(token=token):
                self.reject(json.dumps(limits()), BENCH.replace("0.037", token), CALIB, "table_z_offset_m")

    def test_bad_limits(self):
        for text in (FileNotFoundError(), PermissionError(), "[", "[]", "", "false", "{}",
                     "workspace_fence: []"):
            with self.subTest(text=text):
                self.reject(text, BENCH, LIMITS, "workspace_fence")
        for section, keys in limits().items():
            for key in keys:
                with self.subTest(key=key):
                    cfg = limits()
                    del cfg[section][key]
                    self.reject(json.dumps(cfg), BENCH, LIMITS, section + "." + key)

    def test_fence_numbers(self):
        for key in limits()["workspace_fence"]:
            for bad in (*BAD, None, False, "1"):
                with self.subTest(key=key, bad=bad):
                    cfg = limits()
                    cfg["workspace_fence"][key] = bad
                    self.reject(json.dumps(cfg), BENCH, LIMITS, key)
        for v in (-.1, 0, .61):
            cfg = limits()
            cfg["workspace_fence"]["grasp_center_z_min_m"] = v
            self.reject(json.dumps(cfg), BENCH, LIMITS, "grasp_center_z_min_m")
        cfg = limits()
        cfg["collision_monitor"]["block_unsafe_commands"] = False
        self.reject(json.dumps(cfg), BENCH, LIMITS, "block_unsafe_commands")

    def test_valid_offsets_and_threshold(self):
        for height in (.037, 0, -.0104):
            with files(json.dumps(limits()), BENCH.replace("0.037", str(height))):
                g = StudioGuard.load(LIMITS, CALIB)
                self.assertEqual(height, g.table_z_m)
                self.assertEqual(height, load_sim2real_calibration(CALIB)["workbench"]["table_z_offset_m"])
                floor = height + .015
                for delta, blocked in ((-.00011, True), (-.0001, False), (0, False), (.03, False)):
                    rep = g.check_cartesian_target([.30, 0, floor + delta])
                    self.assertEqual(rep.blocked, blocked)
                    self.assertEqual([a.code for a in rep.alerts], ["TABLE_Z_FLOOR"] if blocked else [])
        self.assertTrue(self.guard.check_cartesian_target([.30, 0, .03]).blocked)

    def test_live_guard_nonfinite(self):
        with self.assertRaises(TypeError):
            SafetyGuard(limits())
        for bad in BAD:
            with self.assertRaises(ValueError):
                SafetyGuard(limits(), bad)
            for i in range(3):
                xyz = [.30, 0, .08]
                xyz[i] = bad
                self.assertTrue(self.guard.check_cartesian_target(xyz).invalid_input)
            for attr in ("table_z_m", "grasp_z_min", "tip_z_min", "wrist_z_min", "z_max"):
                with patch.object(self.guard, attr, bad):
                    rep = self.guard.check_cartesian_target([.30, 0, .08])
                    self.assertTrue(rep.invalid_input and rep.blocked)
                    rep, path, *_ = self.guard.sanitize_real_command([0]*6, [1]*6, 10, 100, 2)
                    self.assertTrue(rep.invalid_input and not path)

    def test_workspace_switch(self):
        g = self.guard
        def apply(z, clearance):
            g.apply_workspace_bounds("tray", "tray", .1, .4, -.2, .2, z, clearance)
        apply(-.05, .001)
        self.assertEqual((g.table_z_m, g.grasp_z_min), (.037, .015))
        apply(.06, .025)
        self.assertTrue(g.check_cartesian_target([.3, 0, .08]).blocked)
        for bad in BAD:
            for pair in ((bad, .02), (.04, bad)):
                with self.assertRaises(ValueError):
                    apply(*pair)
                self.assertEqual((g.table_z_m, g.grasp_z_min), (.06, .025))
        g.reset_to_global_fence()
        self.assertEqual((g.table_z_m, g.grasp_z_min), (.037, .015))

    def test_fk_and_runtime(self):
        data = Mock()
        data.joint.return_value.qpos = [0.]
        with patch("mujoco.mj_forward"):
            for bad in BAD:
                for where in ("right_tip_site", "link6"):
                    def pose(name):
                        return Mock(xpos=[0, 0, bad if name == where else .2])
                    data.site.side_effect = data.body.side_effect = pose
                    rep, path, *_ = self.guard.sanitize_real_command(
                        [0]*6, [1]*6, 10, 100, 2, Mock(), data)
                    self.assertTrue(rep.invalid_input and rep.blocked)
                    self.assertEqual(path, [])
                    if where == "right_tip_site":
                        self.assertTrue(self.guard.inspect_mujoco_runtime(Mock(), data).blocked)

    def test_first_collision_does_not_hide_invalid_second_reading(self):
        data = Mock()
        data.joint.return_value.qpos = [0.]
        with patch("mujoco.mj_forward"):
            for broken in ("right_tip_site", "link6"):
                def pose(name):
                    return Mock(xpos=[0, 0, np.nan if name == broken else .037])
                data.site.side_effect = data.body.side_effect = pose
                rep = self.guard.check_fk_pose_safety(Mock(), data, np.zeros(6))
                self.assertTrue(rep.blocked and rep.invalid_input)
                self.assertIn(broken, rep.summary_text)

    def test_no_invalid_escape(self):
        planner = object.__new__(TrajectoryPlanner)
        planner.safety = self.guard
        planner.model = planner.fk_data = Mock()
        start = Mock()
        start.site.return_value.xpos = start.body.return_value.xpos = [0., 0., .2]
        planner._current_grasp_pose_and_clearance = Mock(
            return_value=(np.zeros(3), np.ones(3), self.guard.check_table_clearance(start)))
        for flag in (True, False):
            self.assertFalse(planner.plan_cartesian([0]*6, [.3, 0, np.nan], safety_block_enabled=flag).ok)
            with patch.object(self.guard, "tip_z_min", np.nan):
                result = planner.plan_joint_sync([0]*6, [.1]*6, safety_block_enabled=flag)
                self.assertFalse(result.ok)
                self.assertEqual(result.q_path_rad, [])


if __name__ == "__main__":
    require_env("msdk", task_name="R06 table guard offline")
    unittest.main(verbosity=2)
