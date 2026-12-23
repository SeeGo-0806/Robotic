"""Consumer contract. Passed over stdin to an isolated interpreter by verify_wheel."""
from contextlib import redirect_stdout
import importlib.util
import json
import os
from pathlib import Path
import sys
import sysconfig
import unittest

import yaml

site = Path(sysconfig.get_path("purelib")).resolve()
absent = ("studio", "shared", "PySide6", "alicia_m_sdk", "pyrealsense2", "serial", "tactile_sdk", "synriard", "mujoco")
if not sys.flags.isolated or "PYTHONPATH" in os.environ or sys.prefix == sys.base_prefix:
    raise RuntimeError("Use verify_wheel.py with a clean consumer environment")
if any(importlib.util.find_spec(name) for name in absent) or (site / "robotic_workspace.pth").exists():
    raise RuntimeError("Unexpected workspace or hardware packages")

import robot_core
from robot_core import RobotPlatform, TactileGraspProfileManager

name = "mock_robot_dev.yaml"
external = {"robot_id": "external", "arm": {"adapter": "mock_arm", "params": {"dof": 7}}}


class InstalledWheel(unittest.TestCase):
    def test_planning_boundary(self):
        from robot_core.safety_guard import SafetyGuard
        self.assertFalse(hasattr(SafetyGuard, "save_mit_gains_to_yaml"))
        self.assertIsNone(importlib.util.find_spec("mujoco"))
        self.assertIsNotNone(importlib.util.find_spec("robot_core.trajectory_planner"))
        with self.assertRaisesRegex(ImportError, "optional mujoco"):
            __import__("robot_core.trajectory_planner")

    def test_import_origin(self):
        self.assertEqual(Path(robot_core.__file__).resolve(), site / "robot_core/__init__.py")
        self.assertEqual(robot_core.PROFILES_DIR, site / "robot_core/profiles")
        self.assertEqual(list(robot_core.PROFILES_DIR.glob("*.yaml")), [robot_core.PROFILES_DIR / name])

    def test_mock_task(self):
        with RobotPlatform.from_profile(name) as bot:
            self.assertEqual(bot.robot_id, "mock_dev_robot")
            self.assertTrue(bot.connect(connect_cameras=True, connect_tactile=True)[0])
            self.assertTrue(bot.move_joints_result([0] * 6).succeeded)
            self.assertTrue(bot.move_cartesian_result([0.30, 0.0, 0.20]).succeeded)
            self.assertTrue(bot.set_gripper_position_result(850, wait=True).succeeded)
            bot.tactile.set_synthetic_contact(250)
            self.assertEqual(bot.adaptive_grasp().force_ctrl_state, "HOLDING")
            self.assertEqual(bot.release().force_ctrl_state, "IDLE")
            data = bot.get_state_dict(include_images=True)
            self.assertEqual(data["cameras"]["wrist"]["depth_m"].shape, (480, 640))
            self.assertEqual(data["cameras"]["wrist"]["rgb"].shape, (480, 640, 3))
            self.assertEqual(len(data["tactile"]["left_mn"]), 60)
        self.assertTrue(bot.last_shutdown_result.ok)

    def test_seven_axes(self):
        with RobotPlatform.from_profile(external) as bot:
            self.assertTrue(bot.connect()[0])
            self.assertFalse(bot.move_joints_result([1] * 6).succeeded)
            self.assertTrue(bot.move_joints_result(list(range(7))).succeeded)
            self.assertEqual(bot.arm.get_state().joint_positions_deg, list(range(7)))
            self.assertTrue(bot.safe_park())
            state = bot.arm.get_state()
            self.assertEqual((state.dof, len(state.joint_positions_deg), len(state.joint_positions_rad)), (7, 7, 7))

    def test_external_and_precedence(self):
        local = Path(name)
        local.write_text(yaml.safe_dump(external), encoding="utf-8")
        self.assertEqual(RobotPlatform.from_profile(name).robot_id, "mock_dev_robot")
        for path in ("./" + name, local.resolve()):
            self.assertEqual(RobotPlatform.from_profile(path).robot_id, "external")
        other = Path("custom.yaml")
        other.write_text(yaml.safe_dump(external), encoding="utf-8")
        self.assertEqual(RobotPlatform.from_profile(other).robot_id, "external")

    def test_missing_and_invalid(self):
        for path in ("missing.yaml", "alicia_m_d405_synria.yaml", "missing/" + name):
            with self.assertRaisesRegex(FileNotFoundError, "mock_robot_dev"):
                RobotPlatform.from_profile(path)
        Path("bad.yaml").write_text("[]", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "bad.yaml"):
            RobotPlatform.from_profile("bad.yaml")

    def test_no_implicit_calibration(self):
        manager = TactileGraspProfileManager()
        self.assertIsNone(manager.yaml_path)
        with self.assertRaisesRegex(ValueError, "yaml_path"):
            manager.save()
        explicit = Path("calibration.yaml")
        self.assertEqual(TactileGraspProfileManager(explicit).save(), explicit)

    def test_sweep_without_studio(self):
        from robot_core.sweep_metrics import evaluate_sweep_response
        zeros = [0.] * 8
        m = evaluate_sweep_response(list(range(8)), zeros, zeros, zeros, zeros, [], 1, 60, 2)
        self.assertEqual((m.track_rms_deg, m.vel_ripple_deg_s, m.torque_ripple_nm), (0, 0, 0))

    def test_external_controller(self):
        from types import SimpleNamespace as NS
        from unittest.mock import Mock, patch
        from threading import Event
        from robot_core.safety_guard import SafetyGuard
        guard = SafetyGuard(dict(joints=dict(hard_min_deg=[-60]*6,hard_max_deg=[60]*6,
            soft_min_deg=[-45]*6,soft_max_deg=[45]*6),workspace_fence=dict(x_min_m=-.4,x_max_m=.4,
            y_min_m=-.4,y_max_m=.4,z_max_m=.6,max_reach_m=.55,grasp_center_z_min_m=.015,
            fingertip_z_min_m=.002,wrist_link_z_min_m=.045),
            collision_monitor=dict(table_penetration_warn_m=.001,object_penetration_warn_m=.004,
                                   table_force_warn_n=5,contact_force_warn_n=22),
            real_robot_safety=dict(default_speed=10,max_speed=20,max_single_step_deg=10,interp_step_deg=3,
                mit_kp_default=100,mit_kp_max=150,mit_kd_default=2,mit_kd_min=1,safe_park_joints_deg=[0]*6)),
            table_z_m=.01)
        model = NS(nv=6, joint=lambda n: NS(dofadr=[int(n[-1])-1]))
        data = NS(model=model, joint=Mock(), site=Mock(), body=Mock())
        scene = Mock(return_value=(model, data))
        bot = RobotPlatform.from_profile({
            "arm": {"adapter": "alicia_m", "params": dict(port="FAKE", safety=guard, scene_factory=scene)},
            "gripper": {"adapter": "alicia_m_gripper"}})
        self.assertIs(bot.gripper._arm, bot.arm)
        ctrl = bot.arm.controller
        self.assertIs(ctrl, bot.arm.controller)
        ctrl._ensure_fk()
        ctrl._ensure_fk()
        scene.assert_called_once_with()
        ok, error = ctrl.connect("FAKE")
        self.assertFalse(ok)
        self.assertIn("alicia_m_sdk", error)
        robot = Mock()
        robot.control_mode.value = "POS"
        robot.set_robot_state.return_value = False
        ctrl._poll_once = Mock()
        ctrl.compute_gravity_torque_7 = Mock(return_value=[0.] * 7)
        sdk = NS(create_robot=Mock(return_value=robot))
        with patch.dict(sys.modules, alicia_m_sdk=sdk):
            from robot_core.alicia_controller import RealRobotController
            bad = RealRobotController(guard, scene_factory=lambda: (None, None))
            self.assertFalse(bad.connect("FAKE")[0])
            sdk.create_robot.assert_not_called()
            done, results = Event(), []
            try:
                self.assertTrue(ctrl.connect("FAKE")[0])
                self.assertTrue(ctrl.send_joint_target(gripper=500,
                    on_done=lambda ok: (results.append(ok), done.set())))
                self.assertTrue(done.wait(3))
            finally:
                ctrl.disconnect(park_first=False)
            self.assertEqual(results, [False])
            robot.set_robot_state.assert_called_once()
            sdk.create_robot.assert_called_once()
            robot.disconnect.assert_called_once()

    def test_optional_components(self):
        # Guard above ensures no Studio worker can be instantiated.
        bot = RobotPlatform.from_profile({
            "arm": {"adapter": "alicia_m", "params": {"port": "no-device"}},
        })
        ok, message = bot.arm.connect()
        self.assertFalse(ok)
        self.assertNotIn("Studio", message)
        self.assertIn("scene_factory", message)
        self.assertIn("alicia_m_sdk", message)

    def test_synria_without_sdk(self):
        for module in ("tactile_sdk","serial","synriard","trimesh","matplotlib"):
            self.assertIsNone(importlib.util.find_spec(module))
        from robot_core import synria_tactile
        self.assertEqual(Path(synria_tactile.__file__).resolve(),site/"robot_core/synria_tactile.py")
        bot = RobotPlatform.from_profile({"tactile":{"adapter":"synria_60pt",
                                          "params":{"left_port":"FAKE_A"}}})
        ok, message = bot.tactile.connect(zero_on_connect=False)
        self.assertFalse(ok)
        self.assertIn("tactile_sdk",message)
        self.assertNotIn("Studio",message)
        self.assertFalse(bot.get_tactile_features().valid)

    def test_d405_without_sdk(self):
        from robot_core import realsense_d405
        self.assertEqual(Path(realsense_d405.__file__).resolve(), site/"robot_core/realsense_d405.py")
        self.assertIsNone(importlib.util.find_spec("cv2"))
        bot = RobotPlatform.from_profile({"cameras":{"wrist":{"adapter":"realsense_d405"}}})
        cam = bot.cameras["wrist"]
        ok, message = cam.connect()
        self.assertFalse(ok)
        self.assertIn("pyrealsense2", message)
        self.assertNotIn("Studio", message)
        self.assertFalse(cam.get_frame().connected)

    def test_implicit_arm_port_is_disabled(self):
        bot = RobotPlatform.from_profile({"arm": {"adapter": "alicia_m"}})
        ok, message = bot.arm.connect()
        self.assertFalse(ok)
        self.assertIn("port", message)
        self.assertNotIn("COM9", message)


if __name__ == "__main__":
    with redirect_stdout(sys.stderr):
        if sys.argv[1:] in (["--d405-only"], ["--synria-only"]):
            import runpy
            device = "d405" if sys.argv[1] == "--d405-only" else "synria"
            cases = runpy.run_path(f"test_{device}_boundary.py")["FakeCapture"]
            suite = unittest.TestSuite([InstalledWheel(f"test_{device}_without_sdk")])
            suite.addTests(unittest.defaultTestLoader.loadTestsFromTestCase(cases))
            result = unittest.TextTestRunner(verbosity=2).run(suite)
        else:
            result = unittest.main(exit=False, verbosity=2).result
    if not result.wasSuccessful() or result.skipped:
        raise SystemExit(1)
    print(json.dumps({"import_path": robot_core.__file__, "cwd": os.getcwd(), "sys_path": sys.path,
                      "absent": absent, "passed": result.testsRun, "profiles": str(robot_core.PROFILES_DIR)}))
