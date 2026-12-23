"""P0-02 integration checks. No UI, camera, robot or training required."""
from __future__ import annotations

import queue
import sys
import tempfile
import time
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "projects/grasp/01_data_collection/scripts"))
from shared.env_guard import require_env, prepare_runtime_logs_dir

require_env("msdk", task_name="P0-02 Mock 项目准入回归")
prepare_runtime_logs_dir()
import collect_tactile_grasp_bench as bench
import interactive_hover_console as v6
from robot_core import RobotPlatform
from robot_core.requirements import validate_camera_frame, validate_tactile_frame


class ProjectAdmission(unittest.TestCase):
    def setUp(self):
        self.bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        self.preview = v6.vision_requirements("wrist", dry_run=False, tactile_enabled=True)
        self.pick = v6.vision_requirements("wrist", dry_run=False, tactile_enabled=True, force=True)

    def test_calibration_binding(self):
        cfg = v6.build_robot_profile_dict("alicia_m_d405_synria.yaml", {})
        ctx = v6.load_calibration_context()
        self.assertEqual(v6.calibrated_camera(cfg, {}, ctx, mock=False), "wrist_d405")
        for change in ({"calibrated": False}, {"mount_link": "base"},
                       {"camera_name": "other"}, {"T_link6_cam_cv": np.full((4, 4), np.nan)},
                       {"T_link6_cam_cv": np.diag([-1, 1, 1, 1])}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                v6.calibrated_camera(cfg, {}, dict(ctx, **change), mock=False)
        with self.assertRaises(ValueError):
            v6.calibrated_camera(cfg, {"name": "overhead"}, ctx, mock=False)

    def test_optional_touch_and_force(self):
        self.bot.tactile = None
        result = self.bot.connect_with_requirements(self.preview)
        self.assertTrue(result.ok)
        self.assertEqual(result.degraded_optional, ("tactile",))
        self.assertEqual(self.bot.check_readiness(self.pick).failed_required, ("tactile",))

    def test_clock_depth_and_frame_identity(self):
        self.assertTrue(self.bot.connect_with_requirements(self.pick).ok)
        frame = self.bot.cameras["wrist"].get_frame()
        touch = self.bot.tactile.get_frame()
        cam = self.preview.cameras[0]
        for ts in (float("nan"), float("inf"), 9, 11):
            frame.timestamp = touch.timestamp = ts
            self.assertFalse(validate_camera_frame(frame, cam, now=10)[0])
            self.assertFalse(validate_tactile_frame(touch, bench.BENCH_TOUCH, now=10)[0])
        frame.timestamp = 10
        frame.name = "other"
        self.assertFalse(validate_camera_frame(frame, cam, now=10)[0])
        frame.name = "wrist"
        frame.depth_m[:] = 0
        self.assertFalse(validate_camera_frame(frame, cam, now=10)[0])

    def test_no_cached_target_on_timeout(self):
        hub = v6.VisionGraspHub(None, None, None, {}, {}, None)
        hub._latest_ranked = [{"stale": True}]
        hub._latest_depth_m = np.ones((4, 4))
        hub._last_cam_ts = time.perf_counter() - 2
        self.assertEqual(hub.wait_fresh_ranked(timeout_s=0), [])
        self.assertEqual(hub.get_latest_depth_and_intr(), (None, None))

    def test_bench_loss_blocks_sample_and_send(self):
        self.assertTrue(self.bot.connect_with_requirements(bench.BENCH_TASK).ok)
        self.bot.tactile.disconnect()
        with patch.object(self.bot.gripper, "set_position") as send:
            with self.assertRaises(bench.BenchUnavailable):
                bench.send_manual_gripper_cmd(self.bot, 500)
            with self.assertRaises(bench.BenchUnavailable):
                bench.read_full_sample(self.bot, 500)
            send.assert_not_called()

    def test_bench_failed_connect_does_not_open_or_park(self):
        bot = self.bot
        bot.tactile.connect = Mock(return_value=(False, "online"))
        with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
            stack.enter_context(patch.object(bench, "RAW_BENCH_DIR", Path(tmp)))
            stack.enter_context(patch.object(bench.signal, "signal"))
            stack.enter_context(patch.object(RobotPlatform, "from_profile", return_value=bot))
            stack.enter_context(patch.object(sys, "argv", ["bench", "--mock", "--park-on-exit"]))
            send = stack.enter_context(patch.object(bench, "send_manual_gripper_cmd"))
            disconnect = stack.enter_context(patch.object(bot.arm, "disconnect", wraps=bot.arm.disconnect))
            self.assertEqual(bench.main(), 1)
            send.assert_not_called()
            disconnect.assert_called_once_with(park_first=False)

    def test_v6_guard_before_first_action(self):
        for fault in ("camera", "touch", "healthy"):
            with self.subTest(fault=fault), ExitStack() as stack:
                bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
                commands = queue.Queue()
                commands.put("pick block 1" if fault == "touch" else "scan")
                commands.put("quit")

                def worker(*, target, name, **kwargs):
                    def start():
                        if name == "cmd_worker":
                            if fault == "camera":
                                bot.cameras["wrist"].disconnect()
                            elif fault == "touch":
                                bot.tactile.disconnect()
                            target()
                    return Mock(start=start)

                stack.enter_context(patch.object(sys, "argv", ["v6", "--mock"]))
                stack.enter_context(patch.object(v6, "signal", Mock()))
                stack.enter_context(patch.object(v6, "cv2", Mock()))
                stack.enter_context(patch.object(v6, "queue", Mock(Queue=lambda: commands)))
                stack.enter_context(patch.object(v6, "threading", Mock(Thread=worker, Event=v6.threading.Event)))
                stack.enter_context(patch.object(v6, "VisionGraspHub"))
                stack.enter_context(patch.object(v6, "PerceptionManager"))
                stack.enter_context(patch.object(v6, "print_concise_menu"))
                stack.enter_context(patch.object(v6, "parse_target_and_rank", return_value=("block", 1)))
                stack.enter_context(patch.object(RobotPlatform, "from_profile", return_value=bot))
                moves = stack.enter_context(patch.object(bot, "move_joints"))
                grip = stack.enter_context(patch.object(bot, "adaptive_grasp"))
                release = stack.enter_context(patch.object(bot, "release"))
                close = stack.enter_context(patch.object(bot, "disconnect", wraps=bot.disconnect))
                self.assertEqual(v6.main(), 0)
                self.assertEqual(moves.call_count, int(fault == "healthy"))
                grip.assert_not_called()
                release.assert_not_called()
                close.assert_called_once_with(park_first=fault == "healthy")


if __name__ == "__main__":
    unittest.main()
