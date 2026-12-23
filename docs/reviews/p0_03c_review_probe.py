"""Independent offline shutdown checks. Only injected devices and a fake SDK."""
import contextlib
import io
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "apps"), str(ROOT / "packages/robot_core"),
                str(ROOT / "projects/grasp/03_inference_deploy/scripts")]
from shared.env_guard import require_env
if __name__ == "__main__":
    require_env("msdk", task_name="P0-03C independent shutdown review")
from robot_core import ActionResult, ArmState, ExitReason, RobotPlatform
from studio.drivers.real_robot_worker import RealRobotController, SafetyGuard
import interactive_hover_console as v6


def fresh_platform():
    arm = Mock()
    arm.is_connected = True
    arm.get_state.side_effect = lambda: ArmState(connected=True, enabled=True, busy=False,
                                                 timestamp=time.perf_counter())
    arm.last_disconnect_info = None
    return RobotPlatform("fake", arm=arm)


class ShutdownChecks(unittest.TestCase):
    def test_normal_explicit_park(self):
        bot = fresh_platform()
        bot.shutdown(park_first=True)
        bot.arm.disconnect.assert_called_once_with(park_first=True)

    def test_prior_estop(self):
        bot = fresh_platform()
        bot.estop()
        bot.shutdown(park_first=True)
        bot.arm.disconnect.assert_called_once_with(park_first=False)

    def test_estop_during_cleanup(self):
        bot = fresh_platform()
        cam = Mock()
        cam.disconnect.side_effect = bot.estop
        bot.cameras["wrist"] = cam
        bot.shutdown(park_first=True)
        bot.arm.estop.assert_called_once()
        bot.arm.disconnect.assert_called_once_with(park_first=False)

    def test_unresolved_timeout(self):
        bot = fresh_platform()
        bot.arm.move_joints_result.return_value = ActionResult("move_joints", "timed_out", error_code="timeout")
        result = bot.move_joints_result([0.] * 6)
        self.assertEqual(result.execution_stopped.value, "unknown")
        bot.shutdown(park_first=True)
        bot.arm.disconnect.assert_called_once_with(park_first=False)

    def test_missing_arm_timestamp(self):
        bot = fresh_platform()
        bot.arm.get_state.side_effect = None
        bot.arm.get_state.return_value = ArmState(connected=True, enabled=True, busy=False, timestamp=0.)
        bot.shutdown(park_first=True)
        bot.arm.disconnect.assert_called_once_with(park_first=False)

    def test_repeated_disconnect(self):
        bot = fresh_platform()
        bot.cameras["wrist"] = Mock()
        bot.disconnect(park_first=False)
        bot.disconnect(park_first=False)
        self.assertEqual((bot.arm.disconnect.call_count, bot.cameras["wrist"].disconnect.call_count), (1, 1))

    def test_reentrant_shutdown_returns(self):
        bot = fresh_platform()
        cam = Mock()
        bot.cameras["wrist"] = cam
        def once():
            cam.disconnect.side_effect = None
            bot.shutdown()
        cam.disconnect.side_effect = once
        t = threading.Thread(target=bot.shutdown, daemon=True)
        t.start()
        t.join(1.)
        self.assertFalse(t.is_alive(), "reentrant shutdown blocked")
        bot.arm.disconnect.assert_called_once()

    def test_sdk_disconnect_failure(self):
        c = RealRobotController(SafetyGuard.load())
        c._ensure_fk = Mock()
        c._poll_once = Mock()
        robot = Mock()
        robot.control_mode.value = "POS"
        robot.disconnect.side_effect = OSError("injected disconnect failure")
        with patch.dict(sys.modules, {"alicia_m_sdk": SimpleNamespace(create_robot=lambda **kw: robot)}):
            self.assertTrue(c.connect("fake", "fake", timeout_sec=2.)[0])
            c.disconnect(park_first=False, join_timeout_s=2.)
        robot.disconnect.assert_called_once()
        info = c.last_disconnect_info
        self.assertTrue(info["errors"] and not info["completed"], info)

    def test_live_vision_worker(self):
        hub = v6.VisionGraspHub(Mock(), Mock(), Mock(), {}, {}, Mock())
        hub._thread = Mock()
        hub._thread.is_alive.return_value = True
        bot = fresh_platform()
        with contextlib.redirect_stdout(io.StringIO()) as log:
            r = v6.cleanup_v6_console(state={}, interrupted=threading.Event(),
                inhibit_exit_motion=threading.Event(), exit_reason=ExitReason.WINDOW_CLOSED,
                park_requested=False, dry_run=True, bot=bot, preview_req=None, hub=hub)
        self.assertTrue(r["incomplete_handles"], (log.getvalue(), hub.perception.close.call_count,
                                                 hub.predictor.close.call_count))
        hub.perception.close.assert_not_called()
        hub.predictor.close.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
