"""Independent offline checks for P0-03D. No SDK, GUI or real input."""
import sys
import threading
import time
import unittest
from contextlib import ExitStack, redirect_stdout
from io import StringIO
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "projects/grasp/03_inference_deploy/scripts")]
from shared.env_guard import require_env
require_env("msdk", task_name="P0-03D offline review")
import test_v6_failure_propagation as fx
from robot_core import RobotPlatform, GripperState, ActionResult

v6 = fx.v6


class Review(unittest.TestCase):
    def setUp(self):
        b = self.bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        b.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        b.arm.disconnect = Mock(wraps=b.arm.disconnect)
        b.arm.move_joints_result = Mock(side_effect=lambda *a, **k: fx._ok_move_result())
        b.gripper.start_adaptive_grasp = Mock(return_value=GripperState(
            connected=True, position=300, force_ctrl_state="HOLDING"))
        b.gripper.release = Mock(return_value=GripperState(
            connected=True, position=900, force_ctrl_state="IDLE"))
        self.ik = patch.object(v6, "solve_hover_ik", return_value=(True, [0, -45, -45, 0, -45, 0], "OK"))
        self.records = []
        original = v6.record_task_result

        def capture(*args, **kw):
            rec = original(*args, **kw)
            self.records.append(rec)
            return rec

        self.capture = patch.object(v6, "record_task_result", side_effect=capture)

    def session(self, *more):
        return fx._run_v6_session(["refine off", "pick block 1", *more, "quit"],
                                  bot=self.bot, extra_patches=[self.ik, self.capture])[0]

    def test_empty_quit(self):
        b = self.bot
        b.gripper.start_adaptive_grasp.return_value.force_ctrl_state = "EMPTY"
        self.session()
        self.assertEqual(self.records[0].failed_step, "adaptive_grasp")
        self.assertEqual(b.arm.move_joints_result.call_count, 2)
        b.arm.disconnect.assert_called_once_with(park_first=False)

    def test_timeout_queued_scan(self):
        b = self.bot
        b.arm.move_joints_result.side_effect = [
            ActionResult("move_joints", "timed_out", error_code="timeout"), fx._ok_move_result()]
        self.session("scan")
        self.assertEqual(b.arm.move_joints_result.call_count, 1, str(
            [(r.task_name, r.action_status) for r in self.records]))

    def test_exception_context(self):
        self.bot.gripper.start_adaptive_grasp.side_effect = RuntimeError("review fault")
        self.session()
        rec = self.records[0]
        self.assertEqual((rec.task_name, rec.failed_step, rec.steps_completed),
                         ("pick:block#1", "adaptive_grasp", ["pre_grasp", "grasp_descend"]))

    def test_remaining_five_move_failures(self):
        for n, step in [(2, "grasp_descend"), (4, "transfer"), (5, "place_descend"), (7, "return_scan"), (6, "retract")]:
            with self.subTest(step=step):
                case = Review()
                case.setUp()
                m = case.bot.arm.move_joints_result
                m.side_effect = [fx._ok_move_result() for _ in range(n-1)] + [
                    ActionResult("move_joints", "cancelled", error_code="cancelled")]
                out = case.session()
                self.assertEqual(case.records[0].failed_step, step)
                self.assertEqual(m.call_count, n)
                self.assertNotIn("全流程抓放完成", out)

    def test_stdin_estop_during_pre_grasp(self):
        b = self.bot
        entered, accepted, stopped, end = [threading.Event() for _ in range(4)]
        commands = iter(["refine off", "pick block 1", "estop"])
        trace = []

        def read(*args):
            line = next(commands, None)
            if line == "estop":
                if not entered.wait(4):
                    raise EOFError()
                trace.append("stdin:estop")
            if line is None:
                accepted.set()  # stdin loop has handled the previous line
                end.wait(8)
                raise EOFError()
            return line

        def move(*a, **k):
            trace.append("move")
            entered.set()
            if not accepted.wait(1) and not stopped.is_set():
                raise TimeoutError("input barrier")
            return fx._ok_move_result()

        def stop():
            trace.append("estop")
            stopped.set()

        b.arm.move_joints_result.side_effect = move
        b.arm.estop = Mock(side_effect=stop)
        hub = Mock()
        hub.perception.class_names = ["block"]
        hub.wait_fresh_ranked.return_value = [fx._make_fake_item()]
        hub.get_render_frame.return_value = hub._thread = None
        hub.stop.return_value = True
        gui = Mock()
        gui.getWindowProperty.return_value = 1
        deadline = time.monotonic() + 7
        gui.waitKey.side_effect = lambda ms: ord("q") if stopped.wait(.02) or time.monotonic() > deadline else -1
        buf = StringIO()
        try:
            with ExitStack() as stack, redirect_stdout(buf):
                for ctx in (self.ik, self.capture, patch.object(sys, "argv", ["v6", "--mock"]),
                            patch("builtins.input", read), patch.object(v6, "signal", Mock()),
                            patch.object(v6, "cv2", gui), patch.object(v6, "VisionGraspHub", return_value=hub),
                            patch.object(v6, "PerceptionManager"), patch.object(v6, "print_concise_menu"),
                            patch.object(v6, "parse_target_and_rank", return_value=("block", 1)),
                            patch.object(RobotPlatform, "from_profile", return_value=b)):
                    stack.enter_context(ctx)
                v6.main()
        finally:
            end.set()
        self.assertTrue(stopped.is_set(), trace)
        self.assertEqual(trace, ["move", "stdin:estop", "estop"],
                         (trace, b.gripper.start_adaptive_grasp.call_count,
                          b.gripper.release.call_count, "全流程抓放完成" in buf.getvalue()))
        b.gripper.start_adaptive_grasp.assert_not_called()
        b.gripper.release.assert_not_called()
        self.assertNotIn("全流程抓放完成", buf.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
