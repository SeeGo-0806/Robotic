"""
P0-03D 离线故障注入测试：V6 控制台应用层失败传播、pick 全链路逐步故障阻断、急停清队与正常对照
"""

from __future__ import annotations

import io
import json
import queue
import sys
import threading
import time
import unittest
from contextlib import ExitStack, redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
DEPLOY_DIR = Path(__file__).resolve().parent
for p in (ROBOTIC_ROOT, DEPLOY_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03D V6 应用层失败传播测试")

import interactive_hover_console as v6
from predictors import GraspPose6D
from robot_core import ActionResult, GripperState, RobotPlatform
from v6_task_runner import (
    StepOutcome,
    evaluate_action_result,
    evaluate_grasp_outcome,
    evaluate_pick_admission,
    evaluate_release_outcome,
    record_task_result,
)

_REAL_PARSE_TARGET_AND_RANK = v6.parse_target_and_rank


def _patch_mock_pick_admitted():
    """仅测试内使用：模拟准入函数获准以保留下游故障传播覆盖，生产代码无旁路。"""
    return patch.object(
        v6,
        "evaluate_pick_admission",
        return_value=StepOutcome(
            ok=True,
            step="grip_verification_admission",
            reason="test_mock_admitted",
            action_status="succeeded",
            error_code="none",
        ),
    )


def _mock_verified_grasp_outcome(step: str, gst: GripperState | None, *, tactile_proof=None) -> StepOutcome:
    """仅测试内使用：对 connected+HOLDING 模拟已有夹稳证明，其余状态委托真实判定。"""
    if gst is not None and bool(getattr(gst, "connected", False)):
        st_name = str(getattr(gst, "force_ctrl_state", "UNKNOWN") or "UNKNOWN").upper()
        if st_name == "HOLDING":
            return StepOutcome(
                ok=True,
                step=step,
                reason="test_mock_verified_holding",
                action_status="succeeded",
                error_code="none",
                gripper_state=gst,
            )
    return evaluate_grasp_outcome(step, gst, tactile_proof=tactile_proof)


def _patch_mock_verified_grasp():
    """仅测试内使用：模拟抓取判定获准以保留下游 lift/release 故障覆盖，生产代码无旁路。"""
    return patch.object(v6, "evaluate_grasp_outcome", side_effect=_mock_verified_grasp_outcome)


def _ok_move_result() -> ActionResult:
    t0 = time.monotonic()
    return ActionResult(
        "move_joints",
        "succeeded",
        completion_level="driver_reported",
        execution_stopped="true",
        started_at=t0,
        finished_at=t0,
    )


def _make_fake_item(name: str = "block", rank: int = 1):
    import numpy as np

    T = np.eye(4, dtype=np.float64)
    T[:3, 3] = [0.28, 0.0, 0.04]
    pose = GraspPose6D(
        T_base_grasp=T,
        width_mm=32.0,
        score=0.95,
        class_name=name,
        confidence=0.95,
        z_top_m=0.06,
        is_feasible=True,
    )
    return {
        "class_name": name,
        "rank": rank,
        "dist_mm": 280.0,
        "pose": pose,
        "candidates": [pose],
        "pick_feasible": True,
    }


def _run_v6_session(
    commands: list[str],
    *,
    bot: RobotPlatform,
    dry_run: bool = False,
    ranked_items: list | None = None,
    extra_patches=None,
) -> tuple[str, Mock, Mock]:
    cmd_q: queue.Queue[str] = queue.Queue()
    for c in commands:
        cmd_q.put(c)

    hub = Mock()
    hub.perception = Mock()
    hub.perception.class_names = ["block"]
    hub.perception.supports_class.return_value = True
    hub.predictor = Mock()
    hub.predictor.requires_detections = True
    hub.get_render_frame.return_value = None
    hub.wait_fresh_ranked.return_value = list(ranked_items) if ranked_items is not None else [_make_fake_item()]
    hub.stop.return_value = True
    hub._thread = None

    def _worker(*, target, name, **kwargs):
        return Mock(
            start=(target if name == "cmd_worker" else (lambda: None)),
            join=lambda **kw: None,
            is_alive=lambda: False,
        )

    argv = ["v6", "--mock"] + (["--dry-run"] if dry_run else [])
    buf = io.StringIO()
    with ExitStack() as stack, redirect_stdout(buf):
        stack.enter_context(patch.object(sys, "argv", argv))
        stack.enter_context(patch.object(v6, "signal", Mock()))
        stack.enter_context(patch.object(v6, "cv2", Mock()))
        stack.enter_context(patch.object(v6, "queue", Mock(Queue=lambda: cmd_q)))
        stack.enter_context(patch.object(v6, "threading", Mock(Thread=_worker, Event=v6.threading.Event)))
        stack.enter_context(patch.object(v6, "VisionGraspHub", return_value=hub))
        stack.enter_context(patch.object(v6, "PerceptionManager"))
        stack.enter_context(patch.object(v6, "print_concise_menu"))
        stack.enter_context(patch.object(v6, "parse_target_and_rank", return_value=("block", 1)))
        stack.enter_context(patch.object(v6.time, "sleep"))
        stack.enter_context(patch.object(RobotPlatform, "from_profile", return_value=bot))
        save_yaml = stack.enter_context(patch.object(v6, "save_scan_zone_to_yaml"))
        if extra_patches:
            for p_ctx in extra_patches:
                stack.enter_context(p_ctx)
        rc = v6.main()
    if rc != 0:
        raise AssertionError(f"v6.main() returned {rc}")
    return buf.getvalue(), hub, save_yaml


class TestV6FailurePropagation(unittest.TestCase):
    def test_01_single_commands_failure_no_false_success_and_no_park_after_timeout(self) -> None:
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.arm.move_joints_result = Mock(return_value=ActionResult("move_joints", "timed_out", error_code="timeout"))
        bot.gripper.set_position_result = Mock(return_value=ActionResult("set_gripper_position", "timed_out", error_code="timeout"))
        bot.arm.safe_park = Mock(return_value=False)
        bot.gripper.release = Mock(return_value=GripperState(connected=True, position=420.0, force_ctrl_state="SAFETY_STOP", force_ctrl_msg="release fail"))
        bot.gripper.start_adaptive_grasp = Mock(return_value=GripperState(connected=True, position=50.0, force_ctrl_state="EMPTY", force_ctrl_msg="空抓"))
        bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)

        out, _, _ = _run_v6_session(
            ["close 300", "open", "auto_close", "move park", "scan", "quit"],
            bot=bot,
        )
        self.assertNotIn("✓ 手动慢速合爪", out)
        self.assertNotIn("✓ 夹爪已张开", out)
        self.assertNotIn("✓ [底层 L1 adaptive_grasp]", out)
        self.assertNotIn("✓ 已平滑回到安全停泊位", out)
        self.assertNotIn("✓ 已回高空观察位", out)
        self.assertNotIn("✓ 已安全停泊并退出。", out)
        self.assertIn("✗ [close]", out)
        self.assertIn("✗ [open]", out)
        self.assertIn("✗ [auto_close]", out)
        self.assertIn("✗ [move:PARK]", out)
        self.assertIn("✗ [scan]", out)
        # 存在未解决超时 -> 退出绝不自动停泊
        bot.arm.disconnect.assert_called_once_with(park_first=False)

    def test_02_zone_scan_move_failure_blocks_depth_sampling_and_yaml_save(self) -> None:
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.arm.move_joints_result = Mock(return_value=ActionResult("move_joints", "failed", error_code="execution_failed"))
        out, hub, save_yaml = _run_v6_session(["zone scan", "quit"], bot=bot)
        hub.get_latest_depth_and_intr.assert_not_called()
        save_yaml.assert_not_called()
        self.assertNotIn("✓ 已按 scan 视角锚定固定安全区", out)
        self.assertIn("✗ [zone:scan]", out)

    def test_03_pick_step_by_step_fault_injection_stops_dependent_steps(self) -> None:
        q_ok = [0.0, -45.0, -45.0, 0.0, -45.0, 0.0]
        fake_plan = {
            "q_pre": q_ok,
            "q_grp": q_ok,
            "q_lft": q_ok,
            "q_pl_hi": q_ok,
            "q_pl_lo": q_ok,
        }
        # 覆盖 5 个关键故障点：pre_grasp 超时、grasp 空抓、grasp 急停、lift 失败、release 失败
        cases = [
            # (fault_name, move_results, grasp_state, release_state, expected_moves, expected_grasps, expected_releases)
            (
                "pre_grasp_timeout",
                [ActionResult("move_joints", "timed_out", error_code="timeout")],
                GripperState(connected=True, position=300.0, force_ctrl_state="HOLDING"),
                GripperState(connected=True, position=900.0, force_ctrl_state="IDLE"),
                1,
                0,
                0,
            ),
            (
                "grasp_empty",
                [_ok_move_result(), _ok_move_result()],
                GripperState(connected=True, position=40.0, force_ctrl_state="EMPTY", force_ctrl_msg="空抓"),
                GripperState(connected=True, position=900.0, force_ctrl_state="IDLE"),
                2,
                1,
                0,
            ),
            (
                "grasp_safety_stop",
                [_ok_move_result(), _ok_move_result()],
                GripperState(connected=True, position=200.0, force_ctrl_state="SAFETY_STOP", force_ctrl_msg="保护停机"),
                GripperState(connected=True, position=900.0, force_ctrl_state="IDLE"),
                2,
                1,
                0,
            ),
            (
                "lift_failed",
                [
                    _ok_move_result(),
                    _ok_move_result(),
                    ActionResult("move_joints", "failed", error_code="execution_failed"),
                ],
                GripperState(connected=True, position=300.0, force_ctrl_state="HOLDING", force_mn=320.0),
                GripperState(connected=True, position=900.0, force_ctrl_state="IDLE"),
                3,
                1,
                0,
            ),
            (
                "release_failed",
                [_ok_move_result() for _ in range(5)],
                GripperState(connected=True, position=300.0, force_ctrl_state="HOLDING", force_mn=320.0),
                GripperState(connected=True, position=310.0, force_ctrl_state="SAFETY_STOP", force_ctrl_msg="松爪失败"),
                5,
                1,
                1,
            ),
        ]
        for fault_name, move_res, g_st, r_st, exp_m, exp_g, exp_r in cases:
            with self.subTest(fault=fault_name):
                bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
                # 预置高空观察位角度，跳过 locate_lift_scan 与 refine；注入稳态接触力供抬升留存复核
                bot.arm._q_deg = list(v6.OBS_JOINTS_DEG)
                bot.tactile.set_synthetic_contact(320.0, active_taxels=12)
                bot.arm.move_joints_result = Mock(side_effect=list(move_res))
                bot.gripper.start_adaptive_grasp = Mock(return_value=g_st)
                bot.gripper.release = Mock(return_value=r_st)
                bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)

                out, _, _ = _run_v6_session(
                    ["refine off", "pick block 1", "quit"],
                    bot=bot,
                    extra_patches=[
                        _patch_mock_pick_admitted(),
                        _patch_mock_verified_grasp(),
                        patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK")),
                    ],
                )
                self.assertEqual(bot.arm.move_joints_result.call_count, exp_m, (fault_name, out))
                self.assertEqual(bot.gripper.start_adaptive_grasp.call_count, exp_g, (fault_name, out))
                self.assertEqual(bot.gripper.release.call_count, exp_r, (fault_name, out))
                self.assertNotIn("全流程抓放完成", out)
                self.assertIn("✗ [pick:block#1]", out)
        _ = fake_plan

    def test_04_pick_healthy_control_completes_all_9_steps_and_parks_on_quit(self) -> None:
        q_ok = [0.0, -45.0, -45.0, 0.0, -45.0, 0.0]
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        # 注入真实独立压触力（模拟 EXP-007 压触 V3 稳态，甚至 140 mN 软物也能通过真实夹稳证明！）
        bot.tactile.set_synthetic_contact(140.0, active_taxels=10)
        bot.arm.move_joints_result = Mock(side_effect=lambda *a, **kw: _ok_move_result())
        bot.gripper.start_adaptive_grasp = Mock(
            return_value=GripperState(
                connected=True,
                position=320.0,
                force_ctrl_state="HOLDING",
                force_mn=140.0,
                target_force_mn=140.0,
                timestamp=time.perf_counter(),
            )
        )
        def _release_and_clear(*_a, **_kw):
            bot.tactile.set_synthetic_contact(0.0, active_taxels=0)
            return GripperState(connected=True, position=900.0, force_ctrl_state="IDLE", timestamp=time.perf_counter())

        bot.gripper.release = Mock(side_effect=_release_and_clear)
        bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)

        out, _, _ = _run_v6_session(
            ["refine off", "pick block 1", "quit"],
            bot=bot,
            extra_patches=[
                patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK")),
            ],
        )
        # 7 次关节运动（pre_grasp/grasp_descend/lift/transfer/place_descend/retract/return_scan）+ 1 抓 + 1 放
        self.assertEqual(bot.arm.move_joints_result.call_count, 7)
        self.assertEqual(bot.gripper.start_adaptive_grasp.call_count, 1)
        self.assertEqual(bot.gripper.release.call_count, 1)
        self.assertIn("✓ [抬升留存复核]", out)
        self.assertIn("✓ [block#1] 全流程抓放完成！", out)
        self.assertIn("✓ 已安全停泊并退出。", out)
        bot.arm.disconnect.assert_called_once_with(park_first=True)

    def test_05_hover_and_look2_refine_move_failure_stop_immediately(self) -> None:
        q_ok = [0.0, -45.0, -45.0, 0.0, -45.0, 0.0]
        # 1) Look-2 精修移动失败 -> 不再采样 ranked2，不执行悬停移动，无虚假成功
        bot1 = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot1.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot1.arm.move_joints_result = Mock(return_value=ActionResult("move_joints", "failed", error_code="execution_failed"))
        out1, hub1, _ = _run_v6_session(
            ["block 1", "quit"],
            bot=bot1,
            extra_patches=[patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK"))],
        )
        self.assertEqual(bot1.arm.move_joints_result.call_count, 1)
        self.assertEqual(hub1.wait_fresh_ranked.call_count, 1)
        self.assertNotIn("✓ [Look-2 精修]", out1)
        self.assertNotIn("✓ 已悬停在", out1)
        self.assertIn("✗ [hover:block#1]", out1)

        # 2) 最终悬停移动失败 -> 无虚假成功
        bot2 = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot2.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot2.arm.move_joints_result = Mock(return_value=ActionResult("move_joints", "timed_out", error_code="timeout"))
        out2, _, _ = _run_v6_session(
            ["refine off", "block 1", "quit"],
            bot=bot2,
            extra_patches=[patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK"))],
        )
        self.assertEqual(bot2.arm.move_joints_result.call_count, 1)
        self.assertNotIn("✓ 已悬停在", out2)
        self.assertIn("✗ [hover:block#1]", out2)

    def test_06_estop_drains_queue_and_blocks_subsequent_commands(self) -> None:
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.arm.move_joints_result = Mock(wraps=bot.arm.move_joints_result)
        bot.gripper.set_position_result = Mock(wraps=bot.gripper.set_position_result)
        bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)

        cmd_q: queue.Queue[str] = queue.Queue()
        for c in ("estop", "scan", "close 300"):
            cmd_q.put(c)

        orig_estop = bot.arm.estop

        def _estop_then_quit():
            orig_estop()
            # 急停清空旧队列后再收到外部退出指令
            cmd_q.put("quit")

        bot.arm.estop = Mock(side_effect=_estop_then_quit)

        hub = Mock()
        hub.perception = Mock()
        hub.perception.class_names = ["block"]
        hub.predictor = Mock()
        hub.get_render_frame.return_value = None
        hub.stop.return_value = True
        hub._thread = None

        def _worker(*, target, name, **kwargs):
            return Mock(
                start=(target if name == "cmd_worker" else (lambda: None)),
                join=lambda **kw: None,
                is_alive=lambda: False,
            )

        buf = io.StringIO()
        with ExitStack() as stack, redirect_stdout(buf):
            stack.enter_context(patch.object(sys, "argv", ["v6", "--mock"]))
            stack.enter_context(patch.object(v6, "signal", Mock()))
            stack.enter_context(patch.object(v6, "cv2", Mock()))
            stack.enter_context(patch.object(v6, "queue", Mock(Queue=lambda: cmd_q)))
            stack.enter_context(patch.object(v6, "threading", Mock(Thread=_worker, Event=v6.threading.Event)))
            stack.enter_context(patch.object(v6, "VisionGraspHub", return_value=hub))
            stack.enter_context(patch.object(v6, "PerceptionManager"))
            stack.enter_context(patch.object(v6, "print_concise_menu"))
            stack.enter_context(patch.object(RobotPlatform, "from_profile", return_value=bot))
            self.assertEqual(v6.main(), 0)

        out = buf.getvalue()
        bot.arm.estop.assert_called_once()
        bot.arm.move_joints_result.assert_not_called()
        bot.gripper.set_position_result.assert_not_called()
        bot.arm.disconnect.assert_called_once_with(park_first=False)
        self.assertNotIn("✓ 已回高空观察位", out)
        self.assertNotIn("✓ 手动慢速合爪", out)

    def test_07_dry_run_preserved_and_clearly_marked_simulated(self) -> None:
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.arm.move_joints_result = Mock(wraps=bot.arm.move_joints_result)
        bot.gripper.set_position_result = Mock(wraps=bot.gripper.set_position_result)
        out, _, _ = _run_v6_session(
            ["move park", "scan", "open", "close 300", "auto_close", "quit"],
            bot=bot,
            dry_run=True,
        )
        bot.arm.move_joints_result.assert_not_called()
        bot.gripper.set_position_result.assert_not_called()
        self.assertIn("[DRY-RUN]", out)

    def test_08_task_record_evidence_evaluators_and_json_contract(self) -> None:
        # 仅 SUCCEEDED 判真；SUBMITTED/ACCEPTED/RUNNING/TIMED_OUT/CANCELLED/REJECTED/FAILED/UNKNOWN 均判假
        non_success_cases = [
            ("submitted", "submission", "none"),
            ("accepted", "controller_ack", "none"),
            ("running", "controller_ack", "none"),
            ("timed_out", "none", "timeout"),
            ("cancelled", "none", "cancelled"),
            ("rejected", "none", "safety_rejected"),
            ("failed", "none", "execution_failed"),
            ("unknown", "none", "unknown"),
        ]
        for st, cl, ec in non_success_cases:
            res = ActionResult("move_joints", st, completion_level=cl, error_code=ec)
            self.assertFalse(evaluate_action_result("step_x", res).ok, st)
        self.assertTrue(evaluate_action_result("step_x", _ok_move_result()).ok)

        # 当前缺少独立、当前任务且新鲜的夹稳传感证明：connected + HOLDING 必须失败且说明 grip_unverified
        out_hold = evaluate_grasp_outcome("grasp", GripperState(connected=True, force_ctrl_state="HOLDING"))
        self.assertFalse(out_hold.ok)
        self.assertEqual(out_hold.action_status, "failed")
        self.assertEqual(out_hold.error_code, "grip_unverified")
        self.assertIn("grip_unverified", out_hold.reason)
        self.assertTrue(out_hold.blocks_motion)

        # 保留其他抓取失败判据
        out_none = evaluate_grasp_outcome("grasp", None)
        self.assertFalse(out_none.ok)
        self.assertEqual(out_none.error_code, "feedback_unavailable")
        for bad_st in ("EMPTY", "SAFETY_STOP", "IDLE", "APPROACHING"):
            out_bad = evaluate_grasp_outcome("grasp", GripperState(connected=True, force_ctrl_state=bad_st))
            self.assertFalse(out_bad.ok)
            self.assertEqual(out_bad.error_code, "execution_failed")
        out_disc = evaluate_grasp_outcome("grasp", GripperState(connected=False, force_ctrl_state="HOLDING"))
        self.assertFalse(out_disc.ok)
        self.assertEqual(out_disc.error_code, "not_connected")

        # 非 dry_run 自动抓放准入判定：无独立/当前任务/新鲜夹稳证明必须拒绝并标注 grip_unverified
        out_admit = evaluate_pick_admission(task_name="pick:block#1")
        self.assertFalse(out_admit.ok)
        self.assertEqual(out_admit.action_status, "rejected")
        self.assertEqual(out_admit.error_code, "grip_unverified")
        self.assertIn("grip_unverified", out_admit.reason)
        self.assertFalse(out_admit.blocks_motion)

        # 释放仅 connected + IDLE 判真
        self.assertTrue(evaluate_release_outcome("release", GripperState(connected=True, force_ctrl_state="IDLE")).ok)
        for bad_st in ("SAFETY_STOP", "HOLDING", "RELEASING", "EMPTY"):
            self.assertFalse(evaluate_release_outcome("release", GripperState(connected=True, force_ctrl_state=bad_st)).ok)
        self.assertFalse(evaluate_release_outcome("release", GripperState(connected=False, force_ctrl_state="IDLE")).ok)

        # TaskExecutionRecord JSON 序列化合法
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.connect()
        st_box: dict = {}
        out_fail = evaluate_action_result("pre_grasp", ActionResult("move_joints", "timed_out", error_code="timeout"))
        rec = record_task_result(st_box, bot, task_name="pick:block#1", started_at=time.monotonic(), succeeded=False, failed_outcome=out_fail)
        parsed = json.loads(rec.to_json())
        self.assertFalse(parsed["succeeded"])
        self.assertEqual(parsed["failed_step"], "pre_grasp")
        self.assertEqual(parsed["action_id"], out_fail.action_id)
        self.assertIn("arm", parsed["last_trusted_feedback"])

    def test_09_live_pick_and_aliases_rejected_zero_device_calls_and_no_park(self) -> None:
        cases = [
            ("pick block 1", "pick:block#1"),
            ("PICK block 1", "pick:block#1"),
            ("grasp block 1", "pick:block#1"),
            ("抓 block 1", "pick:block#1"),
            ("抓取 block 1", "pick:block#1"),
            ("抓", "pick:抓"),
        ]
        for raw_cmd, expected_task in cases:
            with self.subTest(cmd=raw_cmd):
                bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
                # 当独立压触通道缺失/离线时，非 dry_run pick 及其全部别名必须在零设备运动前拒绝 (grip_unverified)
                bot.tactile.connect = Mock(return_value=(False, "offline"))
                bot.check_readiness = Mock(wraps=bot.check_readiness)
                bot.arm.get_state = Mock(wraps=bot.arm.get_state)
                bot.arm.move_joints_result = Mock(wraps=bot.arm.move_joints_result)
                bot.arm.safe_park = Mock(wraps=bot.arm.safe_park)
                bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)
                bot.gripper.get_state = Mock(wraps=bot.gripper.get_state)
                bot.gripper.start_adaptive_grasp = Mock(wraps=bot.gripper.start_adaptive_grasp)
                bot.gripper.release = Mock(wraps=bot.gripper.release)
                bot.gripper.set_position_result = Mock(wraps=bot.gripper.set_position_result)
                bot.tactile.get_frame = Mock(wraps=bot.tactile.get_frame)
                cam_spies = []
                for cam in bot.cameras.values():
                    cam.get_frame = Mock(wraps=cam.get_frame)
                    cam_spies.append(cam.get_frame)

                records = []
                counts_at_reject = {}
                solve_ik_spy = Mock(side_effect=AssertionError("solve_hover_ik must not be called"))

                def _reset_spies(*_a, **_kw):
                    bot.check_readiness.reset_mock()
                    bot.arm.get_state.reset_mock()
                    bot.arm.move_joints_result.reset_mock()
                    bot.arm.safe_park.reset_mock()
                    bot.gripper.get_state.reset_mock()
                    bot.gripper.start_adaptive_grasp.reset_mock()
                    bot.gripper.release.reset_mock()
                    bot.gripper.set_position_result.reset_mock()
                    bot.tactile.get_frame.reset_mock()
                    for cs in cam_spies:
                        cs.reset_mock()

                def _capture_record(*args, **kwargs):
                    rec = record_task_result(*args, **kwargs)
                    records.append(rec)
                    counts_at_reject.update(
                        {
                            "check_readiness": bot.check_readiness.call_count,
                            "arm_get_state": bot.arm.get_state.call_count,
                            "arm_move": bot.arm.move_joints_result.call_count,
                            "arm_safe_park": bot.arm.safe_park.call_count,
                            "gripper_get_state": bot.gripper.get_state.call_count,
                            "gripper_grasp": bot.gripper.start_adaptive_grasp.call_count,
                            "gripper_release": bot.gripper.release.call_count,
                            "gripper_set_pos": bot.gripper.set_position_result.call_count,
                            "tactile_get_frame": bot.tactile.get_frame.call_count,
                            "camera_get_frame": sum(cs.call_count for cs in cam_spies),
                        }
                    )
                    return rec

                out, hub, _ = _run_v6_session(
                    [raw_cmd, "quit"],
                    bot=bot,
                    extra_patches=[
                        patch.object(v6, "parse_target_and_rank", side_effect=_REAL_PARSE_TARGET_AND_RANK),
                        patch.object(v6, "print_concise_menu", side_effect=_reset_spies),
                        patch.object(v6, "record_task_result", side_effect=_capture_record),
                        patch.object(v6, "solve_hover_ik", solve_ik_spy),
                    ],
                )
                self.assertEqual(len(records), 1, out)
                rec = records[0]
                self.assertEqual(rec.task_name, expected_task)
                self.assertFalse(rec.succeeded)
                self.assertFalse(rec.dry_run)
                self.assertEqual(rec.failed_step, "grip_verification_admission")
                self.assertEqual(rec.action_status, "rejected")
                self.assertEqual(rec.error_code, "grip_unverified")
                self.assertIn("grip_unverified", rec.reason)
                self.assertEqual(rec.steps_completed, [])
                self.assertEqual(rec.last_trusted_feedback, {})
                parsed = json.loads(rec.to_json())
                self.assertEqual(parsed["error_code"], "grip_unverified")
                self.assertEqual(parsed["action_status"], "rejected")

                # 拒绝发生前零设备调用、零定位、零规划、零运动、零释放、零停泊
                self.assertEqual(counts_at_reject, {k: 0 for k in counts_at_reject})
                hub.wait_fresh_ranked.assert_not_called()
                hub.perception.resolve_class_name.assert_not_called()
                solve_ik_spy.assert_not_called()
                bot.arm.move_joints_result.assert_not_called()
                bot.arm.safe_park.assert_not_called()
                bot.gripper.start_adaptive_grasp.assert_not_called()
                bot.gripper.release.assert_not_called()
                bot.gripper.set_position_result.assert_not_called()
                # 严禁因拒绝触发退出停泊
                bot.arm.disconnect.assert_called_once_with(park_first=False)
                self.assertNotIn("全流程抓放完成", out)
                self.assertNotIn("✓ 已安全停泊并退出。", out)
                self.assertIn("grip_unverified", out)

    def test_10_rejected_pick_keeps_estop_reachable_and_dry_run_pick_simulated(self) -> None:
        # 1) 当独立压触离线导致拒绝后，急停与退出仍保持可达，且不触发运动或停泊
        bot_live = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_live.tactile.connect = Mock(return_value=(False, "offline"))
        bot_live.arm.estop = Mock(wraps=bot_live.arm.estop)
        bot_live.arm.move_joints_result = Mock(wraps=bot_live.arm.move_joints_result)
        bot_live.arm.disconnect = Mock(wraps=bot_live.arm.disconnect)
        bot_live.gripper.start_adaptive_grasp = Mock(wraps=bot_live.gripper.start_adaptive_grasp)
        bot_live.gripper.release = Mock(wraps=bot_live.gripper.release)
        out_live, hub_live, _ = _run_v6_session(["抓 block 1", "estop", "quit"], bot=bot_live)
        bot_live.arm.estop.assert_called_once()
        bot_live.arm.move_joints_result.assert_not_called()
        bot_live.gripper.start_adaptive_grasp.assert_not_called()
        bot_live.gripper.release.assert_not_called()
        hub_live.wait_fresh_ranked.assert_not_called()
        bot_live.arm.disconnect.assert_called_once_with(park_first=False)
        self.assertIn("grip_unverified", out_live)

        # 2) dry_run 模拟路径对 pick 及其别名完整保留（零真机运动）
        q_ok = [0.0, -45.0, -45.0, 0.0, -45.0, 0.0]
        bot_dry = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_dry.arm.move_joints_result = Mock(wraps=bot_dry.arm.move_joints_result)
        bot_dry.gripper.start_adaptive_grasp = Mock(wraps=bot_dry.gripper.start_adaptive_grasp)
        bot_dry.gripper.release = Mock(wraps=bot_dry.gripper.release)
        dry_records = []

        def _cap_dry(*args, **kwargs):
            rec = record_task_result(*args, **kwargs)
            dry_records.append(rec)
            return rec

        out_dry, _, _ = _run_v6_session(
            ["pick block 1", "grasp block 1", "抓 block 1", "抓取 block 1", "quit"],
            bot=bot_dry,
            dry_run=True,
            extra_patches=[
                patch.object(v6, "record_task_result", side_effect=_cap_dry),
                patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK")),
            ],
        )
        bot_dry.arm.move_joints_result.assert_not_called()
        bot_dry.gripper.start_adaptive_grasp.assert_not_called()
        bot_dry.gripper.release.assert_not_called()
        self.assertEqual(len(dry_records), 4)
        self.assertTrue(all(r.succeeded and r.dry_run for r in dry_records))
        self.assertIn("[DRY-RUN] pick block#1", out_dry)

    def test_11_unverified_holding_fails_without_transport_release_or_park(self) -> None:
        # 1) auto_close 返回 connected + HOLDING -> 真实 evaluate_grasp_outcome 判 grip_unverified 失败并阻断后续动作
        bot_ac = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_ac.arm.move_joints_result = Mock(wraps=bot_ac.arm.move_joints_result)
        bot_ac.arm.disconnect = Mock(wraps=bot_ac.arm.disconnect)
        bot_ac.gripper.start_adaptive_grasp = Mock(
            return_value=GripperState(connected=True, position=320.0, force_ctrl_state="HOLDING", force_mn=350.0)
        )
        bot_ac.gripper.release = Mock(wraps=bot_ac.gripper.release)
        ac_records = []

        def _cap_ac(*args, **kwargs):
            rec = record_task_result(*args, **kwargs)
            ac_records.append(rec)
            return rec

        out_ac, _, _ = _run_v6_session(
            ["auto_close", "scan", "quit"],
            bot=bot_ac,
            extra_patches=[patch.object(v6, "record_task_result", side_effect=_cap_ac)],
        )
        self.assertEqual(len(ac_records), 1)
        self.assertFalse(ac_records[0].succeeded)
        self.assertEqual(ac_records[0].failed_step, "adaptive_grasp")
        self.assertEqual(ac_records[0].error_code, "grip_unverified")
        self.assertIn("grip_unverified", ac_records[0].reason)
        bot_ac.arm.move_joints_result.assert_not_called()
        bot_ac.gripper.release.assert_not_called()
        bot_ac.arm.disconnect.assert_called_once_with(park_first=False)
        self.assertNotIn("✓ [底层 L1 adaptive_grasp]", out_ac)

        # 2) 仅测试内 mock 准入函数（不 mock evaluate_grasp_outcome）：
        #    即便下游执行到 adaptive_grasp 并返回 HOLDING，仍必须判 grip_unverified 失败且禁止继续搬运/自动释放/停泊
        q_ok = [0.0, -45.0, -45.0, 0.0, -45.0, 0.0]
        bot_pk = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_pk.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot_pk.arm.move_joints_result = Mock(side_effect=lambda *a, **kw: _ok_move_result())
        bot_pk.arm.disconnect = Mock(wraps=bot_pk.arm.disconnect)
        bot_pk.gripper.start_adaptive_grasp = Mock(
            return_value=GripperState(connected=True, position=320.0, force_ctrl_state="HOLDING", force_mn=350.0)
        )
        bot_pk.gripper.release = Mock(wraps=bot_pk.gripper.release)
        pk_records = []

        def _cap_pk(*args, **kwargs):
            rec = record_task_result(*args, **kwargs)
            pk_records.append(rec)
            return rec

        out_pk, _, _ = _run_v6_session(
            ["refine off", "pick block 1", "scan", "quit"],
            bot=bot_pk,
            extra_patches=[
                _patch_mock_pick_admitted(),
                patch.object(v6, "record_task_result", side_effect=_cap_pk),
                patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK")),
            ],
        )
        self.assertEqual(bot_pk.arm.move_joints_result.call_count, 2)
        self.assertEqual(bot_pk.gripper.start_adaptive_grasp.call_count, 1)
        bot_pk.gripper.release.assert_not_called()
        bot_pk.arm.disconnect.assert_called_once_with(park_first=False)
        self.assertEqual(len(pk_records), 1)
        self.assertEqual(pk_records[0].failed_step, "adaptive_grasp")
        self.assertEqual(pk_records[0].error_code, "grip_unverified")
        self.assertEqual(pk_records[0].steps_completed, ["pre_grasp", "grasp_descend"])
        self.assertNotIn("全流程抓放完成", out_pk)
        self.assertIn("grip_unverified", out_pk)

    def test_12_tactile_v3_hold_proof_auto_close_no_lock_post_lift_drop_and_gpu_live_infer(self) -> None:
        q_ok = [0.0, -45.0, -45.0, 0.0, -45.0, 0.0]

        # 1) auto_close + 独立新鲜压触 (140mN 软物) -> 成功且不锁运动，后续 lift 正常执行
        bot_ok = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_ok.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot_ok.tactile.set_synthetic_contact(140.0, active_taxels=10)
        bot_ok.arm.move_joints_result = Mock(side_effect=lambda *a, **kw: _ok_move_result())
        bot_ok.gripper.start_adaptive_grasp = Mock(
            return_value=GripperState(
                connected=True,
                position=350.0,
                force_ctrl_state="HOLDING",
                force_mn=140.0,
                target_force_mn=140.0,
            )
        )
        out_ok, _, _ = _run_v6_session(
            ["auto_close", "lift", "quit"],
            bot=bot_ok,
            extra_patches=[patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK"))],
        )
        self.assertIn("✓ [底层 L1 adaptive_grasp]", out_ok)
        self.assertNotIn("运动已锁定", out_ok)
        self.assertEqual(bot_ok.arm.move_joints_result.call_count, 1)

        # 2) pick 起吊瞬间滑脱 (lift 后独立压触归零) -> post_lift_retention 拦截，绝不继续搬运
        bot_drop = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_drop.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot_drop.tactile.set_synthetic_contact(260.0, active_taxels=10)

        def _move_with_drop(*args, **kwargs):
            if bot_drop.arm.move_joints_result.call_count == 3:
                # 第 3 次运动即 lift：模拟起吊瞬间物体滑脱
                bot_drop.tactile.set_synthetic_contact(0.0, active_taxels=0)
            return _ok_move_result()

        bot_drop.arm.move_joints_result = Mock(side_effect=_move_with_drop)
        bot_drop.gripper.start_adaptive_grasp = Mock(
            return_value=GripperState(
                connected=True,
                position=320.0,
                force_ctrl_state="HOLDING",
                force_mn=260.0,
                target_force_mn=260.0,
            )
        )
        bot_drop.gripper.release = Mock(wraps=bot_drop.gripper.release)
        out_drop, _, _ = _run_v6_session(
            ["refine off", "pick block 1", "help", "list", "quit"],
            bot=bot_drop,
            extra_patches=[patch.object(v6, "solve_hover_ik", return_value=(True, q_ok, "OK"))],
        )
        self.assertEqual(bot_drop.arm.move_joints_result.call_count, 3)
        bot_drop.gripper.release.assert_not_called()
        self.assertIn("post_lift_retention", out_drop)
        # 即使锁运动后，只读指令 help / list 也不被“运动已锁定”误拦
        self.assertNotIn("[help] 运动已锁定", out_drop)
        self.assertNotIn("[list] 运动已锁定", out_drop)

        # 3) GPU (DirectML) 模式下运动期间不调用 set_infer_paused(True)
        bot_gpu = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_gpu.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot_gpu.arm.move_joints_result = Mock(side_effect=lambda *a, **kw: _ok_move_result())
        out_gpu, hub_gpu, _ = _run_v6_session(
            ["scan", "quit"],
            bot=bot_gpu,
            extra_patches=[],
        )
        # Mock hub 的 is_gpu_accelerated 默认为 truthy，运动期间不会暂停 ONNX
        hub_gpu.set_infer_paused.assert_not_called()
        self.assertIn("✓ 已回高空观察位", out_gpu)

        # 4) 运动锁止后，普通指令仍被拦截，但人工输入 back 可张爪平滑退回安全位并解除锁止，后续正常执行且退出可停泊
        bot_bk = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_bk.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot_bk.gripper.start_adaptive_grasp = Mock(
            return_value=GripperState(connected=True, position=400.0, force_ctrl_state="SAFETY_STOP", force_ctrl_msg="超时")
        )
        bot_bk.gripper.release = Mock(
            return_value=GripperState(connected=True, position=950.0, force_ctrl_state="IDLE", timestamp=time.perf_counter())
        )
        bot_bk.arm.move_joints_result = Mock(side_effect=lambda *a, **kw: _ok_move_result())
        bot_bk.arm.disconnect = Mock(wraps=bot_bk.arm.disconnect)
        out_bk, _, _ = _run_v6_session(
            ["auto_close", "lift", "back", "scan", "quit"],
            bot=bot_bk,
            extra_patches=[],
        )
        self.assertIn("[lift] 运动已锁定", out_bk)
        self.assertIn("✓ 已张爪并平滑退回高空安全观察位，运动锁已解除！", out_bk)
        self.assertIn("✓ 已回高空观察位", out_bk)
        # back 释放 1 次，移动 2 次（back 回观察位 + scan）
        bot_bk.gripper.release.assert_called_once()
        self.assertEqual(bot_bk.arm.move_joints_result.call_count, 2)
        bot_bk.arm.disconnect.assert_called_once_with(park_first=True)


        # 5) 多帧中值防抖：抬升后单帧瞬时跌落至 37 mN（其余帧 ~238 mN）绝不误判为滑脱
        from v6_task_runner import verify_tactile_hold_proof
        from robot_core.types import TactileFrame
        import numpy as np

        bot_glitch = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot_glitch.connect(connect_cameras=False, connect_tactile=True)
        t0_p = time.perf_counter()
        seq_mn = [240.0, 37.0, 238.0, 242.0, 235.0]
        idx_box = [0]

        def _glitch_frame() -> TactileFrame:
            val = seq_mn[min(idx_box[0], len(seq_mn) - 1)]
            idx_box[0] += 1
            left = np.zeros(60, dtype=np.float32)
            right = np.zeros(60, dtype=np.float32)
            left[0] = val * 0.5
            right[0] = val * 0.5
            return TactileFrame(
                connected_left=True,
                connected_right=True,
                left_mn=left,
                right_mn=right,
                fps=50.0,
                timestamp=time.perf_counter(),
                source="mock",
            )

        bot_glitch.tactile.get_frame = _glitch_frame
        proof_ok = verify_tactile_hold_proof(
            bot_glitch,
            task_started_perf=t0_p,
            gst=GripperState(connected=True, position=650.0, force_ctrl_state="HOLDING", target_force_mn=320.0),
            min_hold_floor_mn=25.0,
            min_hold_ceil_mn=55.0,
            target_force_ratio=0.18,
            sample_count=5,
            sample_interval_s=0.0,
        )
        self.assertTrue(proof_ok.verified, proof_ok)
        self.assertGreaterEqual(proof_ok.total_force_mn, 230.0)


class TestCommandInterruption(unittest.TestCase):
    def setUp(self):
        bot = self.bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        bot.arm._q_deg = list(v6.OBS_JOINTS_DEG)
        bot.arm.move_joints_result = Mock(side_effect=lambda *a, **kw: _ok_move_result())
        bot.arm.disconnect = Mock(wraps=bot.arm.disconnect)
        self.records = []

    def capture(self, *args, **kwargs):
        rec = record_task_result(*args, **kwargs)
        self.records.append(rec)
        return rec

    def session(self, *commands, extra_patches=None):
        patches = [
            patch.object(v6, "record_task_result", self.capture),
            patch.object(v6, "solve_hover_ik", return_value=(True, list(v6.OBS_JOINTS_DEG), "OK")),
        ]
        if extra_patches:
            patches.extend(extra_patches)
        out, _, _ = _run_v6_session(
            [*commands, "quit"], bot=self.bot,
            extra_patches=patches,
        )
        self.bot.arm.disconnect.assert_called_once_with(park_first=False)
        return out

    def test_unknown_latches_across_resources_but_allows_estop(self):
        b = self.bot
        b.arm.move_joints_result.side_effect = [ActionResult("move_joints", "unknown", error_code="unknown")]
        b.gripper.set_position_result = Mock()
        b.arm.estop = Mock()
        self.session("scan", "close 300", "scan", "急停", "stop")
        self.assertEqual(b.arm.move_joints_result.call_count, 1)
        b.gripper.set_position_result.assert_not_called()
        b.arm.estop.assert_called_once()
        self.assertEqual([r.action_status for r in self.records], ["unknown"])

    def test_rejection_does_not_lock_independent_command(self):
        rejected = ActionResult("move_joints", "rejected", error_code="safety_rejected")
        self.bot.arm.move_joints_result.side_effect = [rejected, _ok_move_result()]
        self.session("scan", "lift")
        self.assertEqual([r.succeeded for r in self.records], [False, True])
        self.assertEqual(self.records[0].action_id, rejected.action_id)

    def test_single_command_failures_without_prior_lock(self):
        # The mixed command sequence now locks after the first timeout.
        # Exercise each remaining adapter path in a separate fresh session.
        for line, step in (("open", "release"), ("auto_close", "adaptive_grasp"),
                           ("move park", "safe_park"), ("scan", "move_scan")):
            with self.subTest(command=line):
                b = RobotPlatform.from_profile("mock_robot_dev.yaml")
                failed = GripperState(connected=True, force_ctrl_state="SAFETY_STOP")
                calls = {
                    "open": (b.gripper, "release", failed),
                    "auto_close": (b.gripper, "start_adaptive_grasp", failed),
                    "move park": (b.arm, "safe_park", False),
                    "scan": (b.arm, "move_joints_result",
                             ActionResult("move_joints", "timed_out", error_code="timeout")),
                }
                target, method, result = calls[line]
                self.records.clear()
                with patch.object(target, method, return_value=result) as send, \
                        patch.object(b.arm, "disconnect", wraps=b.arm.disconnect) as disconnect:
                    _run_v6_session([line, "lift", "quit"], bot=b, extra_patches=[
                        patch.object(v6, "record_task_result", self.capture)])
                    send.assert_called_once()
                    disconnect.assert_called_once_with(park_first=False)
                rec, = self.records
                self.assertFalse(rec.succeeded)
                self.assertEqual(rec.failed_step, step)

    def test_tactile_unavailable_before_pick_preserves_preview(self):
        self.bot.tactile.connect = Mock(return_value=(False, "offline"))
        self.session("pick block 1", "scan", extra_patches=[_patch_mock_pick_admitted()])
        self.assertEqual(self.bot.arm.move_joints_result.call_count, 1)
        self.assertEqual([(r.task_name, r.failed_step) for r in self.records],
                         [("pick:block#1", "readiness_check"), ("scan", None)])

    def test_tactile_lost_during_pick_keeps_progress_and_locks(self):
        b = self.bot
        def descend(*args, **kwargs):
            if b.arm.move_joints_result.call_count == 2:
                b.tactile.disconnect()
            return _ok_move_result()

        b.arm.move_joints_result.side_effect = descend
        b.gripper.start_adaptive_grasp = Mock()
        self.session("refine off", "pick block 1", "scan", extra_patches=[_patch_mock_pick_admitted()])
        self.assertEqual(b.arm.move_joints_result.call_count, 2)
        b.gripper.start_adaptive_grasp.assert_not_called()
        rec, = self.records
        self.assertEqual((rec.task_name, rec.failed_step, rec.error_code),
                         ("pick:block#1", "adaptive_grasp", "device_unavailable"))
        self.assertEqual(rec.steps_completed, ["pre_grasp", "grasp_descend"])

    def test_release_exception_once_no_retract_or_queued_scan(self):
        b = self.bot
        b.tactile.set_synthetic_contact(320.0, active_taxels=12)
        b.gripper.start_adaptive_grasp = Mock(return_value=GripperState(
            connected=True, position=320.0, force_ctrl_state="HOLDING", force_mn=320.0, target_force_mn=300.0))
        # Simulated sleeps may finish within a single Windows monotonic tick.
        clock = Mock(wraps=time)
        start = time.monotonic() - 2.0
        clock.monotonic.return_value = start

        def fail_release(*a, **kw):
            clock.monotonic.return_value = start + 1.0
            raise RuntimeError("release fault")

        b.gripper.release = Mock(side_effect=fail_release)
        with patch.object(v6, "time", clock):
            self.session(
                "refine off",
                "pick block 1",
                "scan",
                extra_patches=[_patch_mock_pick_admitted(), _patch_mock_verified_grasp()],
            )
        b.gripper.release.assert_called_once()
        self.assertEqual(b.arm.move_joints_result.call_count, 5)
        rec, = self.records
        self.assertEqual((rec.task_name, rec.failed_step), ("pick:block#1", "release"))
        self.assertEqual(len(rec.steps_completed), 6)
        self.assertEqual(rec.started_at, start)
        self.assertIn("release fault", rec.reason)
        self.assertIn("gripper", rec.last_trusted_feedback)

    def test_stdin_stop_unblocks_waiting_driver_without_worker_roundtrip(self):
        b = self.bot
        entered, stopped, finished = (threading.Event() for _ in range(3))
        trace = []
        lines = iter(["scan", "stop", "急停", "close 300", "quit"])

        def read(*args):
            line = next(lines, None)
            if line == "stop" and not entered.wait(4):
                raise EOFError()
            if line is None:
                finished.wait(6)
                raise EOFError()
            return line

        def move(*a, **kw):
            trace.append("move")
            entered.set()
            trace.append("released" if stopped.wait(3) else "timeout")
            return _ok_move_result()

        def stop():
            trace.append("stop")
            stopped.set()

        b.arm.move_joints_result.side_effect = move
        b.arm.estop = Mock(side_effect=stop)
        b.gripper.set_position_result = Mock()
        hub, gui = Mock(), Mock()
        hub.perception.class_names = ["block"]
        hub.get_render_frame.return_value = hub._thread = None
        hub.stop.return_value = True
        gui.getWindowProperty.return_value = 1
        deadline = time.monotonic() + 6
        gui.waitKey.side_effect = lambda ms: ord("q") if finished.wait(.01) or time.monotonic() > deadline else -1
        buf = io.StringIO()
        try:
            with ExitStack() as stack, redirect_stdout(buf):
                for ctx in (patch.object(sys, "argv", ["v6", "--mock"]), patch("builtins.input", read),
                            patch.object(v6, "cv2", gui), patch.object(v6, "signal", Mock()),
                            patch.object(v6, "VisionGraspHub", return_value=hub),
                            patch.object(v6, "PerceptionManager"), patch.object(v6, "print_concise_menu"),
                            patch.object(v6, "record_task_result", self.capture),
                            patch.object(RobotPlatform, "from_profile", return_value=b)):
                    stack.enter_context(ctx)
                self.assertEqual(v6.main(), 0)
        finally:
            finished.set()
        self.assertEqual(trace, ["move", "stop", "released"])
        b.gripper.set_position_result.assert_not_called()
        self.assertEqual([r.action_status for r in self.records], ["cancelled"])
        self.assertNotIn("✓ 已回高空观察位", buf.getvalue())
        b.arm.disconnect.assert_called_once_with(park_first=False)


if __name__ == "__main__":
    unittest.main(verbosity=2)
