"""Isolated offline tests for Stage 5 grasp entry (run_grasp_pipeline.py) and launcher 04."""
from __future__ import annotations

import argparse
import ast
import contextlib
import io
import json
import os
import re
import signal
import sys
import tempfile
import threading
import unittest
from pathlib import Path

import cv2
import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
DEPLOY_ROOT = SCRIPTS_DIR.parent
REPO_ROOT = SCRIPTS_DIR.parents[3]
ROBOT_CORE_DIR = REPO_ROOT / "packages" / "robot_core"
for _p in (str(REPO_ROOT), str(ROBOT_CORE_DIR), str(DEPLOY_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import require_env

require_env("msdk", task_name="Stage 5 抓取入口安全与离线回放测试")

import location_record
import run_grasp_pipeline as stage5
import verify_location_records

HARDWARE_MODULES = ("alicia_m_sdk", "pyrealsense2", "serial", "tactile_sdk")
FORBIDDEN_IMPORTS = frozenset({"alicia_m_sdk", "pyrealsense2", "serial", "tactile_sdk", "studio", "apps"})
FORBIDDEN_CALLS = frozenset(
    {
        "create_robot",
        "initialize_mit_gains",
        "set_robot_state",
        "set_pose",
        "set_gripper_target",
        "go_home",
    }
)


class TestStage5GraspEntry(unittest.TestCase):
    def _assert_no_hardware_loaded(self) -> None:
        loaded = [m for m in HARDWARE_MODULES if m in sys.modules]
        self.assertEqual(loaded, [], f"离线入口不得加载任何硬件模块: {loaded}")

    def test_static_no_direct_sdk_or_auto_motion(self) -> None:
        src_path = SCRIPTS_DIR / "run_grasp_pipeline.py"
        tree = ast.parse(src_path.read_text(encoding="utf-8-sig"))

        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                mod = (node.module or "").split(".")[0]
                self.assertNotIn(mod, FORBIDDEN_IMPORTS, f"禁止导入 {mod} (line {node.lineno})")
            elif isinstance(node, ast.Import):
                for alias in node.names:
                    mod = alias.name.split(".")[0]
                    self.assertNotIn(mod, FORBIDDEN_IMPORTS, f"禁止导入 {mod} (line {node.lineno})")
            elif isinstance(node, ast.Call):
                func_name = getattr(node.func, "attr", getattr(node.func, "id", None))
                self.assertNotIn(
                    func_name,
                    FORBIDDEN_CALLS,
                    f"禁止直发原厂 SDK 或退出自动张爪/回零调用 {func_name} (line {node.lineno})",
                )
                if func_name in ("__import__", "import_module") and node.args and isinstance(node.args[0], ast.Constant):
                    mod = str(node.args[0].value).split(".")[0]
                    self.assertNotIn(mod, FORBIDDEN_IMPORTS, f"禁止动态导入 {mod} (line {node.lineno})")

        parser = stage5.build_argparser()
        self.assertFalse(parser.allow_abbrev, "必须禁用 argparse 缩写以避免 --ex/--dry 歧义")

    def test_cli_mutual_exclusion_and_no_abbreviations(self) -> None:
        parser = stage5.build_argparser()
        bad_argvs = [
            ["--dry-run", "--execute"],
            ["--execute", "--dry-run"],
            ["--ex"],
            ["--exec"],
            ["--dry"],
            ["--po", "COM9"],
            ["--re", "dummy"],
            ["--sy", "normal"],
        ]
        for argv in bad_argvs:
            with self.subTest(argv=argv):
                err_buf = io.StringIO()
                with contextlib.redirect_stderr(err_buf), self.assertRaises(SystemExit) as ctx:
                    parser.parse_args(argv)
                self.assertEqual(ctx.exception.code, 2)

        # 即使绕过 argparse 直接构造冲突 Namespace，也必须在硬件初始化前拒绝
        conflict_ns = argparse.Namespace(dry_run=True, execute=True, port="", onnx="", replay_trial="", synthetic_case=None)
        err_buf = io.StringIO()
        with contextlib.redirect_stderr(err_buf):
            rc = stage5.run_pipeline(conflict_ns)
        self.assertEqual(rc, stage5.EXIT_ARG_ERROR)

        # 拒绝在离线预览传入 --port / --onnx / 冲突回放参数
        orig_cwd = os.getcwd()
        try:
            for argv in (
                ["--dry-run", "--port", "COM9"],
                ["--dry-run", "--onnx", "fake.onnx"],
                ["--dry-run", "--replay-trial", "some_dir", "--synthetic-case", "normal"],
            ):
                with self.subTest(rejected_argv=argv):
                    err_buf = io.StringIO()
                    with contextlib.redirect_stderr(err_buf):
                        rc = stage5.main(argv)
                    self.assertEqual(rc, stage5.EXIT_ARG_ERROR)
        finally:
            os.chdir(orig_cwd)
        self._assert_no_hardware_loaded()

    def test_execute_hard_blocked_before_any_init(self) -> None:
        orig_cwd = os.getcwd()
        try:
            for argv in (
                ["--execute"],
                ["--execute", "--port", "COM9", "--config", "nonexistent_cfg.yaml"],
                ["--execute", "--target", "block"],
            ):
                with self.subTest(argv=argv):
                    err_buf = io.StringIO()
                    with contextlib.redirect_stderr(err_buf):
                        rc = stage5.main(argv)
                    self.assertEqual(rc, stage5.EXIT_EXECUTE_BLOCKED)
                    self.assertIn("STAGE5 EXECUTE BLOCKED", err_buf.getvalue())
        finally:
            os.chdir(orig_cwd)
        self._assert_no_hardware_loaded()

    def test_offline_synthetic_preview_normal_and_negative_cases(self) -> None:
        parser = stage5.build_argparser()
        code, res = stage5.evaluate_offline_preview(parser.parse_args(["--dry-run"]))
        self.assertEqual(code, stage5.EXIT_OK)
        self.assertEqual(res["mode"], "dry_run_offline")
        self.assertEqual(res["status"], "success")
        self.assertFalse(res["hardware_touched"])
        self.assertFalse(res["real_execution_allowed"])
        self.assertEqual(res["feasible_count"], 1)
        np.testing.assert_allclose(res["surface_m"], [0.326, -0.002, 0.06], atol=1e-4, rtol=0)
        self.assertAlmostEqual(res["candidates"][0]["z_grasp_m"], 0.046, places=4)

        # CLI JSON 输出路径
        orig_cwd = os.getcwd()
        try:
            out_buf = io.StringIO()
            with contextlib.redirect_stdout(out_buf):
                rc = stage5.main(["--dry-run", "--json"])
            self.assertEqual(rc, stage5.EXIT_OK)
            parsed = json.loads(out_buf.getvalue())
            self.assertEqual(parsed["status"], "success")
            self.assertFalse(parsed["hardware_touched"])
            self.assertFalse(parsed["real_execution_allowed"])
        finally:
            os.chdir(orig_cwd)

        # 目标类别过滤未命中应明确失败
        code_miss, res_miss = stage5.evaluate_offline_preview(
            parser.parse_args(["--dry-run", "--target", "nonexistent_cls"])
        )
        self.assertEqual(code_miss, stage5.EXIT_PREVIEW_FAILED)
        self.assertEqual(res_miss["reason"], "no_target")

        # 全部负例均按 P1 门禁闭环拒绝且不碰硬件
        expected_negatives = {
            "no_depth": ("failed", "invalid_depth"),
            "no_pose": ("failed", "invalid_se3"),
            "no_target": ("failed", "no_target"),
            "operator": ("interrupted", "operator_interrupt"),
            "stale": ("failed", "stale"),
        }
        for case_name, (exp_status, exp_reason) in expected_negatives.items():
            with self.subTest(case=case_name):
                c_code, c_res = stage5.evaluate_offline_preview(
                    parser.parse_args(["--dry-run", "--synthetic-case", case_name])
                )
                self.assertEqual(c_code, stage5.EXIT_PREVIEW_FAILED)
                self.assertEqual(c_res["status"], exp_status)
                self.assertEqual(c_res["reason"], exp_reason)
                self.assertFalse(c_res["hardware_touched"])
        self._assert_no_hardware_loaded()

    def test_committed_p1_replay_trial_save_vis_and_uncommitted_reject(self) -> None:
        parser = stage5.build_argparser()
        cfg, arrays = verify_location_records.sample("normal")
        ev = verify_location_records.evaluate(cfg, arrays)
        event = dict(ev, trial_id="stage5_replay_001", duration_s=0.001)
        manifest = {
            "schema_version": 1,
            "experiment_id": "stage5_test",
            "run_id": "stage5_test_normal",
            "trial_id": "stage5_replay_001",
            "source": "synthetic",
        }
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            trial_ok = tmp_path / "trial_ok"
            location_record.write_trial(trial_ok, manifest, cfg, arrays, event)

            vis_path = tmp_path / "preview.png"
            code, res = stage5.evaluate_offline_preview(
                parser.parse_args(["--dry-run", "--replay-trial", str(trial_ok), "--save-vis", str(vis_path)])
            )
            self.assertEqual(code, stage5.EXIT_OK)
            self.assertEqual(res["status"], "success")
            self.assertEqual(res["feasible_count"], 1)
            self.assertFalse(res["hardware_touched"])
            self.assertTrue(vis_path.is_file())
            img = cv2.imdecode(np.frombuffer(vis_path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
            self.assertIsNotNone(img)
            self.assertEqual(img.shape, (72, 96, 3))

            # 未提交（缺 COMMITTED）目录必须拒绝
            trial_bad = tmp_path / "trial_bad"
            trial_bad.mkdir()
            bad_code, bad_res = stage5.evaluate_offline_preview(
                parser.parse_args(["--dry-run", "--replay-trial", str(trial_bad)])
            )
            self.assertEqual(bad_code, stage5.EXIT_PREVIEW_FAILED)
            self.assertEqual(bad_res["status"], "failed")
            self.assertEqual(bad_res["step"], "load_replay_trial")
        self._assert_no_hardware_loaded()

    def test_interrupt_zero_motion_and_restores_signal_handler(self) -> None:
        parser = stage5.build_argparser()
        orig_sigint = signal.getsignal(signal.SIGINT)
        abort_evt = threading.Event()
        abort_evt.set()

        code, res = stage5.evaluate_offline_preview(parser.parse_args(["--dry-run"]), abort_event=abort_evt)
        self.assertEqual(code, stage5.EXIT_PREVIEW_FAILED)
        self.assertEqual(res["status"], "interrupted")
        self.assertEqual(res["reason"], "operator_interrupt")
        self.assertFalse(res["hardware_touched"])
        self.assertIs(signal.getsignal(signal.SIGINT), orig_sigint)
        self._assert_no_hardware_loaded()

    def test_launcher_04_guards_conflicts_and_abbreviations(self) -> None:
        ps1_path = REPO_ROOT / "workspaces" / "launchers" / "run_task.ps1"
        text = ps1_path.read_text(encoding="utf-8-sig")
        match = re.search(r'"grasp-dry"\s*\{(?P<body>.*?)\n    \}\n    "zzz-check"', text, flags=re.S)
        self.assertIsNotNone(match, "未能定位 run_task.ps1 中的 grasp-dry (04) 分支")
        body = match.group("body")

        self.assertIn("^(--e|-e)", body)
        self.assertIn("exit 4", body)
        self.assertIn("^--p", body)
        self.assertIn("exit 2", body)
        self.assertIn("-ne '--dry-run'", body)
        self.assertIn("$LASTEXITCODE", body)
        self.assertIn("run_grasp_pipeline.py", body)
        self.assertNotIn("--execute", body)


if __name__ == "__main__":
    unittest.main(verbosity=2)
