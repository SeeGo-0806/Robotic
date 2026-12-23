"""
P0-03C 离线故障注入测试：V6 交互控制台退出清理、窗口关闭、命令线程未退出、持物拦截与清理容错
"""

from __future__ import annotations

import io
import sys
import threading
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock

ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
DEPLOY_DIR = Path(__file__).resolve().parent
for p in (ROBOTIC_ROOT, DEPLOY_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03C V6 退出清理测试")

import interactive_hover_console as v6
from robot_core import ExitReason, RobotPlatform


class TestV6ExitCleanup(unittest.TestCase):
    def _make_setup(self):
        bot = RobotPlatform.from_profile("mock_robot_dev.yaml")
        ok, _ = bot.connect(connect_cameras=True)
        self.assertTrue(ok)
        preview = v6.vision_requirements("wrist", dry_run=False, tactile_enabled=True, force=False)
        hub = Mock()
        hub.perception = Mock()
        hub.predictor = Mock()
        cv2_mod = Mock()
        state = {"quit": False, "gripper": 250.0}
        return bot, preview, hub, cv2_mod, state

    def test_01_window_close_with_low_gripper_never_auto_releases_or_parks(self) -> None:
        bot, preview, hub, cv2_mod, state = self._make_setup()
        bot.release = Mock(wraps=bot.release)
        bot.disconnect = Mock(wraps=bot.disconnect)
        buf = io.StringIO()
        with redirect_stdout(buf):
            res = v6.cleanup_v6_console(
                state=state,
                interrupted=threading.Event(),
                inhibit_exit_motion=threading.Event(),
                exit_reason=ExitReason.WINDOW_CLOSED,
                park_requested=False,
                dry_run=False,
                bot=bot,
                preview_req=preview,
                hub=hub,
                cv2_mod=cv2_mod,
            )
        bot.release.assert_not_called()
        bot.disconnect.assert_called_once_with(park_first=False)
        self.assertFalse(res["park_allowed"])
        self.assertFalse(res["confirmed_park_and_exit"])
        self.assertNotIn("✓ 已安全停泊并退出。", buf.getvalue())

    def test_02_holding_state_blocks_park_and_no_auto_release_or_fake_success(self) -> None:
        bot, preview, hub, cv2_mod, state = self._make_setup()
        bot.tactile.set_synthetic_contact(300.0, active_taxels=10)
        bot.release = Mock(wraps=bot.release)
        bot.disconnect = Mock(wraps=bot.disconnect)
        buf = io.StringIO()
        with redirect_stdout(buf):
            res = v6.cleanup_v6_console(
                state=state,
                interrupted=threading.Event(),
                inhibit_exit_motion=threading.Event(),
                exit_reason=ExitReason.USER_QUIT,
                park_requested=True,
                dry_run=False,
                bot=bot,
                preview_req=preview,
                hub=hub,
                cv2_mod=cv2_mod,
            )
        bot.release.assert_not_called()
        bot.disconnect.assert_called_once_with(park_first=False)
        self.assertFalse(res["park_allowed"])
        self.assertFalse(res["confirmed_park_and_exit"])
        self.assertNotIn("✓ 已安全停泊并退出。", buf.getvalue())

    def test_03_cmd_worker_blocked_inhibits_park_reports_incomplete_and_unblocks(self) -> None:
        bot, preview, hub, cv2_mod, state = self._make_setup()
        unblock = threading.Event()
        worker_thr = threading.Thread(target=lambda: unblock.wait(5.0), daemon=True)
        worker_thr.start()
        bot.disconnect = Mock(wraps=bot.disconnect)
        buf = io.StringIO()
        try:
            with redirect_stdout(buf):
                res = v6.cleanup_v6_console(
                    state=state,
                    interrupted=threading.Event(),
                    inhibit_exit_motion=threading.Event(),
                    exit_reason=ExitReason.USER_QUIT,
                    park_requested=True,
                    dry_run=False,
                    bot=bot,
                    preview_req=preview,
                    hub=hub,
                    cv2_mod=cv2_mod,
                    cmd_worker_thread=worker_thr,
                    worker_join_timeout_s=0.1,
                )
            self.assertIn("v6.cmd_worker", res["incomplete_handles"])
            self.assertFalse(res["park_allowed"])
            self.assertFalse(res["confirmed_park_and_exit"])
            bot.disconnect.assert_called_once_with(park_first=False)
            self.assertNotIn("✓ 已安全停泊并退出。", buf.getvalue())
        finally:
            unblock.set()
            worker_thr.join(timeout=2.0)
        self.assertFalse(worker_thr.is_alive())

    def test_04_early_cleanup_errors_never_skip_predictor_cv2_or_bot_disconnect(self) -> None:
        bot, preview, hub, cv2_mod, state = self._make_setup()
        hub.stop.side_effect = RuntimeError("hub stop boom")
        hub.perception.close.side_effect = RuntimeError("perception boom")
        cv2_mod.destroyAllWindows.side_effect = RuntimeError("cv2 boom")
        bot.disconnect = Mock(wraps=bot.disconnect)
        buf = io.StringIO()
        with redirect_stdout(buf):
            res = v6.cleanup_v6_console(
                state=state,
                interrupted=threading.Event(),
                inhibit_exit_motion=threading.Event(),
                exit_reason=ExitReason.USER_QUIT,
                park_requested=True,
                dry_run=False,
                bot=bot,
                preview_req=preview,
                hub=hub,
                cv2_mod=cv2_mod,
            )
        hub.predictor.close.assert_called_once()
        bot.disconnect.assert_called_once()
        self.assertEqual(len(res["cleanup_errors"]), 3)
        self.assertFalse(res["confirmed_park_and_exit"])
        self.assertNotIn("✓ 已安全停泊并退出。", buf.getvalue())

    def test_05_normal_confirmed_empty_user_quit_parks_and_prints_confirmed_banner(self) -> None:
        bot, preview, hub, cv2_mod, state = self._make_setup()
        bot.release = Mock(wraps=bot.release)
        bot.disconnect = Mock(wraps=bot.disconnect)
        buf = io.StringIO()
        with redirect_stdout(buf):
            res = v6.cleanup_v6_console(
                state=state,
                interrupted=threading.Event(),
                inhibit_exit_motion=threading.Event(),
                exit_reason=ExitReason.USER_QUIT,
                park_requested=True,
                dry_run=False,
                bot=bot,
                preview_req=preview,
                hub=hub,
                cv2_mod=cv2_mod,
            )
        bot.release.assert_not_called()
        bot.disconnect.assert_called_once_with(park_first=True)
        self.assertTrue(res["park_allowed"])
        self.assertTrue(res["confirmed_park_and_exit"])
        self.assertIn("✓ 已安全停泊并退出。", buf.getvalue())

    def test_06_c4_live_vision_worker_isolates_plugins_then_unblocks_once(self) -> None:
        bot, preview, _, cv2_mod, state = self._make_setup()
        hub = v6.VisionGraspHub(Mock(), Mock(), Mock(), {}, {}, Mock())
        unblock = threading.Event()
        vision_thr = threading.Thread(target=lambda: unblock.wait(5.0), daemon=True)
        vision_thr.start()
        hub._thread = vision_thr
        # 缩短 join 超时以加快测试
        orig_stop = hub.stop
        hub.stop = lambda: orig_stop(timeout_s=0.1)

        buf1 = io.StringIO()
        try:
            with redirect_stdout(buf1):
                r1 = v6.cleanup_v6_console(
                    state=state,
                    interrupted=threading.Event(),
                    inhibit_exit_motion=threading.Event(),
                    exit_reason=ExitReason.WINDOW_CLOSED,
                    park_requested=True,
                    dry_run=False,
                    bot=bot,
                    preview_req=preview,
                    hub=hub,
                    cv2_mod=cv2_mod,
                )
            self.assertIn("v6.vision_worker", r1["incomplete_handles"])
            self.assertFalse(r1["park_allowed"])
            self.assertFalse(r1["confirmed_park_and_exit"])
            hub.perception.close.assert_not_called()
            hub.predictor.close.assert_not_called()
            # 平台报告保留原始退出原因 WINDOW_CLOSED
            self.assertEqual(bot.last_shutdown_result.exit_reason, ExitReason.WINDOW_CLOSED)
            self.assertNotIn("✓ 已安全停泊并退出。", buf1.getvalue())
        finally:
            unblock.set()
            vision_thr.join(timeout=2.0)

        # 放行后再清理：视觉线程已退出，两个插件仅关闭一次
        r2 = v6.cleanup_v6_console(
            state=state,
            interrupted=threading.Event(),
            inhibit_exit_motion=threading.Event(),
            exit_reason=ExitReason.WINDOW_CLOSED,
            park_requested=False,
            dry_run=True,
            bot=bot,
            preview_req=preview,
            hub=hub,
            cv2_mod=cv2_mod,
        )
        self.assertEqual(r2["incomplete_handles"], [])
        self.assertEqual(hub.perception.close.call_count, 1)
        self.assertEqual(hub.predictor.close.call_count, 1)
        # 再次调用不重复关闭插件
        v6.cleanup_v6_console(
            state=state,
            interrupted=threading.Event(),
            inhibit_exit_motion=threading.Event(),
            exit_reason=ExitReason.WINDOW_CLOSED,
            park_requested=False,
            dry_run=True,
            bot=bot,
            preview_req=preview,
            hub=hub,
            cv2_mod=cv2_mod,
        )
        self.assertEqual(hub.perception.close.call_count, 1)
        self.assertEqual(hub.predictor.close.call_count, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
