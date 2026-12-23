"""Offscreen HomePageWidget integration. No main window, drivers or device enumeration."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from shared.env_guard import require_env

ROOT = Path(__file__).resolve().parents[3]


class StudioLauncher(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        require_env("msdk", task_name="Studio offline launcher")
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        from PySide6.QtWidgets import QApplication
        from PySide6.QtGui import QFontDatabase
        from studio.ui_qt.theme import DARK_STYLESHEET
        cls.app = QApplication.instance() or QApplication([])
        if sys.platform == "win32" and not QFontDatabase.families():
            for face in ("msyh.ttc", "msyhbd.ttc", "segoeui.ttf", "seguiemj.ttf"):
                QFontDatabase.addApplicationFont(str(Path(os.environ["WINDIR"]) / "Fonts" / face))
        cls.app.setStyleSheet(DARK_STYLESHEET)
        if cls.app.platformName() != "offscreen":
            raise RuntimeError("Run in a new offscreen process")
        cls.work = Path(tempfile.mkdtemp(prefix="studio_offline_", dir=ROOT / "runtime_logs"))
        print("Evidence", cls.work, flush=True)

    def setUp(self):
        from studio.ui_qt.home_page import HomePageWidget
        self.home = HomePageWidget()
        self.home.resize(995, 765)
        self.home.show()
        self.app.processEvents()
        self.panel = self.home.experiment_panel
        self.assertFalse(self.panel.isVisible())
        self.home.btn_experiment.click()
        self.app.processEvents()
        self.assertTrue(self.panel.isVisible())
        self.panel.parent_dir.setText(str(self.work))
        self.panel.name.setText(self._testMethodName)
        self.signals = []
        for signal in (self.home.enter_sim_requested, self.home.enter_real_requested,
                       self.home.enter_lesson_requested, self.home.enter_mit_calib_requested):
            signal.connect(lambda *args: self.signals.append(args))

    def tearDown(self):
        self.home.close()
        self.home.deleteLater()
        self.app.processEvents()
        self.assertFalse(self.signals)
        self.assertFalse({"alicia_m_sdk", "serial", "tactile_sdk", "pyrealsense2",
                          "studio.ui_qt.main_window"}.intersection(sys.modules))

    def run_click(self):
        from PySide6.QtCore import QEventLoop, QTimer
        p = self.panel
        loop = QEventLoop()
        timer = QTimer()
        timer.setSingleShot(True)
        timer.timeout.connect(loop.quit)
        timer.start(60000)
        p.proc.finished.connect(loop.quit)
        p.start.click()
        self.assertFalse(p.start.isEnabled())
        p.start.click()
        loop.exec()
        p.proc.finished.disconnect(loop.quit)
        self.assertTrue(timer.isActive(), "process timed out")
        self.assertTrue(p.start.isEnabled())
        return p.status.text()

    def test_demo(self):
        p = self.panel
        p.template.setCurrentIndex(2)
        self.assertFalse(p.profile.isVisible())
        self.assertTrue(p.source_mode.isVisible())
        msg = self.run_click()
        self.assertIn("已通过", msg)
        self.assertTrue(p.open_report.isVisible())
        m = json.loads((p.report.parent / "manifest.json").read_bytes())
        self.assertEqual(m["source"], "replay")
        self.assertEqual(len(list(p.report.parent.parent.iterdir())), 1)
        self.app.processEvents()
        self.assertTrue(self.home.grab().save(str(self.work / "home.png")))
        with patch("studio.ui_qt.experiment_panel.QDesktopServices.openUrl", return_value=True) as op:
            p.open_report.click()
            self.assertEqual(Path(op.call_args.args[0].toLocalFile()), p.report)
        self.assertIn("未覆盖", self.run_click())
        self.assertIsNone(p.report)

    def test_missing_source(self):
        p = self.panel
        p.template.setCurrentIndex(2)
        p.source_mode.setCurrentIndex(1)
        p.start.click()
        self.assertIn("有效记录", p.status.text())
        self.assertFalse(p.destination.exists())

    def test_external_and_mock(self):
        p = self.panel
        self.assertIn("已通过", self.run_click())
        run = p.report.parent
        p.template.setCurrentIndex(2)
        p.source_mode.setCurrentIndex(1)
        p.source.setText(str(run))
        p.name.setText("from_mock")
        self.assertIn("已通过", self.run_click())
        metrics = json.loads((p.report.parent / "metrics.json").read_bytes())
        self.assertEqual(metrics["actions"], 0)
        self.assertEqual(metrics["result"]["parent_run_id"], run.name)

    def test_incompatible_pinch(self):
        p = self.panel
        p.template.setCurrentIndex(1)
        p.profile.setCurrentIndex(1)
        self.assertIn("未通过", self.run_click())
        self.assertTrue(p.report.is_file())
        self.assertIn("arm requires", p.status.text())

    def test_invalid_name(self):
        p = self.panel
        p.name.setText("../escape")
        p.start.click()
        self.assertIn("名称", p.status.text())
        self.assertIsNone(p.destination)


if __name__ == "__main__":
    unittest.main(verbosity=2)
