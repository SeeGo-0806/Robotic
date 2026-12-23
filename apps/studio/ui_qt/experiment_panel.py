"""Inline offline launcher. Device and controller state never enter this widget."""
import json
from pathlib import Path
import re
import sys

from PySide6.QtCore import QProcess, QUrl, Qt
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QComboBox, QFileDialog, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QLineEdit, QPushButton, QVBoxLayout, QWidget,
)

ROOT = Path(__file__).resolve().parents[3]
CREATE = ROOT / "apps/experiments/create.py"


class ExperimentPanel(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("离线实验", parent)
        self.report = None
        self.destination = None
        self.proc = QProcess(self)
        self.proc.setProcessChannelMode(QProcess.MergedChannels)
        self.proc.setWorkingDirectory(str(ROOT))
        self.proc.finished.connect(self._finished)
        self.proc.errorOccurred.connect(self._error)
        box = QVBoxLayout(self)
        self.form = QWidget()
        grid = QGridLayout(self.form)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setColumnStretch(1, 2)
        grid.setColumnStretch(3, 1)
        self.name = QLineEdit()
        self.name.setPlaceholderText("英文名称，如 joint_demo")
        self.template = QComboBox()
        for label, key in (("通用关节 · Mock", "joint"), ("六轴夹爪 · Mock", "pinch"),
                           ("只读回放 · Replay", "replay")):
            self.template.addItem(label, key)
        self.profile = QComboBox()
        self.profile.addItem("六轴 · mock6", "mock6")
        self.profile.addItem("七轴 · mock7", "mock7")
        self.parent_dir = QLineEdit(str(ROOT / "projects"))
        self.source = QLineEdit()
        self.source.setPlaceholderText("选择含 manifest.json 的单次运行目录")
        self.source_mode = QComboBox()
        self.source_mode.addItem("内置合成观测", "demo")
        self.source_mode.addItem("已有运行目录", "external")
        self.source_button = QPushButton("选择记录")
        self.source_button.clicked.connect(lambda: self._choose(self.source))
        browse = QPushButton("选择目录")
        browse.clicked.connect(lambda: self._choose(self.parent_dir))
        grid.addWidget(QLabel("项目名称"), 0, 0)
        grid.addWidget(self.name, 0, 1)
        grid.addWidget(self.template, 0, 2)
        grid.addWidget(self.profile, 0, 3)
        grid.addWidget(self.source_mode, 0, 3)
        grid.addWidget(QLabel("保存到"), 1, 0)
        grid.addWidget(self.parent_dir, 1, 1, 1, 2)
        grid.addWidget(browse, 1, 3)
        self.source_label = QLabel("回放来源")
        grid.addWidget(self.source_label, 2, 0)
        grid.addWidget(self.source, 2, 1, 1, 2)
        grid.addWidget(self.source_button, 2, 3)
        box.addWidget(self.form)
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("color: #8b949e;")
        box.addWidget(self.hint)
        buttons = QHBoxLayout()
        self.status = QLabel()
        self.status.setTextFormat(Qt.PlainText)
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        buttons.addWidget(self.status, 1)
        self.open_report = QPushButton("打开报告")
        self.open_report.clicked.connect(self._open)
        self.open_report.hide()
        buttons.addWidget(self.open_report)
        self.start = QPushButton("创建并运行")
        self.start.setObjectName("primaryBtn")
        self.start.clicked.connect(self.launch)
        buttons.addWidget(self.start)
        box.addLayout(buttons)
        self.template.currentIndexChanged.connect(self._mode)
        self.source_mode.currentIndexChanged.connect(self._mode)
        for field in (self.name, self.source, self.parent_dir):
            field.textChanged.connect(self._reset)
        self.profile.currentIndexChanged.connect(self._reset)
        self._mode()

    def _choose(self, field):
        chosen = QFileDialog.getExistingDirectory(self, "选择目录", field.text() or str(ROOT))
        if chosen:
            field.setText(chosen)

    def _mode(self):
        replay = self.template.currentData() == "replay"
        external = replay and self.source_mode.currentData() == "external"
        self.profile.setVisible(not replay)
        self.source_mode.setVisible(replay)
        for field in (self.source, self.source_button, self.source_label):
            field.setVisible(external)
        self.hint.setText(
            "支持 P1 合成定位记录与 P2-03 成功 Mock 记录。只复制输入，不发送设备指令。" if external
            else "用内置合成深度图复算三维点，不访问相机或机械臂。" if replay
            else "夹爪模板仅适配六轴并联夹爪。只运行 Mock，不使用上位机连接。")
        self._reset()

    def _reset(self):
        self.status.clear()
        self.report = None
        self.open_report.hide()

    def _open(self):
        if self.report and not QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.report))):
            self.status.setText(f"请直接打开 {self.report}")

    def launch(self):
        if self.proc.state() != QProcess.NotRunning:
            return
        self._reset()
        name = self.name.text().strip()
        parent = Path(self.parent_dir.text().strip())
        if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,62}", name):
            self.status.setText("名称须以英文字母开头，仅可使用字母、数字、下划线和短横线。")
            return
        if not parent.is_absolute() or not parent.is_dir():
            self.status.setText("请选择已有的保存目录。")
            return
        self.destination = parent / name
        template = self.template.currentData()
        args = ["-I", "-B", "-X", "utf8", str(CREATE), str(self.destination), "--template", template]
        if template == "replay":
            if self.source_mode.currentData() == "external":
                src = Path(self.source.text().strip())
                if not src.is_absolute() or not src.is_dir():
                    self.status.setText("请选择有效记录目录，不会自动改用示例。")
                    return
                args.extend(["--source", str(src)])
        else:
            args.extend(["--profile", self.profile.currentData()])
        self.form.setEnabled(False)
        self.start.setEnabled(False)
        self.status.setText("正在创建并执行离线检查…")
        self.proc.start(sys.executable, args)

    def _error(self, error):
        if error == QProcess.FailedToStart:
            self.form.setEnabled(True)
            self.start.setEnabled(True)
            self.status.setText("启动失败 · " + self.proc.errorString())

    def _finished(self, code, exit_status):
        self.form.setEnabled(True)
        self.start.setEnabled(True)
        lines = bytes(self.proc.readAllStandardOutput()).decode("utf8", "replace").strip().splitlines()
        failure = lines[-1][-220:] if lines else "进程没有输出"
        try:
            folder = Path(next(s[4:] for s in lines if s.startswith("run="))).resolve()
            expected = (self.destination / "runtime_logs/runs").resolve()
            if folder.parent != expected or not re.fullmatch("[0-9a-f]{32}", folder.name):
                raise ValueError("报告目录不匹配")
            manifest = json.loads((folder / "manifest.json").read_bytes())
            report = folder / "report.md"
            if manifest["run_id"] != folder.name or not report.is_file():
                raise ValueError("运行记录不完整")
            self.report = report
            self.open_report.show()
            if code == 0 and exit_status == QProcess.NormalExit and manifest["status"] == "passed":
                self.status.setText(f"已通过 · {self.destination.name} · {manifest['source']}")
                return
            failure = manifest["error"] or "运行未通过"
        except StopIteration:
            if "Refusing to overwrite" in failure:
                failure = "目标目录已有内容，未覆盖。请更换项目名称。"
        except (KeyError, ValueError, OSError, TypeError) as exc:
            failure = str(exc)
        self.status.setText(f"未通过 · {failure}")
