"""
home_page.py — Alicia-M V5.1 极简流畅主页（按需启动仿真 / 直连真机 / 进入视觉课程）

设计原则：
    - 启动即进入轻量主页，不提前拉起 MuJoCo 或串口轮询（待机 ~0% CPU）；
    - 三张清爽功能卡片一键进入对应工作台；全页自适应高 DPI 屏幕，无花哨动效零卡顿。
"""

from __future__ import annotations

from typing import List, Optional

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)


class HomePageWidget(QWidget):
    """极简主页：三张大入口卡片（仿真 / 真机 / 课程教程）+ 底层标定状态摘要。"""

    enter_sim_requested = Signal()
    enter_real_requested = Signal(str)     # port, e.g. "COM9"
    enter_lesson_requested = Signal()
    enter_mit_calib_requested = Signal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)

        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QScrollArea.NoFrame)
        outer.addWidget(sc)

        inner = QWidget()
        sc.setWidget(inner)
        lay = QVBoxLayout(inner)
        lay.setContentsMargins(28, 24, 28, 24)
        lay.setSpacing(18)

        # 顶部标题与系统就绪状态
        title = QLabel("Alicia-M 实验室上位机 V5.1")
        title.setStyleSheet("font-size: 22px; font-weight: bold; color: #e6edf3;")
        title_row = QHBoxLayout()
        title_row.addWidget(title, 1)
        self.btn_experiment = QPushButton("＋ 新建离线实验")
        self.btn_experiment.setCheckable(True)
        self.btn_experiment.setObjectName("primaryBtn")
        title_row.addWidget(self.btn_experiment)
        lay.addLayout(title_row)

        from studio.ui_qt.experiment_panel import ExperimentPanel
        self.experiment_panel = ExperimentPanel(self)
        self.experiment_panel.hide()
        self.btn_experiment.toggled.connect(self.experiment_panel.setVisible)
        lay.addWidget(self.experiment_panel)

        sub = QLabel("简约流畅 · 单窗口零遮挡 · 按需启动防卡顿 · 全物理前馈 MIT 底层 + 课程视觉插件挂载")
        sub.setWordWrap(True)
        sub.setStyleSheet("font-size: 13px; color: #8b949e;")
        lay.addWidget(sub)

        self.readiness_lbl = QLabel("正在读取底层动力学与 MIT 标定状态...")
        self.readiness_lbl.setWordWrap(True)
        self.readiness_lbl.setStyleSheet(
            "background-color: #161b22; border: 1px solid #30363d; border-radius: 6px; "
            "padding: 8px 12px; color: #3fb950; font-size: 12px;"
        )
        lay.addWidget(self.readiness_lbl)

        # 核心三入口卡片（横向均分）
        cards_row = QHBoxLayout()
        cards_row.setSpacing(16)

        # 卡片 1：MuJoCo 仿真
        c_sim = self._make_card(
            "🧊 MuJoCo 仿真工作台",
            "按需启动 MuJoCo 3D 物理仿真与虚拟腕部/俯视相机，支持 MoveL/Arch 轨迹规划、3D 绿球拖动、压触热力图与路点顺序回放。",
            "进入仿真工作台",
            "primaryBtn",
        )
        self.btn_enter_sim = c_sim[1]
        self.btn_enter_sim.clicked.connect(self.enter_sim_requested.emit)
        cards_row.addWidget(c_sim[0], 1)

        # 卡片 2：真机控臂
        c_real, self.btn_enter_real, real_extra = self._make_card(
            "🦾 真机控制工作台",
            "直连 Alicia-M 实体臂 + 腕部 RealSense D405 + 60 点电子皮肤 + 1:1 数字孪生。自动加载 SysID 全物理前馈与 8 档 MIT 调度表。",
            "连接真机并进入",
            "successBtn",
            with_extra_box=True,
        )
        port_row = QHBoxLayout()
        port_row.addWidget(QLabel("从臂串口:"))
        self.home_port_cb = QComboBox()
        self.home_port_cb.setEditable(True)
        self.home_port_cb.addItem("COM9")
        self.home_port_cb.setCurrentText("COM9")
        port_row.addWidget(self.home_port_cb, 1)
        real_extra.addLayout(port_row)
        self.btn_enter_real.clicked.connect(
            lambda: self.enter_real_requested.emit(self.home_port_cb.currentText().strip() or "COM9")
        )
        cards_row.addWidget(c_real, 1)

        # 卡片 3：视觉课程与插件
        c_les = self._make_card(
            "📚 视觉教程与插件",
            "零冲突挂载 tutorials/my_courses/02a/02b/02c 等视觉标定脚本，后台异步渲染 60 FPS 不卡窗，支持代码热重载、手眼采样与同屏摆姿微调。",
            "进入视觉教程台",
            "primaryBtn",
        )
        self.btn_enter_lesson = c_les[1]
        self.btn_enter_lesson.clicked.connect(self.enter_lesson_requested.emit)
        cards_row.addWidget(c_les[0], 1)

        lay.addLayout(cards_row)

        # 底部快捷条
        foot = QHBoxLayout()
        foot.setSpacing(10)
        self.btn_enter_calib = QPushButton("⚙ 打开 MIT 动力学辨识 / 8 档调参 / 手眼标定")
        self.btn_enter_calib.clicked.connect(self.enter_mit_calib_requested.emit)
        foot.addWidget(self.btn_enter_calib)
        foot.addStretch(1)

        hint = QLabel("安全提示：任意页面按 Esc 均可立即触发急停锁位")
        hint.setStyleSheet("color: #8b949e; font-size: 11px;")
        foot.addWidget(hint)
        lay.addLayout(foot)
        lay.addStretch(1)

    def _make_card(
        self,
        title_text: str,
        desc_text: str,
        btn_text: str,
        btn_obj_name: str,
        with_extra_box: bool = False,
    ):
        card = QFrame()
        card.setObjectName("homeCard")
        v = QVBoxLayout(card)
        v.setContentsMargins(16, 16, 16, 16)
        v.setSpacing(10)

        t = QLabel(title_text)
        t.setStyleSheet("font-size: 15px; font-weight: bold; color: #e6edf3; background: transparent;")
        v.addWidget(t)

        d = QLabel(desc_text)
        d.setWordWrap(True)
        d.setStyleSheet("font-size: 12px; color: #8b949e; background: transparent; line-height: 1.4;")
        v.addWidget(d, 1)

        extra = QVBoxLayout()
        if with_extra_box:
            v.addLayout(extra)

        btn = QPushButton(btn_text)
        btn.setObjectName(btn_obj_name)
        btn.setMinimumHeight(34)
        v.addWidget(btn)

        if with_extra_box:
            return card, btn, extra
        return card, btn

    def set_ports(self, ports: List[str]) -> None:
        cur = self.home_port_cb.currentText().strip() or "COM9"
        self.home_port_cb.blockSignals(True)
        self.home_port_cb.clear()
        for p in ports:
            self.home_port_cb.addItem(p)
        if cur not in ports:
            self.home_port_cb.addItem(cur)
        self.home_port_cb.setCurrentText(cur)
        self.home_port_cb.blockSignals(False)

    def update_readiness(self, text: str, ok: bool = True) -> None:
        color = "#3fb950" if ok else "#d29922"
        self.readiness_lbl.setText(text)
        self.readiness_lbl.setStyleSheet(
            f"background-color: #161b22; border: 1px solid #30363d; border-radius: 6px; "
            f"padding: 8px 12px; color: {color}; font-size: 12px;"
        )
