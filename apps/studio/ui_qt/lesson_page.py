"""
lesson_page.py — 视觉课程与外部插件挂载工作台 (Vision Lesson & Plugin Runner)

核心布局（简约流畅，左大图 + 右精简联动）：
    - 左侧 (~66%)：
        * 插件工具栏：课程脚本下拉（自动扫描 my_examples/*.py 含 create_plugin）、🔄 热重载、
          📷 插件采样（02c 等支持时自动激活）、↩ 撤销、🧮 解算手眼；
        * 大画幅实时标注画布（后台线程异步运算，绝不拖卡主窗）；
        * 底部插件状态与性能指标条（耗时 ms + 插件 status_text）。
    - 右侧 (~34%, 独立滚动)：
        * 课程说明与步骤卡片；
        * 精简 6 轴联动摆姿微调（无需切回控臂台，边摆手腕姿态边采样）；
        * 300 DPI A4 标定板（ChArUco + ArUco/AprilTag + 100mm 校验尺）一键生成。
"""

from __future__ import annotations

from typing import Dict, List, Optional, Sequence

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from studio.calibration.lesson_plugin_runner import LessonPluginMeta
from studio.ui_qt.camera_widget import InteractiveCameraCanvas


class VisionLessonPageWidget(QWidget):
    """独立视觉教程页：异步插件画布 + 同屏联动机械臂微调与手眼采样。"""

    plugin_selected = Signal(str)          # "" 表示关闭插件，否则为 .py 绝对路径
    reload_requested = Signal()
    rescan_requested = Signal()
    capture_requested = Signal()
    undo_requested = Signal()
    solve_requested = Signal()
    jog_joint_requested = Signal(int, float)
    preset_pose_requested = Signal(str)    # "overhead" | "ready" | "home"
    gen_boards_requested = Signal()

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._metas: Dict[str, LessonPluginMeta] = {}

        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 4)
        root.setSpacing(6)

        # 顶部插件工具栏
        bar = QHBoxLayout()
        bar.setSpacing(6)
        bar.addWidget(QLabel("🧩 视觉课程插件:"))

        self.plugin_cb = QComboBox()
        self.plugin_cb.setMinimumWidth(220)
        self.plugin_cb.addItem("关闭插件 (原始腕部画面)", "")
        self.plugin_cb.currentIndexChanged.connect(self._on_cb_changed)
        bar.addWidget(self.plugin_cb, 1)

        self.rescan_btn = QPushButton("扫描")
        self.rescan_btn.setToolTip("重新扫描 C:\\Robotic\\tutorials\\my_courses\\*.py")
        self.rescan_btn.clicked.connect(self.rescan_requested.emit)
        bar.addWidget(self.rescan_btn)

        self.reload_btn = QPushButton("🔄 热重载")
        self.reload_btn.setToolTip("修改课程脚本保存后，点此无需重启上位机立即生效")
        self.reload_btn.clicked.connect(self.reload_requested.emit)
        bar.addWidget(self.reload_btn)

        self.capture_btn = QPushButton("📷 插件采样")
        self.capture_btn.setObjectName("successBtn")
        self.capture_btn.setEnabled(False)
        self.capture_btn.clicked.connect(self.capture_requested.emit)
        bar.addWidget(self.capture_btn)

        self.undo_btn = QPushButton("↩ 撤销")
        self.undo_btn.setVisible(False)
        self.undo_btn.clicked.connect(self.undo_requested.emit)
        bar.addWidget(self.undo_btn)

        self.solve_btn = QPushButton("🧮 4算法解算")
        self.solve_btn.setObjectName("primaryBtn")
        self.solve_btn.setVisible(False)
        self.solve_btn.clicked.connect(self.solve_requested.emit)
        bar.addWidget(self.solve_btn)

        root.addLayout(bar)

        # 主体左右分栏（左：大画幅实时画布；右：精简说明 + 联动摆姿微调）
        split = QSplitter(Qt.Horizontal)
        root.addWidget(split, 1)

        left_box = QWidget()
        l_lay = QVBoxLayout(left_box)
        l_lay.setContentsMargins(0, 0, 0, 0)
        l_lay.setSpacing(4)

        self.cam_canvas = InteractiveCameraCanvas("腕部 D405 / 课程插件实时画布")
        self.cam_canvas.setMinimumSize(360, 260)
        l_lay.addWidget(self.cam_canvas, 1)

        self.status_lbl = QLabel("提示：选择 tutorials/my_courses/02a、02b 或 02c 插件即可零冲突叠加实时算法标注")
        self.status_lbl.setWordWrap(True)
        self.status_lbl.setStyleSheet(
            "background-color: #161b22; border: 1px solid #30363d; border-radius: 4px; "
            "padding: 6px 8px; color: #79c0ff; font-size: 12px;"
        )
        l_lay.addWidget(self.status_lbl)

        self.metrics_lbl = QLabel("插件指标：待机")
        self.metrics_lbl.setWordWrap(True)
        self.metrics_lbl.setStyleSheet("color: #8b949e; font-family: Consolas, monospace; font-size: 11px;")
        l_lay.addWidget(self.metrics_lbl)
        split.addWidget(left_box)

        # 右侧滚动联动面板
        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QScrollArea.NoFrame)
        sc.setMinimumWidth(280)
        right_inner = QWidget()
        sc.setWidget(right_inner)
        r_lay = QVBoxLayout(right_inner)
        r_lay.setContentsMargins(4, 2, 4, 4)
        r_lay.setSpacing(8)

        # 1. 课程说明卡片
        gb_doc = QGroupBox("1. 当前课程说明")
        gd = QVBoxLayout(gb_doc)
        self.doc_lbl = QLabel(
            "• 02a：D405 内参、畸变系数与像素→3D反投影验证\n"
            "• 02b：ChArUco / ArUco / AprilTag 6-DoF PnP 位姿识别\n"
            "• 02c：眼在手上多姿态采样（8~12 组）+ 4 算法手眼标定\n\n"
            "所有插件在后台独立线程只读运行，复用上位机 D405 与机械臂位姿，不抢占串口、不卡界面。"
        )
        self.doc_lbl.setWordWrap(True)
        self.doc_lbl.setStyleSheet("color: #c9d1d9; font-size: 11px;")
        gd.addWidget(self.doc_lbl)
        r_lay.addWidget(gb_doc)

        # 2. 同屏精简摆姿联动
        gb_jog = QGroupBox("2. 同屏摆姿微调（手眼标定专用）")
        gj = QVBoxLayout(gb_jog)
        gj.setSpacing(5)

        self.link6_pose_lbl = QLabel("link6 位姿: 等待连接...")
        self.link6_pose_lbl.setWordWrap(True)
        self.link6_pose_lbl.setStyleSheet("color: #79c0ff; font-family: Consolas, monospace; font-size: 11px;")
        gj.addWidget(self.link6_pose_lbl)

        jgrid = QGridLayout()
        jgrid.setSpacing(4)
        self.joint_val_lbls: List[QLabel] = []
        jnames = ["J1 底座", "J2 大臂", "J3 小臂", "J4 腕旋", "J5 腕俯", "J6 腕转"]
        for i in range(6):
            jgrid.addWidget(QLabel(jnames[i]), i, 0)
            bm = QPushButton("- 5°")
            bm.setFixedHeight(24)
            bm.clicked.connect(lambda _c=False, idx=i: self.jog_joint_requested.emit(idx, -5.0))
            jgrid.addWidget(bm, i, 1)

            vl = QLabel("0.0°")
            vl.setAlignment(Qt.AlignCenter)
            vl.setStyleSheet("font-family: Consolas, monospace;")
            jgrid.addWidget(vl, i, 2)
            self.joint_val_lbls.append(vl)

            bp = QPushButton("+ 5°")
            bp.setFixedHeight(24)
            bp.clicked.connect(lambda _c=False, idx=i: self.jog_joint_requested.emit(idx, +5.0))
            jgrid.addWidget(bp, i, 3)
        gj.addLayout(jgrid)

        prow = QHBoxLayout()
        b_ov = QPushButton("俯视标定")
        b_ov.clicked.connect(lambda: self.preset_pose_requested.emit("overhead"))
        b_rd = QPushButton("悬停预备")
        b_rd.clicked.connect(lambda: self.preset_pose_requested.emit("ready"))
        b_hm = QPushButton("安全回零")
        b_hm.clicked.connect(lambda: self.preset_pose_requested.emit("home"))
        for b in (b_ov, b_rd, b_hm):
            prow.addWidget(b)
        gj.addLayout(prow)

        khint = QLabel("提示：本页同样支持键盘 Q/A..Y/H 按主控步长微调，Esc 随时急停")
        khint.setWordWrap(True)
        khint.setStyleSheet("color: #8b949e; font-size: 10px;")
        gj.addWidget(khint)
        r_lay.addWidget(gb_jog)

        # 3. 标定板生成快捷工具
        gb_tool = QGroupBox("3. 标定板快捷工具")
        gt = QVBoxLayout(gb_tool)
        self.gen_board_btn = QPushButton("🖨 生成 300 DPI A4 标定板 (PDF + PNG)")
        self.gen_board_btn.clicked.connect(self.gen_boards_requested.emit)
        gt.addWidget(self.gen_board_btn)
        self.board_hint_lbl = QLabel("输出至 hardware/calibration/，底部自带 100.0 mm 实体校验标尺")
        self.board_hint_lbl.setWordWrap(True)
        self.board_hint_lbl.setStyleSheet("color: #8b949e; font-size: 11px;")
        gt.addWidget(self.board_hint_lbl)
        r_lay.addWidget(gb_tool)
        r_lay.addStretch(1)

        split.addWidget(sc)
        split.setSizes([720, 340])

    def set_available_plugins(self, metas: List[LessonPluginMeta]) -> None:
        cur_path = str(self.plugin_cb.currentData() or "")
        self._metas = {str(m.file_path): m for m in metas}
        self.plugin_cb.blockSignals(True)
        self.plugin_cb.clear()
        self.plugin_cb.addItem("关闭插件 (原始腕部画面)", "")
        sel_idx = 0
        for idx, m in enumerate(metas, start=1):
            pstr = str(m.file_path)
            self.plugin_cb.addItem(f"{m.module_stem}.py", pstr)
            if pstr == cur_path:
                sel_idx = idx
        self.plugin_cb.setCurrentIndex(sel_idx)
        self.plugin_cb.blockSignals(False)

    def _on_cb_changed(self, _idx: int) -> None:
        path_str = str(self.plugin_cb.currentData() or "")
        meta = self._metas.get(path_str)
        if meta is not None:
            self.doc_lbl.setText(meta.doc_summary)
        else:
            self.doc_lbl.setText(
                "• 02a：D405 内参、畸变系数与像素→3D反投影验证\n"
                "• 02b：ChArUco / ArUco / AprilTag 6-DoF PnP 位姿识别\n"
                "• 02c：眼在手上多姿态采样（8~12 组）+ 4 算法手眼标定"
            )
        self.plugin_selected.emit(path_str)

    def set_plugin_capabilities(self, has_capture: bool, has_samples: bool) -> None:
        self.capture_btn.setEnabled(bool(has_capture))
        self.undo_btn.setVisible(bool(has_samples))
        self.solve_btn.setVisible(bool(has_samples))

    def update_status(self, status_text: str, proc_ms: float = 0.0, metrics: Optional[Dict] = None, is_error: bool = False) -> None:
        color = "#f85149" if is_error else "#79c0ff"
        self.status_lbl.setText(status_text)
        self.status_lbl.setStyleSheet(
            f"background-color: #161b22; border: 1px solid #30363d; border-radius: 4px; "
            f"padding: 6px 8px; color: {color}; font-size: 12px;"
        )
        parts = []
        if proc_ms > 0.0:
            parts.append(f"异步耗时 {proc_ms:.1f} ms")
        if metrics:
            for k, v in metrics.items():
                if k in ("T_cam_target", "rvec", "tvec") or hasattr(v, "shape"):
                    continue
                if isinstance(v, float):
                    parts.append(f"{k}={v:.3f}")
                elif isinstance(v, (int, str, bool)):
                    parts.append(f"{k}={v}")
                if len(parts) >= 6:
                    break
        self.metrics_lbl.setText(" | ".join(parts) if parts else "插件指标：运行中")

    def update_robot_readout(self, angles_deg: Sequence[float], link6_pos: Sequence[float], tool_rpy: Sequence[float]) -> None:
        for i in range(min(6, len(angles_deg))):
            self.joint_val_lbls[i].setText(f"{angles_deg[i]:+.1f}°")
        self.link6_pose_lbl.setText(
            f"link6: ({link6_pos[0]:+.3f}, {link6_pos[1]:+.3f}, {link6_pos[2]:+.3f}) m | "
            f"RPY=({tool_rpy[0]:+.0f}, {tool_rpy[1]:+.0f}, {tool_rpy[2]:+.0f})°"
        )
