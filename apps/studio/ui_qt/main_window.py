"""
main_window.py — Alicia-M v1.2 实验室工程上位机 V4.1（极简主控 + 丝滑 MIT + 键盘微调 + 独立高级弹窗）

V4.1 关键体验重构：
    1. 极简双栏主界面：右侧仅保留 1 个干净主控区（使能/速度 + 6关节&夹爪[支持键盘步进] + 「移动到标记点」+ 路点表）；
       MIT 逐关节精调、实时波形、FK 核验、ChArUco 手眼标定与多视角巡检全部收纳至顶部「⚙ 高级/标定」弹窗。
    2. 极简可变工作区工作流：顶部只留「工作区下拉切换」+「划定工作区」（拖框或一键识别当前视野工作面），
       建好即自动激活并静默约束所有微调与移动操作在安全范围内。
    3. 混合直觉键盘微调（步长可调）：支持关节步进 (0.5°/1°/2°/5°) 与末端 XYZ 步进 (2/5/10mm) 切换；
       1~6 选轴 + ↑/↓ 或 Q/A..Y/H 直接点动，[ / ] 开合夹爪，输入框聚焦自动屏蔽防误触。
    4. 修复跨线程路点回放：真机通过 Qt Signal 通知主线程连续衔接，仿真监听真实到位标志，一键连贯走完全部路点！
    5. 3D 绿球默认锁定当前姿态（零突跳）且与控制板微调 100% 双向兼容；夹爪单独控制锁存目标角彻底杜绝 -Z 下坠。
"""

from __future__ import annotations

import datetime
import json
import multiprocessing as mp
import queue
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QGuiApplication, QKeyEvent, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QSpinBox,
    QSplitter,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from studio.calibration.dynamics_sysid import (
    DynamicsProfileManager,
    DynamicsSysIDRunner,
    SysIDReport,
)
from studio.calibration.hand_eye import (
    CV_TO_MUJOCO_CAM,
    T_LINK6_TOOL0,
    HandEyeCalibrator,
    fit_table_height_from_depth,
    generate_charuco_board_png,
    load_wrist_extrinsic_cv,
    make_T,
    rot_to_rpy_deg,
    rpy_deg_to_rot,
    save_wrist_extrinsic_cv,
)
from studio.calibration.kinematics_verifier import KinematicsVerifier
from studio.calibration.lesson_plugin_runner import AsyncVisionPluginRunner
from studio.calibration.mit_autotuner import (
    MitAutoTuner,
    SmoothnessBenchmarkReport,
    SpeedBandCalibResult,
)
from studio.calibration.workspace_manager import (
    DEFAULT_SCAN_POSES_DEG,
    WorkspaceManager,
    WorkspaceZone,
    transform_points,
)
from studio.core.safety_guard import SafetyGuard
from robot_core.safety_guard import finite_vector
from robot_core.safety_config import finite_number
from studio.core.trajectory_planner import VALID_MODES, TrajectoryPlanner
from studio.drivers.real_robot_worker import RealRobotController
from studio.drivers.realsense_d405 import (
    CameraIntrinsics,
    D405FramePacket,
    RealSenseD405Worker,
    unproject_pixel_to_cam_cv,
)
from studio.drivers.tactile_driver import TactileDriverWorker, list_serial_ports
from studio.sim.scene_builder import build_workbench_model
from studio.sim.sim_workers import d405_render_worker, mujoco_sim_worker, unproject_pixel_to_world
from studio.tactile.finger_tactile import AliciaMFingerTactileMapper
from studio.tactile.gripper_force_ctrl import TactileFeatures, extract_features_from_real_60pt
from studio.ui_qt.advanced_dialog import AdvancedSettingsDialog
from studio.ui_qt.camera_widget import InteractiveCameraCanvas
from studio.ui_qt.home_page import HomePageWidget
from studio.ui_qt.lesson_page import VisionLessonPageWidget
from studio.ui_qt.tactile_widget import TactileHeatmapWidget
from studio.ui_qt.theme import DARK_STYLESHEET


PAGE_HOME = 0
PAGE_WORKBENCH = 1
PAGE_LESSON = 2
PAGE_CALIB = 3


CAM_MODE_OPTIONS = [
    ("腕部 + 俯视双 RGB (仿真)", "dual_rgb"),
    ("腕部 D405 (RGB + 深度)", "wrist_rgbd"),
    ("工作台俯视 (RGB + 深度)", "overhead_rgbd"),
]

# 直接点动键位映射: key -> (joint_idx, sign)
DIRECT_JOINT_KEYS = {
    Qt.Key_Q: (0, +1.0), Qt.Key_A: (0, -1.0),
    Qt.Key_W: (1, +1.0), Qt.Key_S: (1, -1.0),
    Qt.Key_E: (2, +1.0), Qt.Key_D: (2, -1.0),
    Qt.Key_R: (3, +1.0), Qt.Key_F: (3, -1.0),
    Qt.Key_T: (4, +1.0), Qt.Key_G: (4, -1.0),
    Qt.Key_Y: (5, +1.0), Qt.Key_H: (5, -1.0),
}


class AliciaStudioV4Window(QMainWindow):
    """Alicia-M v1.2 V4.1 极简工程上位机主窗体。"""

    # 跨线程安全信号（彻底修复后台线程调 QTimer 失效导致路点回放卡住的问题！）
    sig_real_traj_done = Signal(bool)
    sig_band_calib_progress = Signal(str, object)
    sig_band_saved = Signal(str, float, object, object, float)
    sig_band_calib_done = Signal(object)
    sig_bench_progress = Signal(str)
    sig_bench_done = Signal(object)
    sig_sysid_progress = Signal(str)
    sig_sysid_done = Signal(object)
    sig_tactile_probe_done = Signal(object)
    sig_scan_progress = Signal(str)
    sig_scan_done = Signal(object, str)

    def __init__(self, launch_viewer: bool = True, enable_d405_sim: bool = True) -> None:
        super().__init__()
        self.setWindowTitle("Alicia-M 实验室上位机 V5.1 — 简约流畅单窗 / 真机与仿真 / 视觉课程插件")
        # 高 DPI 笔记本自适应窗口尺寸（杜绝窗口拖出屏幕或半屏裁切！）
        screen = QGuiApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            w_init = min(1360, max(880, avail.width() - 36))
            h_init = min(820, max(580, avail.height() - 48))
            self.resize(w_init, h_init)
            self.move(
                avail.x() + max(0, (avail.width() - w_init) // 2),
                avail.y() + max(0, (avail.height() - h_init) // 2),
            )
        else:
            self.resize(1240, 740)
        self.setMinimumSize(860, 560)

        self.safety = SafetyGuard.load()
        self.ws_mgr = WorkspaceManager()
        self.tactile_mapper = AliciaMFingerTactileMapper(resolution_mm=0.5)
        self.T_link6_cam_cv = load_wrist_extrinsic_cv()
        self.hand_eye = HandEyeCalibrator()
        self.dyn_mgr = DynamicsProfileManager()
        self.sysid_runner = DynamicsSysIDRunner(self.safety, self.dyn_mgr)
        self.autotuner = MitAutoTuner(self.safety)
        self.plugin_runner = AsyncVisionPluginRunner()

        # 硬件驱动
        self.real_ctrl = RealRobotController(self.safety)
        self.d405_worker = RealSenseD405Worker()
        self.tactile_worker = TactileDriverWorker()

        # 本地轻量化 FK 与路径规划
        self._fk_model, self._fk_data = build_workbench_model()
        self._real_planner = TrajectoryPlanner(self._fk_model, self.safety)
        self._kin_verifier = KinematicsVerifier(self._fk_model, self._fk_data)

        # MuJoCo 仿真 & 数字孪生进程
        ctx = mp.get_context("spawn")
        self.cmd_q: mp.Queue = ctx.Queue(maxsize=48)
        self._pending_sim_workspace = None
        self._latest_sim_workspace = None
        self.state_q: mp.Queue = ctx.Queue(maxsize=2)
        self.d405_qpos_q: mp.Queue = ctx.Queue(maxsize=2)
        self.d405_img_q: mp.Queue = ctx.Queue(maxsize=2)
        self.stop_evt: mp.Event = ctx.Event()
        self._sim_proc: Optional[mp.Process] = None
        self._d405_sim_proc: Optional[mp.Process] = None
        self._launch_viewer = launch_viewer
        self._enable_d405_sim = enable_d405_sim

        # 状态缓存
        self.is_real_mode = False
        self.is_enabled = True
        self.ctrl_mode = "MIT"
        self._closing = False
        self._updating_sliders = False
        self._slider_dragging = False
        self._roi_select_mode = False
        self._selected_jog_joint = 0     # 键盘当前选中关节 0..5
        self._ui_alert_override: Optional[Tuple[float, Dict[str, Any]]] = None

        self.latest_angles_deg = [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]
        self.latest_target_deg = list(self.latest_angles_deg)
        self.latest_gripper = 1000.0
        self.latest_tool_pos = [0.35, 0.0, 0.21]
        self.latest_grasp_pos = [0.33, 0.0, 0.23]
        self.latest_tool_rpy = [0.0, 40.0, 0.0]
        self.latest_link6_T = np.eye(4, dtype=np.float64)
        self.latest_torques_nm = [0.0] * 6
        self.latest_temps_c = [0.0] * 7
        self.latest_left_contacts: List[Tuple[float, float, float]] = []
        self.latest_right_contacts: List[Tuple[float, float, float]] = []
        self.latest_traj_busy = False
        self.latest_sim_cam_payload: Optional[Dict[str, Any]] = None
        self.latest_real_d405: Optional[D405FramePacket] = None
        self._latest_aruco_overlays: List[Dict[str, Any]] = []
        self._latest_picked_left: Optional[Tuple[float, float, str]] = None

        # 路点与全序回放状态
        self.waypoints: List[Dict[str, Any]] = []
        self._replay_active = False
        self._replay_idx = 0
        self._sim_replay_waiting = False
        self._sim_replay_t0 = 0.0

        self._sim_started = False
        self._real_workspace_fault = ""
        self._pending_real_workspace = None
        self._workspace_fault = ""
        self._pending_workspace_op: Optional[Dict[str, Any]] = None
        self._selected_workspace_id = ""
        self._active_workspace_id = ""
        self._last_banner_level = ""
        self._last_banner_text = ""
        self._last_real_d405_ts = -1.0
        self._last_plugin_seq = -1
        self._last_sync_angles: Optional[List[float]] = None
        self._last_sync_grip: float = -1.0
        self._last_force_lbl_text = ""
        self._last_force_lbl_state = ""

        # 将实时 60 点压触特征源接入真机控制器（供 50 Hz 连续自适应力控与搬运防滑闭环实时消费）
        self.real_ctrl.attach_tactile_source(self._read_real_tactile_features)

        # 复用高级/标定组件并直接嵌入单窗「⚙ MIT/标定」页（告别浮窗遮挡与拖出屏幕）
        self.adv_dialog = AdvancedSettingsDialog(self.safety, self.T_link6_cam_cv, self)
        self.adv_dialog.refresh_sysid_status(self.real_ctrl.get_dynamics_profile())
        self.home_page = HomePageWidget(self)
        self.lesson_page = VisionLessonPageWidget(self)

        self._build_ui()
        self._bind_signals()
        self._refresh_serial_ports()
        self._refresh_workspace_ui(apply_active=True)
        self._refresh_home_readiness()
        self._on_rescan_lesson_plugins()
        self._highlight_selected_joint(0)
        self._switch_page(PAGE_HOME)

        # 全局 Esc 急停（任意页面与输入框内均可立即触发）
        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self._on_estop)

        self._poll_timer = QTimer(self)
        self._poll_timer.timeout.connect(self._on_poll_tick)
        self._poll_timer.start(50)

    # ==================================================================
    # 1. 简约流畅单窗口 + 左侧导航架构构建
    # ==================================================================
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root_lay = QVBoxLayout(central)
        root_lay.setContentsMargins(4, 4, 4, 4)
        root_lay.setSpacing(4)

        # --- 顶部紧凑安全栏（全页面共享，自动适应窄屏防裁切） ---
        top_bar = QWidget()
        top_bar.setObjectName("topSafetyBar")
        top_lay = QHBoxLayout(top_bar)
        top_lay.setContentsMargins(8, 4, 8, 4)
        top_lay.setSpacing(6)
        self.top_bar = top_bar

        self.safety_lbl = QLabel("🛡 安全正常")
        self.safety_lbl.setMinimumWidth(140)
        self.safety_lbl.setStyleSheet("font-weight: bold; font-size: 12px; color: #ffffff; background: transparent;")
        top_lay.addWidget(self.safety_lbl, 2)

        self.top_ws_combo = QComboBox()
        self.top_ws_combo.setMinimumWidth(110)
        self.top_ws_combo.setMaximumWidth(180)
        top_lay.addWidget(self.top_ws_combo)

        self.define_ws_btn = QPushButton("划定区 ▾")
        self.define_ws_btn.setObjectName("primaryBtn")
        ws_menu = QMenu(self)
        self.act_ws_box = ws_menu.addAction("🖍 在腕部画面拖框划定")
        self.act_ws_auto = ws_menu.addAction("✨ 自动识别当前视野工作面")
        self.act_ws_retry = ws_menu.addAction("↻ 重试待生效工作区")
        self.act_ws_retry.setEnabled(False)
        self.define_ws_btn.setMenu(ws_menu)
        top_lay.addWidget(self.define_ws_btn)

        self.retry_ws_btn = QPushButton("↻ 重试工作区")
        self.retry_ws_btn.setObjectName("warnBtn")
        self.retry_ws_btn.setVisible(False)
        self.retry_ws_btn.setEnabled(False)
        top_lay.addWidget(self.retry_ws_btn)

        self.conn_mode_cb = QComboBox()
        self.conn_mode_cb.addItems(["MuJoCo 仿真", "真机 SDK"])
        self.conn_mode_cb.setMaximumWidth(110)
        top_lay.addWidget(self.conn_mode_cb)

        self.port_cb = QComboBox()
        self.port_cb.setEditable(True)
        self.port_cb.setFixedWidth(72)
        self.port_cb.setCurrentText("COM9")
        top_lay.addWidget(self.port_cb)

        self.connect_btn = QPushButton("连接/切换")
        self.connect_btn.setObjectName("primaryBtn")
        top_lay.addWidget(self.connect_btn)

        self.adv_btn = QPushButton("⚙ MIT/标定")
        top_lay.addWidget(self.adv_btn)

        self.estop_btn = QPushButton("🛑 急停")
        self.estop_btn.setObjectName("dangerBtn")
        self.estop_btn.setFixedHeight(28)
        top_lay.addWidget(self.estop_btn)

        self._set_safety_banner("ok", "安全正常 | 主页待机中（按需启动仿真或真机）")
        root_lay.addWidget(top_bar)

        # --- 主体：左侧极简导航栏 + 右侧多页栈 (QStackedWidget) ---
        body_row = QHBoxLayout()
        body_row.setContentsMargins(0, 0, 0, 0)
        body_row.setSpacing(4)
        root_lay.addLayout(body_row, 1)

        nav_rail = QWidget()
        nav_rail.setObjectName("leftNavRail")
        nav_rail.setFixedWidth(112)
        nav_lay = QVBoxLayout(nav_rail)
        nav_lay.setContentsMargins(0, 8, 0, 8)
        nav_lay.setSpacing(2)

        self._nav_group = QButtonGroup(self)
        self._nav_group.setExclusive(True)
        self._nav_btns: List[QPushButton] = []
        nav_items = [
            (PAGE_HOME, "🏠 主页"),
            (PAGE_WORKBENCH, "🎮 控臂台"),
            (PAGE_LESSON, "📚 视觉教程"),
            (PAGE_CALIB, "⚙ MIT/标定"),
        ]
        for pid, text in nav_items:
            b = QPushButton(text)
            b.setObjectName("navBtn")
            b.setCheckable(True)
            b.clicked.connect(lambda _c=False, idx=pid: self._switch_page(idx))
            self._nav_group.addButton(b, pid)
            self._nav_btns.append(b)
            nav_lay.addWidget(b)

        nav_lay.addStretch(1)
        self.nav_mode_lbl = QLabel("待机中\n按需启动")
        self.nav_mode_lbl.setAlignment(Qt.AlignCenter)
        self.nav_mode_lbl.setStyleSheet("color: #8b949e; font-size: 11px; padding: 6px; background: transparent;")
        nav_lay.addWidget(self.nav_mode_lbl)
        body_row.addWidget(nav_rail)

        # 4 页堆叠容器
        self.page_stack = QStackedWidget()
        body_row.addWidget(self.page_stack, 1)

        # Page 0: 主页
        self.page_stack.addWidget(self.home_page)

        # Page 1: 控臂工作台（左：双画幅视觉+压触；右：单栏滚动主控）
        workbench_page = QWidget()
        wb_lay = QVBoxLayout(workbench_page)
        wb_lay.setContentsMargins(0, 0, 0, 0)
        main_split = QSplitter(Qt.Horizontal)
        wb_lay.addWidget(main_split, 1)

        left_split = QSplitter(Qt.Vertical)
        main_split.addWidget(left_split)

        cam_panel = QWidget()
        cam_lay = QVBoxLayout(cam_panel)
        cam_lay.setContentsMargins(0, 0, 0, 0)
        cam_lay.setSpacing(4)

        cam_bar = QHBoxLayout()
        cam_bar.setSpacing(6)
        self.sim_cam_cb = QComboBox()
        for lbl, _ in CAM_MODE_OPTIONS:
            self.sim_cam_cb.addItem(lbl)
        cam_bar.addWidget(self.sim_cam_cb)

        self.d405_reconnect_btn = QPushButton("重连 D405")
        self.d405_reconnect_btn.setVisible(False)
        cam_bar.addWidget(self.d405_reconnect_btn)

        self.cancel_roi_btn = QPushButton("退出框选")
        self.cancel_roi_btn.setObjectName("warnBtn")
        self.cancel_roi_btn.setVisible(False)
        cam_bar.addWidget(self.cancel_roi_btn)

        self.pick_info_lbl = QLabel("左键点选画面拾取 XYZ | 双击直接移动")
        self.pick_info_lbl.setStyleSheet("color: #79c0ff;")
        cam_bar.addWidget(self.pick_info_lbl, 1)
        cam_lay.addLayout(cam_bar)

        cam_row = QHBoxLayout()
        cam_row.setSpacing(6)
        self.left_cam = InteractiveCameraCanvas("腕部 D405 — 彩色图")
        self.right_cam = InteractiveCameraCanvas("工作台俯视 / 对齐深度图")
        cam_row.addWidget(self.left_cam, 1)
        cam_row.addWidget(self.right_cam, 1)
        cam_lay.addLayout(cam_row, 1)
        left_split.addWidget(cam_panel)

        self.tactile_widget = TactileHeatmapWidget(self.tactile_mapper)
        left_split.addWidget(self.tactile_widget)
        left_split.setSizes([460, 220])

        right_inner = self._build_clean_control_panel()
        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QScrollArea.NoFrame)
        sc.setMinimumWidth(340)
        sc.setWidget(right_inner)
        main_split.addWidget(sc)
        main_split.setSizes([760, 400])
        self.page_stack.addWidget(workbench_page)

        # Page 2: 视觉教程与外部插件台
        self.page_stack.addWidget(self.lesson_page)

        # Page 3: MIT 与标定页（直接内嵌 adv_dialog.tabs，全页自适应无浮窗裁切！）
        calib_page = QWidget()
        cp_lay = QVBoxLayout(calib_page)
        cp_lay.setContentsMargins(2, 2, 2, 2)
        cp_lay.addWidget(self.adv_dialog.tabs, 1)
        self.page_stack.addWidget(calib_page)

        self.statusBar().showMessage("V5.1 简约流畅版就绪 | 主页按需启动零空转，Esc 随时急停")

    def _build_clean_control_panel(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(6, 4, 6, 6)
        lay.setSpacing(8)

        # 1. 基础状态与模式
        gb1 = QGroupBox("1. 状态与模式")
        g1 = QGridLayout(gb1)
        g1.setSpacing(6)

        self.enable_btn = QPushButton("● 已使能 (绿灯)")
        self.enable_btn.setObjectName("successBtn")
        g1.addWidget(self.enable_btn, 0, 0)

        self.mode_btn = QPushButton("模式: MIT")
        g1.addWidget(self.mode_btn, 0, 1)

        self.reset_obj_btn = QPushButton("重置仿真物体")
        g1.addWidget(self.reset_obj_btn, 0, 2)

        g1.addWidget(QLabel("速度:"), 1, 0)
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(5, 100)
        self.speed_slider.setValue(30)
        g1.addWidget(self.speed_slider, 1, 1)
        self.speed_lbl = QLabel("30")
        g1.addWidget(self.speed_lbl, 1, 2)

        self.mocap_chk = QCheckBox("3D 绿球拖动 (锁当前姿态 · 与控制板共存)")
        g1.addWidget(self.mocap_chk, 2, 0, 1, 3)
        lay.addWidget(gb1)

        # 2. 关节与夹爪微调（鼠标 + 混合直觉键盘步进）
        gb2 = QGroupBox("2. 关节与夹爪操控（鼠标 + 键盘可调步长）")
        g2 = QVBoxLayout(gb2)
        g2.setSpacing(5)

        self.pose_readout_lbl = QLabel("当前位置: 初始化中...")
        self.pose_readout_lbl.setStyleSheet("color: #79c0ff; font-family: Consolas, monospace; font-size: 11px;")
        g2.addWidget(self.pose_readout_lbl)

        # 键盘步进设置栏
        kb_row = QHBoxLayout()
        kb_row.setSpacing(6)
        self.jog_mode_cb = QComboBox()
        self.jog_mode_cb.addItems(["键盘: 关节步进", "键盘: XYZ 步进"])
        kb_row.addWidget(self.jog_mode_cb)

        kb_row.addWidget(QLabel("步长:"))
        self.jog_step_cb = QComboBox()
        self.jog_step_cb.addItems(["0.5°", "1.0°", "2.0°", "5.0°"])
        self.jog_step_cb.setCurrentIndex(1)
        kb_row.addWidget(self.jog_step_cb)

        self.kb_hint_lbl = QLabel("1~6选轴 ↑↓微调 | Q/A..Y/H点动 | [/]夹爪")
        self.kb_hint_lbl.setStyleSheet("color: #8b949e; font-size: 11px;")
        kb_row.addWidget(self.kb_hint_lbl, 1)
        g2.addLayout(kb_row)

        jgrid = QGridLayout()
        jgrid.setSpacing(4)
        self.joint_name_lbls: List[QLabel] = []
        self.joint_sliders: List[QSlider] = []
        self.joint_val_lbls: List[QLabel] = []
        key_pairs = ["Q/A", "W/S", "E/D", "R/F", "T/G", "Y/H"]
        for i in range(6):
            lo = int(round(self.safety.soft_min_deg[i]))
            hi = int(round(self.safety.soft_max_deg[i]))
            nl = QLabel(f"J{i+1} ({key_pairs[i]})")
            nl.setFixedWidth(68)
            jgrid.addWidget(nl, i, 0)

            b_minus = QPushButton("-")
            b_minus.setFixedSize(24, 22)
            b_minus.clicked.connect(lambda _c=False, idx=i: self._jog_joint(idx, -1.0))
            jgrid.addWidget(b_minus, i, 1)

            sl = QSlider(Qt.Horizontal)
            sl.setRange(lo * 10, hi * 10)
            sl.setValue(int(round(self.latest_angles_deg[i] * 10)))
            jgrid.addWidget(sl, i, 2)

            b_plus = QPushButton("+")
            b_plus.setFixedSize(24, 22)
            b_plus.clicked.connect(lambda _c=False, idx=i: self._jog_joint(idx, +1.0))
            jgrid.addWidget(b_plus, i, 3)

            vl = QLabel(f"{self.latest_angles_deg[i]:+6.1f}°")
            vl.setFixedWidth(56)
            vl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            vl.setStyleSheet("font-family: Consolas, monospace;")
            jgrid.addWidget(vl, i, 4)

            self.joint_name_lbls.append(nl)
            self.joint_sliders.append(sl)
            self.joint_val_lbls.append(vl)

        jgrid.addWidget(QLabel("夹爪 ([/])"), 6, 0)
        gb_minus = QPushButton("-")
        gb_minus.setFixedSize(24, 22)
        gb_minus.clicked.connect(lambda: self._jog_gripper(-80.0))
        jgrid.addWidget(gb_minus, 6, 1)

        self.grip_slider = QSlider(Qt.Horizontal)
        self.grip_slider.setRange(0, 1000)
        self.grip_slider.setValue(1000)
        jgrid.addWidget(self.grip_slider, 6, 2)

        gb_plus = QPushButton("+")
        gb_plus.setFixedSize(24, 22)
        gb_plus.clicked.connect(lambda: self._jog_gripper(+80.0))
        jgrid.addWidget(gb_plus, 6, 3)

        self.grip_val_lbl = QLabel("1000")
        self.grip_val_lbl.setFixedWidth(56)
        self.grip_val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        jgrid.addWidget(self.grip_val_lbl, 6, 4)
        g2.addLayout(jgrid)

        # V5.3 极简单行：连续自适应压触力控（自动识别硬/软/易形变物体 + 搬运全程保力防滑）
        fc_row = QHBoxLayout()
        fc_row.setSpacing(6)
        self.adaptive_grasp_btn = QPushButton("🤏 自适应夹取")
        self.adaptive_grasp_btn.setObjectName("primaryBtn")
        self.adaptive_grasp_btn.setFixedHeight(26)
        fc_row.addWidget(self.adaptive_grasp_btn)

        self.adaptive_release_btn = QPushButton("柔顺松开")
        self.adaptive_release_btn.setFixedHeight(26)
        fc_row.addWidget(self.adaptive_release_btn)

        self.force_ctrl_lbl = QLabel("压触力控: 待机")
        self.force_ctrl_lbl.setStyleSheet("color: #8b949e; font-size: 11px;")
        self.force_ctrl_lbl.setWordWrap(False)
        fc_row.addWidget(self.force_ctrl_lbl, 1)
        g2.addLayout(fc_row)

        qrow = QHBoxLayout()
        self.home_btn = QPushButton("安全回零")
        self.ready_btn = QPushButton("悬停预备")
        self.park_btn = QPushButton("安全停泊")
        self.open_grip_btn = QPushButton("松开夹爪")
        for b in (self.home_btn, self.ready_btn, self.park_btn, self.open_grip_btn):
            qrow.addWidget(b)
        g2.addLayout(qrow)
        lay.addWidget(gb2)

        # 3. 极简「移动到标记点」（严格只保留 X/Y/Z + 路径规划方式 + 安全距离 + 单一按钮）
        gb3 = QGroupBox("3. 移动到标记点")
        g3 = QGridLayout(gb3)
        g3.setSpacing(6)

        self.ik_x_sb = QDoubleSpinBox()
        self.ik_y_sb = QDoubleSpinBox()
        self.ik_z_sb = QDoubleSpinBox()
        for sb, val in [(self.ik_x_sb, 0.28), (self.ik_y_sb, 0.0), (self.ik_z_sb, 0.14)]:
            sb.setDecimals(3)
            sb.setRange(-0.55, 0.65)
            sb.setSingleStep(0.01)
            sb.setValue(val)

        g3.addWidget(QLabel("X (m):"), 0, 0)
        g3.addWidget(self.ik_x_sb, 0, 1)
        g3.addWidget(QLabel("Y (m):"), 0, 2)
        g3.addWidget(self.ik_y_sb, 0, 3)
        g3.addWidget(QLabel("Z (m):"), 0, 4)
        g3.addWidget(self.ik_z_sb, 0, 5)

        g3.addWidget(QLabel("路径方式:"), 1, 0)
        self.motion_mode_cb = QComboBox()
        self.motion_mode_cb.addItems(list(VALID_MODES))
        g3.addWidget(self.motion_mode_cb, 1, 1, 1, 2)

        g3.addWidget(QLabel("安全距离(m):"), 1, 3)
        self.safe_dist_sb = QDoubleSpinBox()
        self.safe_dist_sb.setDecimals(3)
        self.safe_dist_sb.setRange(0.010, 0.250)
        self.safe_dist_sb.setSingleStep(0.010)
        self.safe_dist_sb.setValue(0.050)
        g3.addWidget(self.safe_dist_sb, 1, 4, 1, 2)

        self.ik_go_btn = QPushButton("▶ 移动到标记点")
        self.ik_go_btn.setObjectName("primaryBtn")
        self.ik_go_btn.setFixedHeight(32)
        g3.addWidget(self.ik_go_btn, 2, 0, 1, 6)
        lay.addWidget(gb3)

        # 4. 路点编排与一键全序回放
        gb4 = QGroupBox("4. 路点列表（双击单步试跑 · 点击顺序回放走完全部）")
        g4 = QVBoxLayout(gb4)
        g4.setSpacing(5)
        self.wp_table = QTableWidget(0, 6)
        self.wp_table.setHorizontalHeaderLabels(["#", "方式", "X(m)", "Y(m)", "Z(m)", "夹爪"])
        self.wp_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.wp_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.wp_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.wp_table.setMinimumHeight(150)
        g4.addWidget(self.wp_table)

        wrow1 = QHBoxLayout()
        self.wp_add_btn = QPushButton("+ 记录路点")
        self.wp_mode_btn = QPushButton("切方式")
        self.wp_del_btn = QPushButton("删除")
        self.wp_replay_btn = QPushButton("▶ 顺序回放全部")
        self.wp_replay_btn.setObjectName("successBtn")
        for b in (self.wp_add_btn, self.wp_mode_btn, self.wp_del_btn, self.wp_replay_btn):
            wrow1.addWidget(b)
        g4.addLayout(wrow1)

        wrow2 = QHBoxLayout()
        self.wp_save_btn = QPushButton("存 JSON")
        self.wp_load_btn = QPushButton("读 JSON")
        self.wp_export_btn = QPushButton("💾 导出真机脚本 (.py)")
        for b in (self.wp_save_btn, self.wp_load_btn, self.wp_export_btn):
            wrow2.addWidget(b)
        g4.addLayout(wrow2)
        lay.addWidget(gb4)
        lay.addStretch(1)
        return w

    # ==================================================================
    # 2. 信号绑定（主窗 + 高级弹窗）
    # ==================================================================
    def _bind_signals(self) -> None:
        self.estop_btn.clicked.connect(self._on_estop)
        self.top_ws_combo.currentIndexChanged.connect(self._on_top_ws_changed)
        self.act_ws_box.triggered.connect(lambda: self._set_roi_mode(True))
        self.act_ws_auto.triggered.connect(self._on_auto_detect_current_view_workspace)
        self.act_ws_retry.triggered.connect(self._on_retry_pending_workspace)
        self.retry_ws_btn.clicked.connect(self._on_retry_pending_workspace)
        self.cancel_roi_btn.clicked.connect(lambda: self._set_roi_mode(False))
        self.connect_btn.clicked.connect(self._on_switch_connection)
        self.adv_btn.clicked.connect(self._on_open_advanced_dialog)

        self.sim_cam_cb.currentIndexChanged.connect(self._on_sim_cam_mode_changed)
        self.d405_reconnect_btn.clicked.connect(self._on_reconnect_d405)

        self.left_cam.pixel_clicked.connect(lambda u, v: self._on_cam_click("left", u, v, False))
        self.left_cam.pixel_double_clicked.connect(lambda u, v: self._on_cam_click("left", u, v, True))
        self.left_cam.roi_selected.connect(lambda u0, v0, u1, v1: self._on_cam_roi_selected("left", u0, v0, u1, v1))
        self.right_cam.pixel_clicked.connect(lambda u, v: self._on_cam_click("right", u, v, False))
        self.right_cam.pixel_double_clicked.connect(lambda u, v: self._on_cam_click("right", u, v, True))
        self.right_cam.roi_selected.connect(lambda u0, v0, u1, v1: self._on_cam_roi_selected("right", u0, v0, u1, v1))

        # 压触面板
        self.tactile_widget.connect_requested.connect(self._on_connect_tactile)
        self.tactile_widget.disconnect_requested.connect(self._on_disconnect_tactile)
        self.tactile_widget.scan_requested.connect(self._on_probe_tactile_ports)
        self.tactile_widget.zero_requested.connect(self._on_zero_tactile)

        # 主控区
        self.enable_btn.clicked.connect(self._on_toggle_enable)
        self.mode_btn.clicked.connect(self._on_toggle_mode)
        self.speed_slider.valueChanged.connect(self._on_speed_changed)
        self.mocap_chk.toggled.connect(self._on_toggle_mocap_ik)
        self.reset_obj_btn.clicked.connect(lambda: self._send_sim_cmd({"type": "reset_objects"}))
        self.jog_mode_cb.currentIndexChanged.connect(self._on_jog_mode_changed)

        for idx, sl in enumerate(self.joint_sliders):
            sl.sliderPressed.connect(lambda i=idx: self._on_joint_slider_pressed(i))
            sl.sliderReleased.connect(self._on_joint_slider_released)
            sl.valueChanged.connect(self._on_joint_slider_changed)
        self.grip_slider.sliderPressed.connect(lambda: setattr(self, "_slider_dragging", True))
        self.grip_slider.sliderReleased.connect(self._on_gripper_slider_released)
        self.grip_slider.valueChanged.connect(self._on_gripper_slider_changed)

        self.home_btn.clicked.connect(self._on_go_home)
        self.ready_btn.clicked.connect(self._on_preset_ready)
        self.park_btn.clicked.connect(self._on_safe_park_pose)
        self.open_grip_btn.clicked.connect(self._on_adaptive_release)
        self.adaptive_grasp_btn.clicked.connect(self._on_adaptive_grasp)
        self.adaptive_release_btn.clicked.connect(self._on_adaptive_release)
        self.ik_go_btn.clicked.connect(self._on_ik_move)

        self.wp_add_btn.clicked.connect(self._on_add_waypoint)
        self.wp_mode_btn.clicked.connect(self._on_cycle_wp_mode)
        self.wp_del_btn.clicked.connect(self._on_delete_waypoint)
        self.wp_replay_btn.clicked.connect(self._on_replay_waypoints)
        self.wp_table.cellDoubleClicked.connect(lambda r, _c: self._execute_single_waypoint(r))
        self.wp_save_btn.clicked.connect(self._on_save_wp_json)
        self.wp_load_btn.clicked.connect(self._on_load_wp_json)
        self.wp_export_btn.clicked.connect(self._on_export_real_script)

        # 高级弹窗信号
        ad = self.adv_dialog
        ad.mit_soft_btn.clicked.connect(lambda: self._apply_mit_preset("soft"))
        ad.mit_bal_btn.clicked.connect(lambda: self._apply_mit_preset("balanced"))
        ad.mit_stiff_btn.clicked.connect(lambda: self._apply_mit_preset("stiff"))
        ad.mit_ff_chk.toggled.connect(self._on_mit_ff_changed)
        ad.mit_ff_sb.valueChanged.connect(self._on_mit_ff_changed)
        ad.mit_fric_chk.toggled.connect(self._on_mit_ff_changed)
        ad.mit_iner_chk.toggled.connect(self._on_mit_ff_changed)
        ad.sysid_full_btn.clicked.connect(self._on_start_full_sysid)
        ad.sysid_payload_btn.clicked.connect(self._on_start_quick_payload)
        ad.mit_apply_btn.clicked.connect(self._on_apply_mit_gains)
        ad.mit_save_btn.clicked.connect(self._on_save_mit_gains)
        ad.calib_sel_band_btn.clicked.connect(self._on_start_selected_band_calib)
        ad.calib_all_bands_btn.clicked.connect(self._on_start_all_bands_calib)
        ad.bench_start_btn.clicked.connect(self._on_start_smoothness_benchmark)
        ad.tune_abort_btn.clicked.connect(self._on_abort_autotune)
        ad.speed_band_table.cellClicked.connect(self._on_speed_band_row_clicked)

        ad.ws_activate_btn.clicked.connect(self._on_activate_selected_ws)
        ad.ws_goto_scan_btn.clicked.connect(self._on_goto_selected_ws_scan)
        ad.ws_scan_btn.clicked.connect(self._on_multi_pose_scan_workspaces)
        ad.ws_del_btn.clicked.connect(self._on_delete_selected_ws)
        ad.fk_audit_btn.clicked.connect(self._on_run_fk_audit)
        ad.fit_table_btn.clicked.connect(self._on_fit_table_height)
        ad.he_apply_bracket_btn.clicked.connect(self._on_apply_bracket_extrinsic)
        ad.he_gen_png_btn.clicked.connect(self._on_generate_charuco_png)
        ad.he_cap_btn.clicked.connect(self._on_capture_hand_eye)
        ad.he_clear_btn.clicked.connect(self._on_clear_hand_eye)
        ad.he_solve_btn.clicked.connect(self._on_solve_hand_eye)

        # 主页与视觉教程页信号
        self.home_page.enter_sim_requested.connect(self._on_home_enter_sim)
        self.home_page.enter_real_requested.connect(self._on_home_enter_real)
        self.home_page.enter_lesson_requested.connect(self._on_home_enter_lesson)
        self.home_page.enter_mit_calib_requested.connect(lambda: self._switch_page(PAGE_CALIB))

        self.lesson_page.plugin_selected.connect(self._on_lesson_plugin_selected)
        self.lesson_page.reload_requested.connect(self._on_reload_lesson_plugin)
        self.lesson_page.rescan_requested.connect(self._on_rescan_lesson_plugins)
        self.lesson_page.capture_requested.connect(self._on_lesson_capture_sample)
        self.lesson_page.undo_requested.connect(self._on_lesson_undo_sample)
        self.lesson_page.solve_requested.connect(self._on_lesson_solve_hand_eye)
        self.lesson_page.jog_joint_requested.connect(self._on_lesson_jog_joint_delta)
        self.lesson_page.preset_pose_requested.connect(self._on_lesson_preset_pose)
        self.lesson_page.gen_boards_requested.connect(self._on_generate_charuco_png)

        # 跨线程安全信号
        self.sig_real_traj_done.connect(self._on_real_replay_step_finished)
        self.sig_band_calib_progress.connect(self._handle_band_calib_progress)
        self.sig_band_saved.connect(self._handle_band_saved)
        self.sig_band_calib_done.connect(self._handle_band_calib_done)
        self.sig_bench_progress.connect(lambda m: self.adv_dialog.tune_status_lbl.setText(m))
        self.sig_bench_done.connect(self._handle_smoothness_benchmark_done)
        self.sig_sysid_progress.connect(lambda m: self.adv_dialog.tune_status_lbl.setText(m))
        self.sig_sysid_done.connect(self._handle_sysid_done)
        self.sig_tactile_probe_done.connect(self._handle_tactile_probe_done)
        self.sig_scan_progress.connect(lambda m: self.statusBar().showMessage(m))
        self.sig_scan_done.connect(self._handle_scan_done)

    # ==================================================================
    # 3. 混合直觉键盘步进微调（防输入框误触）
    # ==================================================================
    def _on_jog_mode_changed(self, idx: int) -> None:
        self.jog_step_cb.clear()
        if idx == 0:
            self.jog_step_cb.addItems(["0.5°", "1.0°", "2.0°", "5.0°"])
            self.jog_step_cb.setCurrentIndex(1)
            self.kb_hint_lbl.setText("1~6选轴 ↑↓微调 | Q/A..Y/H点动 | [/]夹爪")
        else:
            self.jog_step_cb.addItems(["2 mm", "5 mm", "10 mm", "20 mm"])
            self.jog_step_cb.setCurrentIndex(1)
            self.kb_hint_lbl.setText("↑↓前后(X) ←→左右(Y) PgUp/PgDn上下(Z) | [/]夹爪")

    def _current_jog_step_value(self) -> float:
        txt = self.jog_step_cb.currentText().replace("°", "").replace("mm", "").strip()
        try:
            v = float(txt)
            return v / 1000.0 if self.jog_mode_cb.currentIndex() == 1 else v
        except Exception:
            return 0.005 if self.jog_mode_cb.currentIndex() == 1 else 1.0

    def _highlight_selected_joint(self, idx: int) -> None:
        self._selected_jog_joint = int(np.clip(idx, 0, 5))
        for i, lbl in enumerate(self.joint_name_lbls):
            if i == self._selected_jog_joint:
                lbl.setStyleSheet("color: #f0b429; font-weight: bold;")
            else:
                lbl.setStyleSheet("color: #e6edf3; font-weight: normal;")

    def _is_typing_in_input(self) -> bool:
        fw = QApplication.focusWidget()
        if fw is None:
            return False
        if isinstance(fw, (QLineEdit, QSpinBox, QDoubleSpinBox)):
            return True
        if isinstance(fw, QComboBox) and fw.isEditable():
            return True
        return False

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if self._is_typing_in_input() or not self.is_enabled:
            super().keyPressEvent(event)
            return

        key = event.key()
        # 夹爪快捷微调 [ 闭合 / ] 张开
        if key == Qt.Key_BracketLeft:
            self._jog_gripper(-80.0)
            event.accept()
            return
        if key == Qt.Key_BracketRight:
            self._jog_gripper(+80.0)
            event.accept()
            return

        # 关节步进模式
        if self.jog_mode_cb.currentIndex() == 0:
            if Qt.Key_1 <= key <= Qt.Key_6:
                j = key - Qt.Key_1
                self._highlight_selected_joint(j)
                self.statusBar().showMessage(f"键盘已选中 J{j+1}（按 ↑/↓ 或 ←/→ 按步长 {self.jog_step_cb.currentText()} 微调）")
                event.accept()
                return
            if key in DIRECT_JOINT_KEYS:
                j, sgn = DIRECT_JOINT_KEYS[key]
                self._highlight_selected_joint(j)
                self._jog_joint(j, sgn)
                event.accept()
                return
            if key in (Qt.Key_Up, Qt.Key_Right, Qt.Key_Plus, Qt.Key_Equal):
                self._jog_joint(self._selected_jog_joint, +1.0)
                event.accept()
                return
            if key in (Qt.Key_Down, Qt.Key_Left, Qt.Key_Minus):
                self._jog_joint(self._selected_jog_joint, -1.0)
                event.accept()
                return
        else:
            # 末端 XYZ 步进模式（安全围栏自动守护）
            step_m = self._current_jog_step_value()
            dx, dy, dz = 0.0, 0.0, 0.0
            if key in (Qt.Key_Up, Qt.Key_W):
                dx = +step_m
            elif key in (Qt.Key_Down, Qt.Key_S):
                dx = -step_m
            elif key in (Qt.Key_Left, Qt.Key_A):
                dy = +step_m
            elif key in (Qt.Key_Right, Qt.Key_D):
                dy = -step_m
            elif key in (Qt.Key_PageUp, Qt.Key_Q):
                dz = +step_m
            elif key in (Qt.Key_PageDown, Qt.Key_E):
                dz = -step_m
            if dx != 0.0 or dy != 0.0 or dz != 0.0:
                self._jog_cartesian_xyz(dx, dy, dz)
                event.accept()
                return

        super().keyPressEvent(event)

    def _jog_joint(self, joint_idx: int, sign: float) -> None:
        if not self.is_enabled:
            return
        step_deg = self._current_jog_step_value() if self.jog_mode_cb.currentIndex() == 0 else 1.0
        base_q = self.real_ctrl.get_latched_target_deg() if (self.is_real_mode and self.real_ctrl.is_connected) else list(self.latest_target_deg)
        base_q[joint_idx] = float(
            np.clip(
                base_q[joint_idx] + sign * step_deg,
                self.safety.soft_min_deg[joint_idx],
                self.safety.soft_max_deg[joint_idx],
            )
        )
        if self._dispatch_joint_or_gripper(joints_deg=base_q, sync_plan=False):
            self.statusBar().showMessage(f"⌨ 步进 J{joint_idx+1} {sign*step_deg:+.1f}° → {base_q[joint_idx]:+.1f}°")

    def _jog_gripper(self, delta: float) -> None:
        if not self.is_enabled:
            return
        g_new = float(np.clip(self.latest_gripper + delta, 0.0, 1000.0))
        if self._dispatch_joint_or_gripper(joints_deg=None, gripper=g_new, sync_plan=False):
            self.statusBar().showMessage(f"⌨ 夹爪微调 → {g_new:.0f}")

    def _jog_cartesian_xyz(self, dx: float, dy: float, dz: float) -> None:
        if not self.is_enabled:
            return
        gp = self.latest_grasp_pos
        nxt = [gp[0] + dx, gp[1] + dy, gp[2] + dz]
        self.ik_x_sb.setValue(nxt[0])
        self.ik_y_sb.setValue(nxt[1])
        self.ik_z_sb.setValue(nxt[2])
        if self._dispatch_cartesian(nxt, mode="MoveL", arch_h=self.safe_dist_sb.value()):
            self.statusBar().showMessage(f"⌨ 末端步进 → ({nxt[0]:+.3f}, {nxt[1]:+.3f}, {nxt[2]:+.3f}) m")

    # ==================================================================
    # 4. 进程与基础辅助
    # ==================================================================
    def _start_sim_workers(self) -> None:
        ctx = mp.get_context("spawn")
        self._sim_proc = ctx.Process(
            target=mujoco_sim_worker,
            args=(self.cmd_q, self.state_q, self.d405_qpos_q, self.stop_evt, self._launch_viewer),
            daemon=True,
        )
        self._sim_proc.start()
        if self._enable_d405_sim:
            self._d405_sim_proc = ctx.Process(
                target=d405_render_worker,
                args=(self.d405_qpos_q, self.d405_img_q, self.stop_evt),
                daemon=True,
            )
            self._d405_sim_proc.start()

    def _send_sim_cmd(self, payload: Dict[str, Any]) -> bool:
        if self._closing:
            return False
        kind = payload.get("type")
        if kind == "set_active_workspace":
            self._pending_sim_workspace = dict(payload)
            self._latest_sim_workspace = self._pending_sim_workspace
        elif getattr(self, "_pending_sim_workspace", None) is not None and kind in (
                "set_state", "set_ik_xyz", "adaptive_grasp_start", "adaptive_grasp_release", "mocap_ik"):
            return False
        try:
            self.cmd_q.put_nowait(payload)
        except queue.Full:
            # Never evict a workspace update for a later slider/camera command.
            # Only the existing emergency-stop path can displace an older item.
            if kind != "estop":
                return False
            try:
                dropped = self.cmd_q.get_nowait()
                if dropped.get("type") == "set_active_workspace":
                    self._pending_sim_workspace = getattr(self, "_latest_sim_workspace", None) or dropped
            except queue.Empty:
                pass
            try:
                self.cmd_q.put_nowait(payload)
            except queue.Full:
                return False
        if kind == "set_active_workspace":
            self._pending_sim_workspace = None
        return True

    def _ensure_sim_started(self) -> None:
        """按需启动 MuJoCo 物理仿真与虚拟 D405 渲染进程（停在主页时 0% 占空）。"""
        if self._sim_started or self._closing:
            return
        self._sim_started = True
        self._start_sim_workers()
        self._send_sim_cmd({"type": "cam_config", "enabled": True, "mode": "dual_rgb"})
        self._send_sim_cmd({"type": "set_speed", "speed": float(self.speed_slider.value())})
        self._send_sim_cmd({"type": "set_gravity_comp", "enabled": True})
        self._send_sim_cmd({"type": "set_safety_block", "enabled": True})
        self._apply_active_workspace_to_all(self.ws_mgr.get_active())
        if not self.is_real_mode:
            self.nav_mode_lbl.setText("仿真运行中")
            self.nav_mode_lbl.setStyleSheet("color: #58a6ff; font-size: 11px; font-weight: bold; padding: 6px; background: transparent;")

    def _switch_page(self, page_idx: int) -> None:
        self.page_stack.setCurrentIndex(int(page_idx))
        btn = self._nav_group.button(int(page_idx))
        if btn is not None:
            btn.setChecked(True)
        # 仅在进入控臂台或视觉教程页（且非真机模式）时按需拉起 MuJoCo 仿真
        if page_idx in (PAGE_WORKBENCH, PAGE_LESSON) and not self.is_real_mode:
            self._ensure_sim_started()
        if page_idx == PAGE_HOME:
            self._refresh_home_readiness()

    def _refresh_home_readiness(self) -> None:
        prof = self.real_ctrl.get_dynamics_profile()
        n_cal = sum(1 for v in self.safety.mit_speed_table.values() if v.get("calibrated", False))
        n_tot = len(self.safety.mit_speed_table)
        if prof is not None and getattr(prof, "calibrated", False):
            txt = (
                f"✓ 底层控制就绪 | 动力学档案 [{prof.profile_id}] 已激活 (重力 {prof.gravity_scale_per_joint[0]:.2f}×URDF, 静摩擦前馈已开启) "
                f"| MIT 速度表已校准 {n_cal}/{n_tot} 档 | 视觉插件目录 {len(self.plugin_runner.scan())} 个"
            )
            self.home_page.update_readiness(txt, ok=True)
        else:
            txt = f"⚠ 尚未完成真机动力学辨识 | MIT 速度表已校准 {n_cal}/{n_tot} 档（可在「⚙ MIT/标定」一键跑 15s SysID）"
            self.home_page.update_readiness(txt, ok=False)

    def _on_home_enter_sim(self) -> None:
        self._ensure_sim_started()
        self._switch_page(PAGE_WORKBENCH)

    def _on_home_enter_real(self, port: str) -> None:
        self.port_cb.setCurrentText(port)
        self.conn_mode_cb.setCurrentIndex(1)
        self._on_switch_connection()
        if self.is_real_mode:
            self._switch_page(PAGE_WORKBENCH)

    def _on_home_enter_lesson(self) -> None:
        if not self.is_real_mode:
            self._ensure_sim_started()
        self._switch_page(PAGE_LESSON)

    def _refresh_serial_ports(self) -> None:
        ports = [p["device"] for p in list_serial_ports()]
        cur = self.port_cb.currentText() or "COM9"
        self.port_cb.blockSignals(True)
        self.port_cb.clear()
        for p in ports:
            self.port_cb.addItem(p)
        if cur not in ports:
            self.port_cb.addItem(cur)
        self.port_cb.setCurrentText(cur)
        self.port_cb.blockSignals(False)
        self.tactile_widget.set_available_ports(ports)
        self.home_page.set_ports(ports)

    def _set_safety_banner(self, level: str, summary: str) -> None:
        # 消除 20 Hz 重复 setStyleSheet() 导致的整树 CSS 重排卡顿！仅状态变化时刷新
        if level != self._last_banner_level:
            self._last_banner_level = level
            if level == "danger":
                bg = "#b60205"
            elif level == "warn":
                bg = "#9e6a03"
            else:
                bg = "#1f883d"
            self.top_bar.setStyleSheet(f"QWidget#topSafetyBar {{ background-color: {bg}; border-radius: 6px; }}")
        pre = "🚨 " if level == "danger" else ("⚠ " if level == "warn" else "🛡 ")
        full_txt = pre + summary
        if full_txt != self._last_banner_text:
            self._last_banner_text = full_txt
            self.safety_lbl.setText(full_txt)

    def _override_safety_banner(self, level: str, summary: str, duration_s: float = 3.0) -> None:
        self._ui_alert_override = (time.perf_counter() + duration_s, {"level": level, "summary": summary})
        self._set_safety_banner(level, summary)

    def _on_open_advanced_dialog(self) -> None:
        self._switch_page(PAGE_CALIB)

    def _current_robot_state_for_plugin(self) -> Dict[str, Any]:
        self._current_T_base_cam_cv()
        T_l6 = self.latest_link6_T.copy()
        T_tool0 = T_l6 @ T_LINK6_TOOL0
        return {
            "T_base_link6": T_l6,
            "T_base_tool0": T_tool0,
            "joints_deg": list(self.latest_angles_deg),
        }

    # ==================================================================
    # 4.5 视觉课程插件控制回调（热重载 / 采样 / 同屏摆姿）
    # ==================================================================
    def _on_rescan_lesson_plugins(self) -> None:
        metas = self.plugin_runner.scan()
        self.lesson_page.set_available_plugins(metas)

    def _on_lesson_plugin_selected(self, path_str: str) -> None:
        if not path_str:
            self.plugin_runner.unload()
            self.lesson_page.set_plugin_capabilities(False, False)
            self.lesson_page.update_status("插件已关闭（显示原始腕部画面）")
            return
        ok, msg = self.plugin_runner.load(Path(path_str))
        self.lesson_page.set_plugin_capabilities(
            self.plugin_runner.has_capture_support(),
            self.plugin_runner.has_samples_list(),
        )
        self.lesson_page.update_status(msg, is_error=not ok)
        self.statusBar().showMessage(msg)

    def _on_reload_lesson_plugin(self) -> None:
        ok, msg = self.plugin_runner.reload_active()
        self.lesson_page.set_plugin_capabilities(
            self.plugin_runner.has_capture_support(),
            self.plugin_runner.has_samples_list(),
        )
        self.lesson_page.update_status(msg, is_error=not ok)
        self.statusBar().showMessage(msg)

    def _on_lesson_capture_sample(self) -> None:
        st = self._current_robot_state_for_plugin()
        ok, msg = self.plugin_runner.capture_sample(st["T_base_link6"], st["joints_deg"])
        self.lesson_page.update_status(msg, is_error=not ok)
        self.statusBar().showMessage(msg)

    def _on_lesson_undo_sample(self) -> None:
        ok, msg = self.plugin_runner.undo_sample()
        self.lesson_page.update_status(msg, is_error=not ok)
        self.statusBar().showMessage(msg)

    def _on_lesson_solve_hand_eye(self) -> None:
        ok, msg = self.plugin_runner.solve_plugin_hand_eye(save_yaml=True)
        self.lesson_page.update_status(msg, is_error=not ok)
        if ok:
            self.T_link6_cam_cv = load_wrist_extrinsic_cv()
        QMessageBox.information(self, "课程插件手眼标定解算", msg)

    def _on_lesson_jog_joint_delta(self, joint_idx: int, delta_deg: float) -> None:
        if not self.is_enabled:
            return
        base_q = self.real_ctrl.get_latched_target_deg() if (self.is_real_mode and self.real_ctrl.is_connected) else list(self.latest_target_deg)
        base_q[joint_idx] = float(
            np.clip(
                base_q[joint_idx] + float(delta_deg),
                self.safety.soft_min_deg[joint_idx],
                self.safety.soft_max_deg[joint_idx],
            )
        )
        if self._dispatch_joint_or_gripper(joints_deg=base_q, sync_plan=False):
            self.statusBar().showMessage(f"📚 教程联动微调 J{joint_idx+1} {delta_deg:+.1f}° → {base_q[joint_idx]:+.1f}°")

    def _on_lesson_preset_pose(self, key: str) -> None:
        if key == "overhead":
            self._dispatch_joint_or_gripper(joints_deg=[0.0, -52.0, -68.0, 0.0, -55.0, 0.0], sync_plan=True)
        elif key == "ready":
            self._on_preset_ready()
        else:
            self._on_go_home()

    def _current_T_base_cam_cv(self) -> np.ndarray:
        import mujoco

        q_rad = np.deg2rad(self.latest_angles_deg)
        for i, jname in enumerate([f"joint{k}" for k in range(1, 7)]):
            self._fk_data.joint(jname).qpos[0] = float(q_rad[i])
        mujoco.mj_forward(self._fk_model, self._fk_data)
        T_b_l6 = make_T(self._fk_data.body("link6").xmat.reshape(3, 3), self._fk_data.body("link6").xpos)
        self.latest_link6_T = T_b_l6
        return T_b_l6 @ self.T_link6_cam_cv

    # ==================================================================
    # 5. 20 Hz 按需零卡顿状态同步 + 异步课程插件驱动 + 路点顺序回放
    # ==================================================================
    def _render_lesson_canvas(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr_dict: Dict[str, Any],
        raw_title: str,
    ) -> None:
        """在视觉教程页异步驱动外部课程插件并渲染标注帧（无阻塞，异常自动回退原图）。"""
        if self.plugin_runner.is_active:
            self.plugin_runner.submit_frame(rgb, depth_m, intr_dict, self._current_robot_state_for_plugin())
            res = self.plugin_runner.get_latest_result()
            if res.annotated_rgb is not None and not res.error_text:
                self.lesson_page.cam_canvas.set_frame(
                    res.annotated_rgb,
                    title=f"🧩 {self.plugin_runner.active_name} ({res.proc_ms:.1f} ms)",
                )
            else:
                self.lesson_page.cam_canvas.set_frame(rgb, title=f"{raw_title} [插件回退原图]")
            if res.frame_seq != self._last_plugin_seq:
                self._last_plugin_seq = res.frame_seq
                self.lesson_page.update_status(
                    res.status_text or "插件运行中...",
                    proc_ms=res.proc_ms,
                    metrics=res.metrics,
                    is_error=bool(res.error_text),
                )
        else:
            self.lesson_page.cam_canvas.set_frame(rgb, title=raw_title)

    def _on_poll_tick(self) -> None:
        if self._closing:
            return
        if self._pending_sim_workspace is not None:
            self._send_sim_cmd(self._pending_sim_workspace)

        cur_page = self.page_stack.currentIndex()
        # 主页空闲态且未启动仿真/真机时零开销直接返回
        if not self.is_real_mode and not self._sim_started:
            return

        if not self.is_real_mode:
            latest_st = None
            try:
                while True:
                    latest_st = self.state_q.get_nowait()
            except queue.Empty:
                pass
            if latest_st is not None:
                if not latest_st.get("viewer_alive", True):
                    self.close()
                    return
                self.latest_angles_deg = latest_st["angles_deg"]
                self.latest_target_deg = list(latest_st.get("target_angles_deg", self.latest_angles_deg))
                self.latest_gripper = latest_st["gripper"]
                self.latest_tool_pos = latest_st["tool_pos"]
                self.latest_grasp_pos = latest_st["grasp_pos"]
                self.latest_tool_rpy = latest_st["tool_rpy_deg"]
                self.latest_left_contacts = latest_st["left_contacts"]
                self.latest_right_contacts = latest_st["right_contacts"]
                self.latest_traj_busy = bool(latest_st.get("traj_busy", False))

                sf = latest_st.get("safety", {})
                if self._ui_alert_override and time.perf_counter() < self._ui_alert_override[0]:
                    self._set_safety_banner(self._ui_alert_override[1]["level"], self._ui_alert_override[1]["summary"])
                else:
                    self._ui_alert_override = None
                    self._set_safety_banner(sf.get("level", "ok"), sf.get("summary", "安全正常"))

                if cur_page == PAGE_WORKBENCH:
                    self.tactile_widget.update_from_contacts(self.latest_left_contacts, self.latest_right_contacts)
                    self._sync_ui_readouts()
                    gf = latest_st.get("gripper_force")
                    if isinstance(gf, dict):
                        self._update_force_ctrl_label(str(gf.get("state", "IDLE")), str(gf.get("message", "压触力控待机")))
                elif cur_page == PAGE_LESSON:
                    self._current_T_base_cam_cv()
                    self.lesson_page.update_robot_readout(
                        self.latest_angles_deg, self.latest_link6_T[:3, 3].tolist(), self.latest_tool_rpy
                    )
                elif cur_page == PAGE_CALIB:
                    self.adv_dialog.telemetry_widget.push_sample(
                        self.latest_angles_deg, self.latest_target_deg, [0.0] * 6, [0.0] * 6
                    )

                # 仿真模式路点全序回放：等待当前轨迹真正执行完毕后再自动走下一个点！
                if self._replay_active and self._sim_replay_waiting:
                    if (time.perf_counter() - self._sim_replay_t0) >= 0.45 and not self.latest_traj_busy:
                        self._sim_replay_waiting = False
                        QTimer.singleShot(250, self._step_replay)

            latest_cam = None
            try:
                while True:
                    latest_cam = self.d405_img_q.get_nowait()
            except queue.Empty:
                pass
            if latest_cam is not None:
                self.latest_sim_cam_payload = latest_cam
                if cur_page == PAGE_WORKBENCH:
                    ws_poly = None
                    lm = latest_cam.get("left_meta")
                    if lm and lm.get("cam_name") == "wrist_d405":
                        ws_poly = self._project_active_ws_to_sim_cam(lm)
                    self.left_cam.set_frame(
                        latest_cam["left_img"],
                        title=latest_cam["left_title"],
                        picked_uv=self._latest_picked_left,
                        ws_polygon_uv=ws_poly,
                    )
                    self.right_cam.set_frame(latest_cam["right_img"], title=latest_cam["right_title"])
                elif cur_page == PAGE_LESSON:
                    lm = latest_cam.get("left_meta") or {}
                    rgb_sim = latest_cam["left_img"]
                    dep_sim = lm.get("depth_m")
                    h, w = rgb_sim.shape[:2]
                    fovy = float(lm.get("fovy", 58.0))
                    fy = (h * 0.5) / float(np.tan(np.deg2rad(fovy) * 0.5))
                    intr_d = {"width": w, "height": h, "fx": fy, "fy": fy, "cx": w * 0.5, "cy": h * 0.5, "coeffs": [0.0] * 5}
                    self._render_lesson_canvas(rgb_sim, dep_sim, intr_d, "仿真腕部相机 (原始画面)")
        else:
            tel = self.real_ctrl.get_telemetry()
            if tel.connected:
                self.latest_angles_deg = tel.angles_deg
                self.latest_target_deg = tel.target_angles_deg
                self.latest_gripper = tel.gripper
                self.latest_tool_pos = tel.tool_pos
                self.latest_grasp_pos = tel.grasp_pos
                self.latest_tool_rpy = tel.tool_rpy_deg
                self.latest_torques_nm = tel.torques_nm
                self.latest_temps_c = tel.temperatures_c
                self.latest_traj_busy = tel.traj_busy

                if self._sim_started:
                    self._send_sim_cmd(
                        {"type": "sync_real_qpos", "angles_deg": self.latest_angles_deg, "gripper": self.latest_gripper}
                    )
                rep = self.safety.check_and_clamp_joints_deg(self.latest_angles_deg)
                if self._ui_alert_override and time.perf_counter() < self._ui_alert_override[0]:
                    self._set_safety_banner(self._ui_alert_override[1]["level"], self._ui_alert_override[1]["summary"])
                else:
                    self._ui_alert_override = None
                    self._set_safety_banner(rep.level, f"{rep.summary_text} | 真机 {tel.control_mode} {tel.poll_hz:.0f}Hz")

                if cur_page == PAGE_WORKBENCH:
                    self._sync_ui_readouts()
                    self._update_force_ctrl_label(tel.gripper_force_state, tel.gripper_force_msg)
                elif cur_page == PAGE_LESSON:
                    self.lesson_page.update_robot_readout(self.latest_angles_deg, tel.link6_pos, self.latest_tool_rpy)
                elif cur_page == PAGE_CALIB:
                    self.adv_dialog.telemetry_widget.push_sample(
                        self.latest_angles_deg, self.latest_target_deg, self.latest_torques_nm, self.latest_temps_c
                    )

            pkt = self.d405_worker.get_latest()
            if pkt is not None:
                is_new_frame = pkt.timestamp != self._last_real_d405_ts
                self.latest_real_d405 = pkt
                if is_new_frame:
                    self._last_real_d405_ts = pkt.timestamp
                    if cur_page == PAGE_WORKBENCH:
                        T_b_cam = self._current_T_base_cam_cv()
                        active_ws = self.ws_mgr.get_active()
                        poly_uv = self.ws_mgr.project_zone_to_image(active_ws, pkt.intrinsics, T_b_cam)
                        ws_ov = (poly_uv, active_ws.label) if poly_uv is not None else None
                        self.left_cam.set_frame(
                            pkt.rgb,
                            title=f"腕部 D405 彩色图 ({pkt.fps:.0f} FPS)",
                            picked_uv=self._latest_picked_left,
                            ws_polygon_uv=ws_ov,
                            aruco_overlays=self._latest_aruco_overlays,
                        )
                        self.right_cam.set_frame(
                            pkt.depth_vis,
                            title=f"腕部 D405 对齐深度 (中心 {pkt.center_depth_mm:.0f} mm)",
                            ws_polygon_uv=ws_ov,
                        )
                    elif cur_page == PAGE_LESSON:
                        self._render_lesson_canvas(
                            pkt.rgb,
                            pkt.depth_m,
                            pkt.intrinsics.to_plugin_dict(),
                            f"腕部 D405 彩色图 ({pkt.fps:.0f} FPS)",
                        )
                elif cur_page == PAGE_LESSON and self.plugin_runner.is_active:
                    # 后台插件刚产出新一帧标注结果时及时刷新画布
                    res = self.plugin_runner.get_latest_result()
                    if res.frame_seq != self._last_plugin_seq and res.annotated_rgb is not None and not res.error_text:
                        self._last_plugin_seq = res.frame_seq
                        self.lesson_page.cam_canvas.set_frame(
                            res.annotated_rgb,
                            title=f"🧩 {self.plugin_runner.active_name} ({res.proc_ms:.1f} ms)",
                        )
                        self.lesson_page.update_status(res.status_text, proc_ms=res.proc_ms, metrics=res.metrics, is_error=False)
            else:
                if cur_page == PAGE_WORKBENCH:
                    self.left_cam.set_placeholder(self.d405_worker.status_message)
                    self.right_cam.set_placeholder("等待 D405 对齐深度流...\n（请关闭 RealSense.Viewer.exe）")
                elif cur_page == PAGE_LESSON:
                    self.lesson_page.cam_canvas.set_placeholder(self.d405_worker.status_message)

            if cur_page == PAGE_WORKBENCH:
                snap = self.tactile_worker.get_snapshot()
                self.tactile_widget.set_connection_state(snap.connected_left or snap.connected_right, snap.status_msg)
                self.tactile_widget.update_from_real_60pt(
                    snap.left_60_mn if snap.connected_left else None,
                    snap.right_60_mn if snap.connected_right else None,
                )

    def _project_active_ws_to_sim_cam(self, meta: Dict[str, Any]) -> Optional[Tuple[np.ndarray, str]]:
        try:
            h, w = meta["depth_m"].shape
            fy = (h * 0.5) / float(np.tan(np.deg2rad(meta["fovy"]) * 0.5))
            intr = CameraIntrinsics(w, h, fy, fy, w * 0.5, h * 0.5)
            R_cv = np.asarray(meta["cam_xmat"], dtype=np.float64).reshape(3, 3) @ CV_TO_MUJOCO_CAM
            T_b_cam = make_T(R_cv, meta["cam_pos"])
            ws = self.ws_mgr.get_active()
            poly = self.ws_mgr.project_zone_to_image(ws, intr, T_b_cam)
            return (poly, ws.label) if poly is not None else None
        except Exception:
            return None

    def _sync_ui_readouts(self) -> None:
        gp = self.latest_grasp_pos
        rpy = self.latest_tool_rpy
        busy = " [运动中]" if self.latest_traj_busy else ""
        self.pose_readout_lbl.setText(
            f"当前末端: X={gp[0]:+.3f}  Y={gp[1]:+.3f}  Z={gp[2]:+.3f} m | RPY=({rpy[0]:+.0f},{rpy[1]:+.0f},{rpy[2]:+.0f})°{busy}"
        )
        if self._slider_dragging:
            return
        if (
            self._last_sync_angles is not None
            and abs(self.latest_gripper - self._last_sync_grip) < 0.8
            and all(abs(self.latest_angles_deg[i] - self._last_sync_angles[i]) < 0.05 for i in range(6))
        ):
            return
        self._last_sync_angles = list(self.latest_angles_deg)
        self._last_sync_grip = float(self.latest_gripper)
        self._updating_sliders = True
        try:
            for i in range(6):
                deg = self.latest_angles_deg[i]
                self.joint_sliders[i].setValue(int(round(deg * 10)))
                self.joint_val_lbls[i].setText(f"{deg:+6.1f}°")
            self.grip_slider.setValue(int(round(self.latest_gripper)))
            self.grip_val_lbl.setText(f"{self.latest_gripper:4.0f}")
        finally:
            self._updating_sliders = False

    # ==================================================================
    # 6. 连接、急停、使能、模式
    # ==================================================================
    def _on_switch_connection(self) -> None:
        want_real = self.conn_mode_cb.currentIndex() == 1
        if not want_real:
            self._disconnect_real_all(ask_park=True)
            self.is_real_mode = False
            self._ensure_sim_started()
            self._send_sim_cmd({"type": "set_real_mirror", "enabled": False})
            self.sim_cam_cb.setVisible(True)
            self.d405_reconnect_btn.setVisible(False)
            self.mocap_chk.setEnabled(True)
            self.reset_obj_btn.setEnabled(True)
            self.tactile_widget.set_connection_state(False, "仿真压触模式")
            self.nav_mode_lbl.setText("仿真运行中")
            self.nav_mode_lbl.setStyleSheet("color: #58a6ff; font-size: 11px; font-weight: bold; padding: 6px; background: transparent;")
            self.statusBar().showMessage("已安全切回 MuJoCo 物理仿真模式")
            return

        port = self.port_cb.currentText().strip() or "COM9"
        reply = QMessageBox.question(
            self,
            "连接真机安全确认",
            f"即将连接 Alicia-M ({port}) 并启动 D405 与 3D 数字孪生，请确认：\n"
            f"1. 24V 电源已开，且已关闭 Synria Desk 与 RealSense Viewer；\n"
            f"2. 桌面杂物已清空，急停 (Esc) 触手可及。\n\n确认连接吗？",
            QMessageBox.Ok | QMessageBox.Cancel,
        )
        if reply != QMessageBox.Ok:
            self.conn_mode_cb.setCurrentIndex(0)
            return

        self.statusBar().showMessage(f"正在连接真机 {port}...")
        QApplication.processEvents()

        _, bkey0, kp0, kd0, gs0 = self.real_ctrl.set_speed(self.safety.real_default_speed, auto_schedule=True)
        self.real_ctrl.set_gravity_comp(self.adv_dialog.mit_ff_chk.isChecked(), gs0)
        self.adv_dialog.write_mit_gains(kp0, kd0)
        self.adv_dialog.mit_ff_sb.blockSignals(True)
        self.adv_dialog.mit_ff_sb.setValue(gs0)
        self.adv_dialog.mit_ff_sb.blockSignals(False)
        self.adv_dialog.refresh_speed_band_table(active_band=bkey0)

        ok, msg = self.real_ctrl.connect(port=port, version="auto")
        if not ok:
            self.conn_mode_cb.setCurrentIndex(0)
            QMessageBox.critical(self, "连接失败", f"串口 {port} 连接失败：\n{msg}")
            return

        self.is_real_mode = True
        self.is_enabled = True
        tel = self.real_ctrl.get_telemetry()
        self.ctrl_mode = tel.control_mode
        self.mode_btn.setText(f"模式: {self.ctrl_mode}")
        self.enable_btn.setText("● 已使能 (绿灯)")
        self.enable_btn.setObjectName("successBtn")
        self.enable_btn.style().polish(self.enable_btn)

        self.speed_slider.setValue(int(round(self.safety.real_default_speed)))
        self.mocap_chk.setChecked(False)
        self.mocap_chk.setEnabled(False)
        self.reset_obj_btn.setEnabled(False)
        self.sim_cam_cb.setVisible(False)
        self.d405_reconnect_btn.setVisible(True)
        self._ensure_sim_started()
        self._send_sim_cmd({"type": "set_real_mirror", "enabled": True})
        self._send_sim_cmd({"type": "sync_real_qpos", "angles_deg": tel.angles_deg, "gripper": tel.gripper})
        self.nav_mode_lbl.setText(f"真机在线\n{port}")
        self.nav_mode_lbl.setStyleSheet("color: #3fb950; font-size: 11px; font-weight: bold; padding: 6px; background: transparent;")
        if self.page_stack.currentIndex() == PAGE_HOME:
            self._switch_page(PAGE_WORKBENCH)

        self.d405_worker.start()
        lp = self.tactile_widget.left_port_cb.currentText().strip()
        rp = self.tactile_widget.right_port_cb.currentText().strip()
        if lp or rp:
            self.tactile_worker.start(
                left_port=lp, left_slave=self.tactile_widget.left_slave_sb.value(),
                right_port=rp, right_slave=self.tactile_widget.right_slave_sb.value(),
            )
        else:
            self.tactile_widget.set_connection_state(False, "压触待连接：选 COM 口或点「扫描」")

        self.adv_dialog.telemetry_widget.clear()
        self.statusBar().showMessage(f"✓ {msg}")

    def _disconnect_real_all(self, ask_park: bool = True) -> None:
        self.autotuner.abort()
        self.sysid_runner.abort()
        self._replay_active = False
        self._sim_replay_waiting = False
        self.d405_worker.stop()
        self.tactile_worker.stop()
        if self.real_ctrl.is_connected:
            park = False
            if ask_park and self.is_enabled:
                ans = QMessageBox.question(
                    self,
                    "断开前安全停泊",
                    "是否先平滑移至安全停泊姿态后再断开串口？（推荐选「是」）",
                    QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.Yes,
                )
                park = ans == QMessageBox.Yes
            self.real_ctrl.disconnect(park_first=park)

    def _on_estop(self) -> None:
        self.autotuner.abort()
        self.sysid_runner.abort()
        self._replay_active = False
        self._sim_replay_waiting = False
        self.mocap_chk.setChecked(False)
        if self.is_real_mode and self.real_ctrl.is_connected:
            self.real_ctrl.estop()
        else:
            self._send_sim_cmd({"type": "estop"})
        self._override_safety_banner("danger", "🛑 急停已触发！已中止轨迹并伺服锁停当前位置", 4.5)

    def _on_toggle_enable(self) -> None:
        if self.is_enabled and self.is_real_mode:
            if QMessageBox.warning(
                self, "真机失能确认", "失能后电机将立即卸力，请先用手托住机械臂！确认失能？", QMessageBox.Ok | QMessageBox.Cancel
            ) != QMessageBox.Ok:
                return
        self.is_enabled = not self.is_enabled
        if self.is_real_mode and self.real_ctrl.is_connected:
            self.real_ctrl.set_enabled(self.is_enabled)
        else:
            self._send_sim_cmd({"type": "enable", "enabled": self.is_enabled})
        self.enable_btn.setText("● 已使能 (绿灯)" if self.is_enabled else "● 已失能 (红灯)")
        self.enable_btn.setObjectName("successBtn" if self.is_enabled else "dangerBtn")
        self.enable_btn.style().polish(self.enable_btn)

    def _on_toggle_mode(self) -> None:
        nxt = "pv" if self.ctrl_mode.upper() == "MIT" else "mit"
        if self.is_real_mode and self.real_ctrl.is_connected:
            if QMessageBox.warning(
                self, "切换模式确认", f"切到 {nxt.upper()} 瞬间会短暂失能，请先用手托住机械臂！", QMessageBox.Ok | QMessageBox.Cancel
            ) != QMessageBox.Ok:
                return
            self.real_ctrl.switch_mode(nxt)
        else:
            self._send_sim_cmd({"type": "switch_mode", "mode": nxt})
        self.ctrl_mode = nxt.upper()
        self.mode_btn.setText(f"模式: {self.ctrl_mode}")

    def _on_speed_changed(self, val: int) -> None:
        spd = float(val)
        if self.is_real_mode and spd > self.safety.real_max_speed:
            spd = self.safety.real_max_speed
            self.speed_slider.blockSignals(True)
            self.speed_slider.setValue(int(spd))
            self.speed_slider.blockSignals(False)
        # 自动按速度查表调度对应的 MIT 参数（11-15 ~ 46-50），用户无需手动改参！
        safe_spd, bkey, kp7, kd7, g_scale = self.real_ctrl.set_speed(spd, auto_schedule=True)
        _, _, _, _, cal, sc = self.safety.lookup_mit_gains_for_speed(safe_spd)
        tag = f"✓{sc:.0f}分" if cal else "默认"
        self.speed_lbl.setText(f"{spd:.0f} [{bkey} {tag}]")
        self.adv_dialog.write_mit_gains(kp7, kd7)
        self.adv_dialog.mit_ff_sb.blockSignals(True)
        self.adv_dialog.mit_ff_sb.setValue(g_scale)
        self.adv_dialog.mit_ff_sb.blockSignals(False)
        self.adv_dialog.refresh_speed_band_table(active_band=bkey)
        self._send_sim_cmd({"type": "set_speed", "speed": spd})
        self._send_sim_cmd({"type": "set_mit_gains_per_joint", "kp": kp7, "kd": kd7})

    def _on_toggle_mocap_ik(self, en: bool) -> None:
        # 始终默认 lock（锁定当前末端姿态），绝不突然换姿态，且与控制板微调共存！
        self._send_sim_cmd({"type": "mocap_ik", "enabled": en, "orient_mode": "lock"})
        self.statusBar().showMessage("✓ 3D 绿球拖动已开启（已锁当前姿态，可与控制板滑块/键盘同时使用）" if en else "3D 绿球拖动已关闭")

    # ==================================================================
    # 7. 滑块与指令分发（双通道丝滑控制 + 夹爪目标锁存防 -Z 下坠）
    # ==================================================================
    def _on_joint_slider_pressed(self, idx: int) -> None:
        self._slider_dragging = True
        self._highlight_selected_joint(idx)

    def _on_joint_slider_changed(self) -> None:
        if self._updating_sliders:
            return
        q_deg = [sl.value() / 10.0 for sl in self.joint_sliders]
        for i in range(6):
            self.joint_val_lbls[i].setText(f"{q_deg[i]:+6.1f}°")
        if not self.is_real_mode:
            self._dispatch_joint_or_gripper(joints_deg=q_deg, sync_plan=False)

    def _on_joint_slider_released(self) -> None:
        self._slider_dragging = False
        q_deg = [sl.value() / 10.0 for sl in self.joint_sliders]
        self._dispatch_joint_or_gripper(joints_deg=q_deg, sync_plan=False)

    def _on_gripper_slider_changed(self) -> None:
        if self._updating_sliders:
            return
        g_val = float(self.grip_slider.value())
        self.grip_val_lbl.setText(f"{g_val:4.0f}")
        if not self.is_real_mode:
            self._dispatch_joint_or_gripper(joints_deg=None, gripper=g_val, sync_plan=False)

    def _on_gripper_slider_released(self) -> None:
        self._slider_dragging = False
        g_val = float(self.grip_slider.value())
        # 注意：joints_deg=None -> 真机底层会自动携带锁存目标角与重力前馈，绝不向 -Z 下坠！
        self._dispatch_joint_or_gripper(joints_deg=None, gripper=g_val, sync_plan=False)
    def _real_start(self):
        """Bound the host poll age. Never use a cached UI target as the start."""
        try:
            tel = self.real_ctrl.get_telemetry()
            stamp = finite_number(tel.timestamp, "timestamp")
            if not tel.connected or stamp <= 0 or not 0 <= time.perf_counter() - stamp <= 0.1:
                raise ValueError("stale feedback")
            return np.deg2rad(finite_vector(tel.angles_deg, 6, "angles_deg")), stamp
        except (ValueError, TypeError, AttributeError, OverflowError, RuntimeError, OSError):
            self._override_safety_banner("danger", "缺少有效的新鲜关节反馈", 3.0)
            return None


    def _dispatch_joint_or_gripper(
        self,
        joints_deg: Optional[List[float]] = None,
        gripper: Optional[float] = None,
        sync_plan: bool = False,
        wait_real_done: bool = False,
    ) -> bool:
        if not self.is_enabled:
            return False
        try:
            if gripper is not None:
                gripper = finite_number(gripper, "gripper")
            if joints_deg is not None:
                joints_deg = finite_vector(joints_deg, 6, "joints_deg").tolist()
        except (ValueError, TypeError, OverflowError):
            return False
        if self.is_real_mode:
            if not self.real_ctrl.is_connected:
                return False
            ws_state = getattr(self.real_ctrl, "workspace_state", "ACTIVE")
            ws_fault = getattr(self.real_ctrl, "workspace_fault", "")
            ui_ws_fault = getattr(self, "_real_workspace_fault", "")
            if (
                (isinstance(ws_state, str) and ws_state in ("SWITCHING", "FAULT"))
                or (isinstance(ws_fault, str) and ws_fault)
                or (isinstance(ui_ws_fault, str) and ui_ws_fault)
            ):
                self._override_safety_banner(
                    "danger",
                    ws_fault or ui_ws_fault or "工作区切换中或故障阻断，禁止新运动",
                    3.5,
                )
                return False
            raw_ws_gen = getattr(self.real_ctrl, "workspace_gen", None)
            ws_gen_kw = {"workspace_gen": raw_ws_gen} if type(raw_ws_gen) is int else {}
            spd = float(self.speed_slider.value())
            cb = (lambda ok: self.sig_real_traj_done.emit(ok)) if wait_real_done else None
            if joints_deg is not None:
                start = self._real_start()
                if start is None:
                    return False
                # Require synchronous MoveJ preflight even for slider requests.
                plan = self._real_planner.plan_joint_sync(start[0], np.deg2rad(joints_deg))
                if not plan.ok or not 0 <= time.perf_counter() - start[1] <= 0.1:
                    self._override_safety_banner("danger", plan.reason or "起点反馈已过期", 3.0)
                    return False
                joints_deg = np.rad2deg(plan.q_path_rad[-1]).tolist()
            # Keep firmware MoveJ. Do not introduce a new stream_path entry.
            if not self.real_ctrl.send_joint_target(
                    joints_deg=joints_deg, gripper=gripper, speed=spd,
                    wait_done=wait_real_done, on_done=cb, **ws_gen_kw):
                return False
            if joints_deg is not None:
                self.latest_target_deg = list(joints_deg)
        elif not self._send_sim_cmd(
                {"type": "set_state", "joints_deg": joints_deg, "gripper": gripper, "sync_plan": sync_plan}):
            return False

        kp7, kd7 = self.adv_dialog.read_mit_gains()
        self.adv_dialog.code_edit.setPlainText(
            f"robot.set_robot_state(target_joints={joints_deg}, gripper_value={gripper}, "
            f"joint_format='deg', speed={min(self.speed_slider.value(), int(self.safety.real_max_speed))}, kp={kp7}, kd={kd7})"
        )
        return True

    def _dispatch_cartesian(
        self,
        xyz: List[float],
        mode: str,
        arch_h: float,
        gripper: Optional[float] = None,
        wait_real_done: bool = False,
    ) -> bool:
        if not self.is_enabled:
            return False

        try:
            if gripper is not None:
                gripper = finite_number(gripper, "gripper")
            xyz = finite_vector(xyz, 3, "xyz").tolist()
            if not isinstance(mode, str) or mode not in VALID_MODES or finite_number(arch_h, "arch_h") <= 0:
                return False
        except (TypeError, ValueError):
            return False
        # 内部静默安全围栏检查（不向用户暴露多余选项）
        c_rep = self.safety.check_cartesian_target(xyz)
        if c_rep.blocked:
            self._override_safety_banner("danger", c_rep.summary_text, 3.5)
            return False

        if self.is_real_mode:
            if not self.real_ctrl.is_connected:
                return False
            ws_state = getattr(self.real_ctrl, "workspace_state", "ACTIVE")
            ws_fault = getattr(self.real_ctrl, "workspace_fault", "")
            ui_ws_fault = getattr(self, "_real_workspace_fault", "")
            if (
                (isinstance(ws_state, str) and ws_state in ("SWITCHING", "FAULT"))
                or (isinstance(ws_fault, str) and ws_fault)
                or (isinstance(ui_ws_fault, str) and ui_ws_fault)
            ):
                self._override_safety_banner(
                    "danger",
                    ws_fault or ui_ws_fault or "工作区切换中或故障阻断，禁止新运动",
                    3.5,
                )
                return False
            raw_ws_gen = getattr(self.real_ctrl, "workspace_gen", None)
            ws_gen_kw = {"workspace_gen": raw_ws_gen} if type(raw_ws_gen) is int else {}
            start = self._real_start()
            if start is None:
                return False
            res = self._real_planner.plan_cartesian(
                q_start_rad=start[0],
                target_xyz=xyz,
                mode=mode,
                arch_clearance_m=arch_h,
                safety_block_enabled=True,
            )
            if not res.ok:
                self._override_safety_banner("danger", res.reason, 3.5)
                return False
            q_path_deg = [np.rad2deg(q).tolist() for q in res.q_path_rad]
            if not 0 <= time.perf_counter() - start[1] <= 0.1:
                self._override_safety_banner("danger", "起点反馈已过期", 3.0)
                return False
            cb = (lambda ok: self.sig_real_traj_done.emit(ok)) if wait_real_done else None
            if mode == "MoveJ":
                # MoveJ 直接走通道 A 固件 1 kHz 线性插值
                accepted = self.real_ctrl.send_joint_target(
                    joints_deg=q_path_deg[-1], gripper=gripper, speed=float(self.speed_slider.value()),
                    wait_done=wait_real_done, on_done=cb, **ws_gen_kw,
                )
            else:
                # MoveL / Arch 走通道 B 100 Hz 无阻塞纯 MIT 流控（含速度/重力前馈）
                accepted = self.real_ctrl.stream_joint_path(
                    q_path_deg, gripper_end=gripper, speed=float(self.speed_slider.value()),
                    on_done=cb, **ws_gen_kw,
                )
            if not accepted:
                return False
            self.latest_target_deg = list(q_path_deg[-1])
            return True

        return self._send_sim_cmd(
            {"type": "set_ik_xyz", "xyz": xyz, "mode": mode, "arch_clearance": arch_h, "gripper": gripper}
        )

    def _on_go_home(self) -> None:
        self._dispatch_joint_or_gripper(joints_deg=[0.0] * 6, gripper=1000.0, sync_plan=True)

    def _on_preset_ready(self) -> None:
        self._dispatch_joint_or_gripper(joints_deg=[0.0, -75.0, -65.0, 0.0, -40.0, 0.0], gripper=900.0, sync_plan=True)

    def _on_safe_park_pose(self) -> None:
        self._dispatch_joint_or_gripper(joints_deg=list(self.safety.safe_park_joints_deg), gripper=900.0, sync_plan=True)

    # ------------------------------------------------------------------
    # V5.3 连续自适应压触力控（仿真与真机 1:1 统一入口）
    # ------------------------------------------------------------------
    def _read_real_tactile_features(self) -> TactileFeatures:
        snap = self.tactile_worker.get_snapshot()
        return extract_features_from_real_60pt(
            left_60_mn=snap.left_60_mn,
            right_60_mn=snap.right_60_mn,
            connected_left=snap.connected_left,
            connected_right=snap.connected_right,
            taxels_left_mm=self.tactile_mapper.taxels.get("left"),
            taxels_right_mm=self.tactile_mapper.taxels.get("right"),
            timestamp=snap.timestamp,
        )

    def _update_force_ctrl_label(self, state: str, message: str) -> None:
        if state != self._last_force_lbl_state:
            self._last_force_lbl_state = state
            color_map = {
                "HOLDING": "#3fb950",
                "APPROACHING": "#58a6ff",
                "PROBING": "#d29922",
                "RELEASING": "#79c0ff",
                "EMPTY": "#d29922",
                "SAFETY_STOP": "#f85149",
            }
            col = color_map.get(state, "#8b949e")
            self.force_ctrl_lbl.setStyleSheet(f"color: {col}; font-size: 11px; font-weight: {'bold' if state != 'IDLE' else 'normal'};")
        short_msg = message if len(message) <= 58 else (message[:57] + "…")
        if short_msg != self._last_force_lbl_text:
            self._last_force_lbl_text = short_msg
            self.force_ctrl_lbl.setText(short_msg)
            self.force_ctrl_lbl.setToolTip(message)

    def _on_adaptive_grasp(self) -> None:
        if not self.is_enabled:
            self.statusBar().showMessage("⚠ 请先使能机械臂后再启动自适应压触夹取")
            return
        if self.is_real_mode and self.real_ctrl.is_connected:
            if not self.tactile_worker.is_connected:
                QMessageBox.warning(
                    self,
                    "需先连接压触电子皮肤",
                    "请先在左下角「压触电子皮肤」栏点击「扫描」并「连接」压触串口，\n"
                    "空载点击「归零」后再执行自适应夹取（防止无力反馈盲压物体）。",
                )
                return
            self.real_ctrl.start_adaptive_grasp()
            self.statusBar().showMessage("🤏 已启动真机 50 Hz 连续自适应压触抓取（轻触 → 0.35s 刚度/形变辨识 → 恒力防滑）")
        else:
            self._send_sim_cmd({"type": "adaptive_grasp_start"})
            self.statusBar().showMessage("🤏 已启动仿真 1:1 连续自适应压触抓取")

    def _on_adaptive_release(self) -> None:
        if not self.is_enabled:
            return
        if self.is_real_mode and self.real_ctrl.is_connected:
            st = self.real_ctrl.get_gripper_force_status()
            if st.state in ("APPROACHING", "PROBING", "HOLDING", "RELEASING"):
                self.real_ctrl.release_adaptive_grasp(950.0)
            else:
                self._dispatch_joint_or_gripper(gripper=950.0)
        else:
            self._send_sim_cmd({"type": "adaptive_grasp_release", "g_open": 950.0})
        self.statusBar().showMessage("已下发夹爪柔顺松开指令")

    def _on_ik_move(self) -> None:
        xyz = [self.ik_x_sb.value(), self.ik_y_sb.value(), self.ik_z_sb.value()]
        mode = self.motion_mode_cb.currentText()
        safe_d = self.safe_dist_sb.value()
        if self._dispatch_cartesian(xyz, mode=mode, arch_h=max(0.03, safe_d)):
            self.statusBar().showMessage(f"▶ 正在以 {mode} 移动到 ({xyz[0]:+.3f}, {xyz[1]:+.3f}, {xyz[2]:+.3f}) m")

    # ==================================================================
    # 8. 极简工作区划定（画面拖框 / 一键识别当前视野工作面）与高级标定
    # ==================================================================
    def _on_sim_cam_mode_changed(self, idx: int) -> None:
        if 0 <= idx < len(CAM_MODE_OPTIONS):
            self._send_sim_cmd({"type": "cam_config", "mode": CAM_MODE_OPTIONS[idx][1]})

    def _on_reconnect_d405(self) -> None:
        self.d405_worker.start()

    def _set_roi_mode(self, enabled: bool) -> None:
        self._roi_select_mode = enabled
        self.left_cam.set_roi_mode(enabled)
        self.right_cam.set_roi_mode(enabled)
        self.cancel_roi_btn.setVisible(enabled)
        if enabled:
            self.pick_info_lbl.setText("🖍 请在腕部画面上按住左键拖拽矩形，自动划定该区域为安全工作区")
        else:
            self.pick_info_lbl.setText("左键点选画面拾取 XYZ 坐标 | 双击直接移动到标记点")

    def _get_active_wrist_rgbd_and_pose(
        self, slot: str = "left"
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[CameraIntrinsics], Optional[np.ndarray]]:
        if self.is_real_mode:
            pkt = self.latest_real_d405
            if pkt is None:
                return None, None, None, None
            return pkt.rgb, pkt.depth_m, pkt.intrinsics, self._current_T_base_cam_cv()
        pay = self.latest_sim_cam_payload
        if pay is None:
            return None, None, None, None
        meta = pay["left_meta" if slot == "left" else "right_meta"]
        rgb = pay["left_img" if slot == "left" else "right_img"]
        depth_m = meta["depth_m"]
        h, w = depth_m.shape
        fy = (h * 0.5) / float(np.tan(np.deg2rad(meta["fovy"]) * 0.5))
        intr = CameraIntrinsics(w, h, fy, fy, w * 0.5, h * 0.5)
        R_cv = np.asarray(meta["cam_xmat"], dtype=np.float64).reshape(3, 3) @ CV_TO_MUJOCO_CAM
        return rgb, depth_m, intr, make_T(R_cv, meta["cam_pos"])

    def _on_cam_click(self, slot: str, u: float, v: float, execute: bool) -> None:
        if self.is_real_mode:
            pkt = self.latest_real_d405
            if pkt is None:
                return
            p_cam = unproject_pixel_to_cam_cv(u, v, pkt.depth_m, pkt.intrinsics)
            if p_cam is None:
                return
            p_world = transform_points(self._current_T_base_cam_cv(), p_cam.reshape(1, 3))[0]
        else:
            if self.latest_sim_cam_payload is None:
                return
            meta = self.latest_sim_cam_payload["left_meta" if slot == "left" else "right_meta"]
            p_world = unproject_pixel_to_world(u, v, meta)
            if p_world is None:
                return

        z_floor = self.safety.table_z_m + self.safety.grasp_z_min
        tx, ty, tz = float(p_world[0]), float(p_world[1]), max(z_floor, float(p_world[2]) + self.safe_dist_sb.value())
        self.ik_x_sb.setValue(tx)
        self.ik_y_sb.setValue(ty)
        self.ik_z_sb.setValue(tz)
        tag = f"({p_world[0]:+.3f},{p_world[1]:+.3f},{p_world[2]:+.3f})m"
        if slot == "left":
            self._latest_picked_left = (u, v, tag)
        self._send_sim_cmd({"type": "set_pick_marker", "xyz": p_world.tolist()})
        self.pick_info_lbl.setText(f"✓ 标记点: {tag} → 目标=({tx:+.3f},{ty:+.3f},{tz:+.3f})m")
        if execute:
            self._on_ik_move()

    def _on_cam_roi_selected(self, slot: str, u0: float, v0: float, u1: float, v1: float) -> None:
        _, depth_m, intr, T_b_cam = self._get_active_wrist_rgbd_and_pose(slot=slot)
        self._set_roi_mode(False)
        if depth_m is None or intr is None or T_b_cam is None:
            QMessageBox.warning(self, "无法划定", "当前未获取到有效深度帧。")
            return
        name, ok_in = QInputDialog.getText(
            self, "命名安全工作区", "输入工作区名称（留空自动命名）：", text=f"工作区 #{len(self.ws_mgr.zones) + 1}"
        )
        if not ok_in:
            return
        zone, msg = self.ws_mgr.create_zone_from_roi(
            u0, v0, u1, v1, depth_m, intr, T_b_cam, label=name.strip() or None, scan_joints_deg=self.latest_angles_deg
        )
        if zone is None:
            QMessageBox.warning(self, "划定失败", msg)
            return
        self._commit_workspace_mutation(
            op_type="add_and_activate",
            target_zone=zone,
            zones_to_add=[zone],
            success_msg=msg,
            failure_prefix="框选工作区未生效",
        )

    def _on_auto_detect_current_view_workspace(self) -> None:
        """极简一键自动识别当前腕部视野中的安全工作面并激活！"""
        rgb, depth_m, intr, T_b_cam = self._get_active_wrist_rgbd_and_pose("left")
        if rgb is None or depth_m is None or intr is None or T_b_cam is None:
            QMessageBox.warning(self, "无有效画面", "未获取到腕部相机深度画面。")
            return
        z_a, ov = self.ws_mgr.detect_aruco_zones_in_frame(rgb, depth_m, intr, T_b_cam, scan_joints_deg=self.latest_angles_deg)
        self._latest_aruco_overlays = ov
        z_p = self.ws_mgr.detect_planar_tray_zones_in_frame(
            depth_m, intr, T_b_cam, base_table_z_m=self.safety.global_table_z_m, scan_joints_deg=self.latest_angles_deg
        )
        found = z_a + z_p
        if not found:
            QMessageBox.information(self, "未识别到有效工作面", "当前视野内未拟合到有效工作平面，请调整机械臂俯视桌面或改用「拖框划定」。")
            return
        self._commit_workspace_mutation(
            op_type="batch_add_and_activate",
            target_zone=found[0],
            zones_to_add=list(found),
            success_msg=f"✓ 已自动识别并激活安全工作区 [{found[0].label}]（共发现 {len(found)} 个区）",
            failure_prefix="自动识别工作区未生效",
        )

    def _on_multi_pose_scan_workspaces(self) -> None:
        if not (self.is_real_mode and self.real_ctrl.is_connected):
            self._on_auto_detect_current_view_workspace()
            return
        ans = QMessageBox.question(
            self,
            "多视角自动巡检",
            "将以低速依次前往 3 个高空俯视位自动发现 ArUco/托盘工作区。确认工作台已清场？",
            QMessageBox.Yes | QMessageBox.Cancel,
        )
        if ans != QMessageBox.Yes:
            return

        def _task(_robot, ctrl: RealRobotController):
            found_all: Dict[str, WorkspaceZone] = {}
            for name, q_pose in DEFAULT_SCAN_POSES_DEG:
                self.sig_scan_progress.emit(f"🔍 巡检中：前往 [{name}]...")
                if not ctrl._execute_firmware_move(q_pose, gripper=None, speed=18.0, wait_done=True):
                    self.sig_scan_done.emit([], "巡检被中止")
                    return
                time.sleep(0.45)
                pkt = self.d405_worker.get_latest()
                if pkt is None:
                    continue
                ctrl._poll_once(include_pose=False)
                t = ctrl.get_telemetry()
                T_b_cam = make_T(np.asarray(t.link6_xmat).reshape(3, 3), t.link6_pos) @ self.T_link6_cam_cv
                z_a, ov = self.ws_mgr.detect_aruco_zones_in_frame(pkt.rgb, pkt.depth_m, pkt.intrinsics, T_b_cam, scan_joints_deg=t.angles_deg)
                self._latest_aruco_overlays = ov
                z_p = self.ws_mgr.detect_planar_tray_zones_in_frame(pkt.depth_m, pkt.intrinsics, T_b_cam, base_table_z_m=self.safety.global_table_z_m, scan_joints_deg=t.angles_deg)
                for z in z_a + z_p:
                    found_all[z.zone_id] = z
            self.sig_scan_done.emit(list(found_all.values()), f"✓ 3 视角巡检完成，共发现 {len(found_all)} 个工作区！")

        self.real_ctrl.run_custom_task(_task)

    def _handle_scan_done(self, found: List[WorkspaceZone], summary: str) -> None:
        if not found:
            QMessageBox.information(self, "工作区巡检结果", summary)
            return
        ok = self._commit_workspace_mutation(
            op_type="batch_add_and_activate",
            target_zone=found[0],
            zones_to_add=list(found),
            success_msg=summary,
            failure_prefix="巡检工作区未生效",
        )
        if ok:
            QMessageBox.information(self, "工作区巡检结果", summary)
        else:
            fault = self._current_workspace_fault() or "工作区应用或持久化失败"
            QMessageBox.warning(
                self,
                "工作区巡检未生效",
                f"巡检发现 {len(found)} 个工作区，但激活或保存失败，已保持旧工作区配置（可修正后重试）：\n{fault}",
            )

    def _refresh_workspace_ui(self, apply_active: bool = False) -> None:
        zones = list(self.ws_mgr.zones.values())
        active_id = self.ws_mgr.active_zone_id

        self.top_ws_combo.blockSignals(True)
        self.top_ws_combo.clear()
        sel_idx = 0
        for idx, z in enumerate(zones):
            self.top_ws_combo.addItem(z.label, z.zone_id)
            if z.zone_id == active_id:
                sel_idx = idx
        self.top_ws_combo.setCurrentIndex(sel_idx)
        self.top_ws_combo.blockSignals(False)

        wt = self.adv_dialog.ws_table
        wt.setRowCount(len(zones))
        for r, z in enumerate(zones):
            sx, sy = z.size_xy_cm
            prefix = "★ " if z.zone_id == active_id else ""
            wt.setItem(r, 0, QTableWidgetItem(prefix + z.label))
            wt.setItem(r, 1, QTableWidgetItem(f"{sx:.0f} × {sy:.0f}"))
            wt.setItem(r, 2, QTableWidgetItem(f"{z.z_table_m*1000:+.1f}"))
            wt.setItem(r, 3, QTableWidgetItem(z.source))
            wt.item(r, 0).setData(Qt.UserRole, z.zone_id)

        if apply_active:
            self._apply_active_workspace_to_all(self.ws_mgr.get_active())

    def _is_real_connected(self) -> bool:
        return bool(getattr(self, "is_real_mode", False)) and bool(
            getattr(getattr(self, "real_ctrl", None), "is_connected", False)
        )

    def _current_workspace_fault(self) -> str:
        real_fault = getattr(self, "_real_workspace_fault", "")
        if isinstance(real_fault, str) and real_fault:
            return real_fault
        ws_fault = getattr(self, "_workspace_fault", "")
        if isinstance(ws_fault, str) and ws_fault:
            return ws_fault
        return ""

    def _show_status_message(self, message: str) -> None:
        try:
            sb = self.statusBar()
            if sb is not None:
                sb.showMessage(message)
        except Exception:
            pass

    def _update_workspace_retry_ui(self) -> None:
        has_pending = (
            getattr(self, "_pending_workspace_op", None) is not None
            or getattr(self, "_pending_real_workspace", None) is not None
        )
        fault = self._current_workspace_fault()
        tip = fault or "重试上次未生效或未保存的工作区变更"
        btn = getattr(self, "retry_ws_btn", None)
        if btn is not None:
            try:
                btn.setVisible(has_pending)
                btn.setEnabled(has_pending)
                btn.setToolTip(tip)
            except Exception:
                pass
        act = getattr(self, "act_ws_retry", None)
        if act is not None:
            try:
                act.setEnabled(has_pending)
                act.setToolTip(tip)
            except Exception:
                pass

    def _clear_workspace_pending_and_fault(self) -> None:
        self._pending_workspace_op = None
        self._pending_real_workspace = None
        self._real_workspace_fault = ""
        self._workspace_fault = ""
        self._update_workspace_retry_ui()

    def _record_workspace_failure(
        self,
        pending_op: Dict[str, Any],
        fault_msg: str,
        *,
        set_real_pending: bool = True,
        show_banner: bool = False,
    ) -> None:
        msg = str(fault_msg or "工作区应用或持久化失败")
        self._pending_workspace_op = dict(pending_op)
        self._workspace_fault = msg
        target_zone = pending_op.get("target_zone")
        if set_real_pending and self._is_real_connected():
            self._real_workspace_fault = msg
            if target_zone is not None:
                self._pending_real_workspace = target_zone
        if show_banner:
            self._override_safety_banner("danger", msg, 5.0)
        failure_prefix = str(pending_op.get("failure_prefix", "") or "工作区变更未生效")
        self._show_status_message(f"⚠ {failure_prefix}：{msg}")
        self._update_workspace_retry_ui()

    def _persist_workspace_op(self, op: Dict[str, Any]) -> None:
        op_type = str(op.get("op_type", ""))
        target_zone: Optional[WorkspaceZone] = op.get("target_zone")
        if op_type == "add_and_activate":
            if target_zone is None:
                raise ValueError("Missing target workspace zone")
            global_table_z_m = op.get("global_table_z_m")
            if global_table_z_m is not None:
                self.ws_mgr.add_or_update(
                    target_zone,
                    activate=True,
                    save_yaml=True,
                    global_table_z_m=global_table_z_m,
                )
            else:
                self.ws_mgr.add_or_update(target_zone, activate=True, save_yaml=True)
        elif op_type == "batch_add_and_activate":
            zones_to_add = list(op.get("zones_to_add") or [])
            if not zones_to_add or target_zone is None:
                raise ValueError("Missing workspace zones for batch activation")
            if hasattr(self.ws_mgr, "add_or_update_many"):
                self.ws_mgr.add_or_update_many(
                    zones_to_add,
                    active_zone_id=target_zone.zone_id,
                    save_yaml=True,
                )
            else:
                old_zones = dict(self.ws_mgr.zones)
                old_active = self.ws_mgr.active_zone_id
                try:
                    for z in zones_to_add:
                        self.ws_mgr.add_or_update(z, activate=False, save_yaml=False)
                    self.ws_mgr.set_active(target_zone.zone_id, save_yaml=True)
                except Exception:
                    self.ws_mgr.zones = old_zones
                    self.ws_mgr.active_zone_id = old_active
                    raise
        elif op_type == "activate":
            if target_zone is None:
                raise ValueError("Missing target workspace zone")
            if target_zone.zone_id in self.ws_mgr.zones:
                self.ws_mgr.set_active(target_zone.zone_id, save_yaml=True)
            else:
                self.ws_mgr.add_or_update(target_zone, activate=True, save_yaml=True)
        elif op_type == "delete_active":
            del_id = str(op.get("delete_zone_id", ""))
            if not del_id or target_zone is None:
                raise ValueError("Missing delete target workspace id")
            if isinstance(self.ws_mgr, WorkspaceManager):
                deleted = self.ws_mgr.delete(del_id, save_yaml=True, next_active_id=target_zone.zone_id)
            else:
                deleted = self.ws_mgr.delete(del_id, save_yaml=True)
            if not deleted:
                raise ValueError(f"Workspace delete rejected: {del_id}")
        elif op_type == "delete_inactive":
            del_id = str(op.get("delete_zone_id", ""))
            if not del_id or not self.ws_mgr.delete(del_id, save_yaml=True):
                raise ValueError(f"Workspace delete rejected: {del_id}")
        else:
            raise ValueError(f"Unsupported workspace operation: {op_type}")

    def _commit_workspace_mutation(
        self,
        *,
        op_type: str,
        target_zone: WorkspaceZone,
        zones_to_add: Optional[List[WorkspaceZone]] = None,
        delete_zone_id: Optional[str] = None,
        success_msg: str = "",
        failure_prefix: str = "工作区变更未生效",
        global_table_z_m: Optional[float] = None,
    ) -> bool:
        pending_op: Dict[str, Any] = {
            "op_type": op_type,
            "target_zone": WorkspaceManager._clone_zone(target_zone),
            "zones_to_add": [WorkspaceManager._clone_zone(z) for z in (zones_to_add or [])],
            "delete_zone_id": delete_zone_id,
            "success_msg": success_msg,
            "failure_prefix": failure_prefix,
            "global_table_z_m": global_table_z_m,
            "needs_apply": op_type != "delete_inactive",
        }
        return self._execute_workspace_op(pending_op, is_retry=False)

    def _execute_workspace_op(self, pending_op: Dict[str, Any], *, is_retry: bool) -> bool:
        op = dict(pending_op)
        op_type = str(op.get("op_type", ""))
        target_zone: Optional[WorkspaceZone] = op.get("target_zone")
        del_id = op.get("delete_zone_id")

        if op_type in ("delete_active", "delete_inactive"):
            can_del = (
                self.ws_mgr.can_delete(str(del_id))
                if hasattr(self.ws_mgr, "can_delete")
                else (str(del_id) in self.ws_mgr.zones and len(self.ws_mgr.zones) > 1)
            )
            if not del_id or not can_del:
                self._record_workspace_failure(
                    op,
                    f"目标工作区 [{del_id}] 不可删除（不存在或仅剩最后一个工作区）",
                    set_real_pending=(op_type != "delete_inactive"),
                    show_banner=True,
                )
                return False

        raw_global_z = op.get("global_table_z_m")
        parsed_global_z: Optional[float] = None
        if raw_global_z is not None:
            try:
                parsed_global_z = finite_number(raw_global_z, "global_table_z_m")
            except (TypeError, ValueError, OverflowError) as exc:
                self._record_workspace_failure(
                    op,
                    f"全局桌高参数无效，未应用：{exc}",
                    set_real_pending=(op_type != "delete_inactive"),
                    show_banner=True,
                )
                return False

        if op_type != "delete_inactive":
            if target_zone is None:
                self._record_workspace_failure(op, "缺少待应用的目标工作区", show_banner=True)
                return False
            prev_real_fault = getattr(self, "_real_workspace_fault", "")
            prev_ws_fault = getattr(self, "_workspace_fault", "")
            self._real_workspace_fault = ""
            self._workspace_fault = ""
            applied = bool(self._apply_active_workspace_to_all(target_zone))
            if not applied:
                op["needs_apply"] = True
                apply_fault = (
                    getattr(self, "_real_workspace_fault", "")
                    or getattr(self, "_workspace_fault", "")
                )
                fault_msg = (
                    apply_fault
                    or (
                        getattr(self.real_ctrl, "workspace_fault", "")
                        if self._is_real_connected()
                        else ""
                    )
                    or prev_real_fault
                    or prev_ws_fault
                    or "工作区应用被阻断，已保持旧配置"
                )
                self._record_workspace_failure(
                    op,
                    fault_msg,
                    set_real_pending=True,
                    show_banner=not bool(apply_fault),
                )
                return False
            op["needs_apply"] = False

        effective_global_z: Optional[float] = parsed_global_z
        if effective_global_z is not None:
            cur_global_z = getattr(self.safety, "global_table_z_m", None)
            if cur_global_z is not None:
                try:
                    effective_global_z = max(
                        finite_number(cur_global_z, "global_table_z_m"),
                        effective_global_z,
                    )
                except (TypeError, ValueError, OverflowError):
                    pass

        persist_op = op
        if effective_global_z is not None:
            persist_op = dict(op)
            persist_op["global_table_z_m"] = effective_global_z

        try:
            self._persist_workspace_op(persist_op)
        except Exception as exc:
            err_msg = f"工作区写盘失败，已保持旧管理器与旧磁盘配置，可重试：{exc}"
            self._record_workspace_failure(
                op,
                err_msg,
                set_real_pending=(op_type != "delete_inactive"),
                show_banner=True,
            )
            return False

        if effective_global_z is not None:
            self.safety.global_table_z_m = effective_global_z

        if op_type == "delete_inactive":
            cur_pending = getattr(self, "_pending_workspace_op", None)
            if isinstance(cur_pending, dict) and cur_pending.get("op_type") == "delete_inactive":
                self._pending_workspace_op = None
                self._workspace_fault = ""
            self._update_workspace_retry_ui()
        else:
            self._clear_workspace_pending_and_fault()

        self._refresh_workspace_ui(apply_active=False)

        success_msg = str(op.get("success_msg", "") or "")
        if is_retry:
            if success_msg:
                retry_msg = f"↻ 重试成功：{success_msg}"
            elif target_zone is not None:
                retry_msg = f"↻ 重试成功：已生效并保存工作区 [{target_zone.label}]"
            else:
                retry_msg = "↻ 工作区重试成功并已持久化"
            self._show_status_message(retry_msg)
            if op_type != "delete_inactive":
                self._override_safety_banner("ok", retry_msg, 3.0)
        elif success_msg:
            self._show_status_message(success_msg)

        return True

    def retry_pending_workspace(self) -> bool:
        """明确重试上次因切换阻断或写盘失败而挂起的工作区变更（不自动静默重试）。"""
        pending_op = getattr(self, "_pending_workspace_op", None)
        if pending_op is None:
            pending_zone = getattr(self, "_pending_real_workspace", None)
            if pending_zone is None:
                self._show_status_message("当前没有待重试的工作区变更")
                self._update_workspace_retry_ui()
                return False
            pending_op = {
                "op_type": "activate",
                "target_zone": WorkspaceManager._clone_zone(pending_zone),
                "zones_to_add": [],
                "delete_zone_id": None,
                "success_msg": f"✓ 已切换工作区 [{pending_zone.label}]",
                "failure_prefix": "重试工作区切换未生效",
                "global_table_z_m": None,
                "needs_apply": True,
            }
        else:
            pending_op = dict(pending_op)
            if pending_op.get("op_type") != "delete_inactive":
                pending_op["needs_apply"] = True
        return self._execute_workspace_op(pending_op, is_retry=True)

    def _on_retry_pending_workspace(self) -> bool:
        return self.retry_pending_workspace()

    def _apply_active_workspace_to_all(self, z: WorkspaceZone) -> bool:
        self._selected_workspace_id = str(z.zone_id)
        if self._is_real_connected():
            # 真机在线时必须经控制器统一执行取消、反馈校验、新约束核验与原子提交，禁止先直接改共享安全对象
            res = self.real_ctrl.switch_workspace(
                z.zone_id, z.label, z.x_min, z.x_max, z.y_min, z.y_max, z.z_table_m, z.z_clearance_m
            )
            if not res.ok:
                self._real_workspace_fault = res.reason
                self._workspace_fault = res.reason
                self._pending_real_workspace = z
                if res.bounds_committed:
                    self._active_workspace_id = str(res.active_workspace.get("workspace_id", ""))
                self._override_safety_banner("danger", f"真机工作区切换阻断 [{res.error_code}]: {res.reason}", 5.0)
                return False
            self._real_workspace_fault = ""
            self._workspace_fault = ""
            self._pending_real_workspace = None
            self._active_workspace_id = str(res.active_workspace.get("workspace_id", z.zone_id))
            if getattr(self, "_sim_started", False):
                self._send_sim_cmd(
                    {
                        "type": "set_active_workspace",
                        "zone_id": z.zone_id, "label": z.label,
                        "x_min": z.x_min, "x_max": z.x_max,
                        "y_min": z.y_min, "y_max": z.y_max,
                        "z_table_m": z.z_table_m, "z_clearance_m": z.z_clearance_m,
                    }
                )
            return True

        try:
            self.safety.apply_workspace_bounds(
                z.zone_id, z.label, z.x_min, z.x_max, z.y_min, z.y_max, z.z_table_m, z.z_clearance_m
            )
        except (TypeError, ValueError, OverflowError) as exc:
            err_msg = f"工作区参数无效，未应用：{exc}"
            self._workspace_fault = err_msg
            self._override_safety_banner("danger", err_msg, 4.0)
            return False
        if not self._send_sim_cmd(
            {
                "type": "set_active_workspace",
                "zone_id": z.zone_id, "label": z.label,
                "x_min": z.x_min, "x_max": z.x_max,
                "y_min": z.y_min, "y_max": z.y_max,
                "z_table_m": z.z_table_m, "z_clearance_m": z.z_clearance_m,
            }
        ):
            err_msg = "仿真工作区尚未入队，暂停接收新运动请求"
            self._workspace_fault = err_msg
            self._override_safety_banner("danger", err_msg, 3.0)
            return False
        self._workspace_fault = ""
        self._active_workspace_id = str(z.zone_id)
        return True

    def _on_top_ws_changed(self, idx: int) -> None:
        zid = self.top_ws_combo.itemData(idx)
        if not zid:
            return
        zid_str = str(zid)
        z = self.ws_mgr.zones.get(zid_str)
        if z is None:
            return
        self._commit_workspace_mutation(
            op_type="activate",
            target_zone=z,
            success_msg=f"✓ 已切换工作区 [{z.label}]",
            failure_prefix="切换工作区未生效",
        )

    def _selected_adv_ws_id(self) -> Optional[str]:
        wt = self.adv_dialog.ws_table
        r = wt.currentRow()
        if r < 0:
            return None
        it = wt.item(r, 0)
        return str(it.data(Qt.UserRole)) if it else None

    def _on_activate_selected_ws(self) -> None:
        zid = self._selected_adv_ws_id()
        if not zid:
            return
        z = self.ws_mgr.zones.get(zid)
        if z is None:
            return
        self._commit_workspace_mutation(
            op_type="activate",
            target_zone=z,
            success_msg=f"✓ 已激活工作区 [{z.label}]",
            failure_prefix="激活工作区未生效",
        )

    def _on_goto_selected_ws_scan(self) -> None:
        zid = self._selected_adv_ws_id() or self.ws_mgr.active_zone_id
        z = self.ws_mgr.zones.get(zid)
        if z and z.scan_joints_deg:
            self._dispatch_joint_or_gripper(joints_deg=list(z.scan_joints_deg), sync_plan=True)

    def _on_delete_selected_ws(self) -> None:
        zid = self._selected_adv_ws_id()
        if not zid:
            return
        can_del = (
            self.ws_mgr.can_delete(zid)
            if hasattr(self.ws_mgr, "can_delete")
            else (zid in self.ws_mgr.zones and len(self.ws_mgr.zones) > 1)
        )
        if not can_del:
            return
        if zid == self.ws_mgr.active_zone_id:
            next_zone = (
                self.ws_mgr.preview_delete_next_active(zid)
                if hasattr(self.ws_mgr, "preview_delete_next_active")
                else next((z for k, z in self.ws_mgr.zones.items() if k != zid), None)
            )
            if next_zone is None:
                return
            self._commit_workspace_mutation(
                op_type="delete_active",
                target_zone=next_zone,
                delete_zone_id=zid,
                success_msg=f"✓ 已删除当前工作区 [{zid}] 并切换至 [{next_zone.label}]",
                failure_prefix="删除当前工作区未生效",
            )
            return
        self._commit_workspace_mutation(
            op_type="delete_inactive",
            target_zone=self.ws_mgr.get_active(),
            delete_zone_id=zid,
            success_msg=f"✓ 已删除工作区 [{zid}]",
            failure_prefix="删除工作区未生效",
        )

    # ==================================================================
    # 9. 高级弹窗回调：MIT 调参、自动校准、FK 核验、手眼标定、压触热插拔
    # ==================================================================
    def _apply_mit_preset(self, key: str) -> None:
        preset = self.safety.mit_presets.get(key)
        if preset:
            self.adv_dialog.write_mit_gains(preset["kp"], preset["kd"])
            self._on_apply_mit_gains()

    def _on_mit_ff_changed(self) -> None:
        ad = self.adv_dialog
        self.real_ctrl.set_gravity_comp(ad.mit_ff_chk.isChecked(), ad.mit_ff_sb.value())
        self.real_ctrl.set_feedforward_flags(
            friction_enabled=ad.mit_fric_chk.isChecked(),
            inertia_enabled=ad.mit_iner_chk.isChecked(),
        )

    def _on_apply_mit_gains(self) -> None:
        kp7, kd7 = self.adv_dialog.read_mit_gains()
        self.adv_dialog.write_mit_gains(kp7, kd7)
        self.real_ctrl.set_mit_gains(kp7, kd7, apply_now=True)
        self._send_sim_cmd({"type": "set_mit_gains_per_joint", "kp": kp7, "kd": kd7})
        self.statusBar().showMessage(f"✓ 已下发 MIT 逐关节增益：Kp={[int(x) for x in kp7]}, Kd={kd7}")

    def _on_save_mit_gains(self) -> None:
        kp7, kd7 = self.adv_dialog.read_mit_gains()
        self.safety.save_mit_gains_to_yaml(kp7, kd7, gravity_scale=self.adv_dialog.mit_ff_sb.value())
        QMessageBox.information(self, "已保存", "逐关节 MIT 增益与重力前馈比例已写入 safety_limits.yaml。")

    def _on_speed_band_row_clicked(self, _row: int, _col: int) -> None:
        bkey = self.adv_dialog.selected_speed_band()
        entry = self.safety.mit_speed_table.get(bkey)
        if entry:
            self.adv_dialog.write_mit_gains(entry["kp"], entry["kd"])
            self.adv_dialog.mit_ff_sb.setValue(float(entry.get("gravity_scale", 0.65)))

    def _set_calib_buttons_busy(self, busy: bool) -> None:
        ad = self.adv_dialog
        ad.calib_sel_band_btn.setEnabled(not busy)
        ad.calib_all_bands_btn.setEnabled(not busy)
        ad.bench_start_btn.setEnabled(not busy)
        ad.sysid_full_btn.setEnabled(not busy)
        ad.sysid_payload_btn.setEnabled(not busy)
        ad.tune_abort_btn.setEnabled(busy)

    def _on_start_full_sysid(self) -> None:
        if not (self.is_real_mode and self.real_ctrl.is_connected):
            QMessageBox.information(self, "提示", "请先连接真机 (MIT 模式) 后再运行 15 秒动力学/摩擦辨识。")
            return
        ad = self.adv_dialog
        if QMessageBox.warning(
            self,
            "15 秒真机动力学/摩擦 SysID 确认",
            "将在高空安全区执行 15 秒全 6 关节平滑多频傅里叶激励，自动辨识：\n"
            "• 真实重力比例与末端 D405/支架/触觉皮肤负载质量与质心；\n"
            "• 各轴库仑静摩擦与粘性摩擦（彻底消除低速卡顿）；\n"
            "• 等效反射转动惯量（为贝叶斯 PD 寻优提供物理临界阻尼先验）。\n"
            "结果自动保存至 hardware/calibration/dynamics_sysid.yaml，中途随时可按 Esc 急停。\n\n确认工作台已清场并开始吗？",
            QMessageBox.Ok | QMessageBox.Cancel,
        ) != QMessageBox.Ok:
            return
        self._set_calib_buttons_busy(True)

        def _task(_robot, ctrl: RealRobotController):
            rep = self.sysid_runner.run_full_sysid(
                ctrl,
                profile_id="with_d405_tactile",
                label="腕部 D405 + 支架 + 60点触觉皮肤",
                on_progress=lambda m: self.sig_sysid_progress.emit(m),
            )
            self.sig_sysid_done.emit(rep)

        self.real_ctrl.run_custom_task(_task)

    def _on_start_quick_payload(self) -> None:
        if not (self.is_real_mode and self.real_ctrl.is_connected):
            QMessageBox.information(self, "提示", "请先连接真机 (MIT 模式) 后再运行 3 秒末端负载快检。")
            return
        ad = self.adv_dialog
        if QMessageBox.warning(
            self,
            "3 秒末端负载快检确认",
            "将在高空切换 3 个手腕姿态采集静态力矩，仅重算末端负载质量与质心（保留已有摩擦/惯量参数），\n"
            "适合拆装相机、指垫或夹持标定板后快速修正重力补偿。确认开始吗？",
            QMessageBox.Ok | QMessageBox.Cancel,
        ) != QMessageBox.Ok:
            return
        self._set_calib_buttons_busy(True)

        def _task(_robot, ctrl: RealRobotController):
            rep = self.sysid_runner.run_quick_payload_recheck(
                ctrl,
                on_progress=lambda m: self.sig_sysid_progress.emit(m),
            )
            self.sig_sysid_done.emit(rep)

        self.real_ctrl.run_custom_task(_task)

    def _handle_sysid_done(self, rep: SysIDReport) -> None:
        self._set_calib_buttons_busy(False)
        self.adv_dialog.tune_status_lbl.setText(rep.summary)
        if rep.ok and rep.profile is not None:
            self.adv_dialog.refresh_sysid_status(rep.profile)
            self.adv_dialog.mit_ff_sb.blockSignals(True)
            self.adv_dialog.mit_ff_sb.setValue(float(rep.profile.ff_gravity_ratio))
            self.adv_dialog.mit_ff_sb.blockSignals(False)
            QMessageBox.information(self, "真机动力学辨识完成", rep.summary)
        else:
            QMessageBox.warning(self, "真机动力学辨识未完成", rep.summary)

    def _start_closed_loop_bands(self, band_keys: List[str], title: str) -> None:
        if not (self.is_real_mode and self.real_ctrl.is_connected):
            QMessageBox.information(self, "提示", "请先连接真机 (MIT 模式) 后再启动闭环自动校准。")
            return
        ad = self.adv_dialog
        tgt_score = ad.target_score_sb.value()
        max_it = ad.tune_rounds_sb.value()
        if QMessageBox.warning(
            self,
            title,
            f"即将对速度段 {band_keys} 自动执行闭环校准：\n"
            f"• 每轮自动跑 6 关节+夹爪平稳度验证 → 自动更新 Kp/Kd/重力前馈 → 复测；\n"
            f"• 综合评分达 ≥{tgt_score:.0f} 分（或达 {max_it} 轮最优）即自动敲定并保存至 YAML；\n"
            f"• 中途可随时按 Esc 急停，已完成的速度段会自动保留。\n\n确认工作台已清场并开始吗？",
            QMessageBox.Ok | QMessageBox.Cancel,
        ) != QMessageBox.Ok:
            return

        ad.tune_table.setRowCount(0)
        ad.telemetry_widget.clear()
        self._set_calib_buttons_busy(True)

        def _task(_robot, ctrl: RealRobotController):
            res = self.autotuner.run_closed_loop_speed_calibration(
                ctrl,
                band_keys=band_keys,
                target_score=tgt_score,
                max_iters_per_band=max_it,
                on_progress=lambda m, rep: self.sig_band_calib_progress.emit(m, rep),
                on_band_saved=lambda bk, sc, kp, kd, gs: self.sig_band_saved.emit(bk, sc, kp, kd, gs),
            )
            self.sig_band_calib_done.emit(res)

        self.real_ctrl.run_custom_task(_task)

    def _on_start_selected_band_calib(self) -> None:
        bkey = self.adv_dialog.selected_speed_band()
        self._start_closed_loop_bands([bkey], f"闭环校准速度段 [{bkey}]")

    def _on_start_all_bands_calib(self) -> None:
        keys = self.safety.get_speed_band_keys()
        self._start_closed_loop_bands(keys, f"一键全速度段自动建表 ({keys[0]} ~ {keys[-1]})")

    def _on_start_smoothness_benchmark(self) -> None:
        if not (self.is_real_mode and self.real_ctrl.is_connected):
            QMessageBox.information(self, "提示", "请先连接真机 (MIT 模式) 后再运行平稳度验证轨迹。")
            return
        ad = self.adv_dialog
        self._on_apply_mit_gains()
        spd = float(self.speed_slider.value())
        if QMessageBox.warning(
            self,
            "全关节 + 夹爪平稳度验证确认",
            f"将以当前速度 speed={spd:.0f} 执行全 6 关节 + 夹爪联合平稳度与抗下坠验证。\n"
            f"请确认工作台已清场、随时可按 Esc 急停，开始验证吗？",
            QMessageBox.Ok | QMessageBox.Cancel,
        ) != QMessageBox.Ok:
            return
        ad.tune_table.setRowCount(0)
        ad.telemetry_widget.clear()
        self._set_calib_buttons_busy(True)

        def _task(_robot, ctrl: RealRobotController):
            rep = self.autotuner.run_smoothness_benchmark(
                ctrl, speed_setting=spd, on_progress=lambda m: self.sig_bench_progress.emit(m)
            )
            self.sig_bench_done.emit(rep)

        self.real_ctrl.run_custom_task(_task)

    def _on_abort_autotune(self) -> None:
        self.autotuner.abort()
        self.sysid_runner.abort()
        self.real_ctrl.estop()

    def _populate_benchmark_table(self, rep: SmoothnessBenchmarkReport) -> None:
        ad = self.adv_dialog
        ad.tune_table.setRowCount(0)
        for m in rep.per_joint:
            r = ad.tune_table.rowCount()
            ad.tune_table.insertRow(r)
            vals = [
                f"J{m.joint_idx+1}",
                f"{m.kp_tested:.0f}/{m.kd_tested:.2f}",
                f"{m.track_rms_deg:.2f}°",
                f"{m.vel_ripple_deg_s:.1f}",
                f"{m.torque_ripple_nm:.2f}",
                f"{m.smoothness_score:.0f}",
                f"{m.diagnosis} → {m.advice}",
            ]
            for c, txt in enumerate(vals):
                ad.tune_table.setItem(r, c, QTableWidgetItem(txt))
        r = ad.tune_table.rowCount()
        ad.tune_table.insertRow(r)
        z_ok = "✓ 抗下坠优秀" if rep.gripper_z_droop_mm <= 1.5 else "⚠ 自动提升重力前馈"
        g_vals = [
            "M7 夹爪",
            f"{rep.kp7_used[6]:.0f}/{rep.kd7_used[6]:.2f}",
            f"Z下坠 {rep.gripper_z_droop_mm:.2f}mm",
            f"爪差 {rep.gripper_max_err:.0f}",
            f"前馈 {rep.gravity_scale_used:.2f}",
            f"总分 {rep.overall_score:.0f}",
            f"{rep.grade} | {z_ok}",
        ]
        for c, txt in enumerate(g_vals):
            ad.tune_table.setItem(r, c, QTableWidgetItem(txt))
        ad.telemetry_widget.load_benchmark_curves(
            rep.timestamps, rep.q_target_deg, rep.q_actual_deg, rep.torques_nm, summary_text=rep.summary
        )

    def _handle_band_calib_progress(self, msg: str, rep: Optional[SmoothnessBenchmarkReport]) -> None:
        self.adv_dialog.tune_status_lbl.setText(msg)
        if rep is not None and rep.ok:
            self._populate_benchmark_table(rep)

    def _handle_band_saved(self, bkey: str, score: float, kp7: List[float], kd7: List[float], g_scale: float) -> None:
        self.adv_dialog.write_mit_gains(kp7, kd7)
        self.adv_dialog.mit_ff_sb.blockSignals(True)
        self.adv_dialog.mit_ff_sb.setValue(g_scale)
        self.adv_dialog.mit_ff_sb.blockSignals(False)
        self.adv_dialog.refresh_speed_band_table(active_band=bkey)
        self.statusBar().showMessage(f"✓ 速度段 [{bkey}] 已自动敲定并保存 (平稳分 {score:.1f}/100)")

    def _handle_band_calib_done(self, res: SpeedBandCalibResult) -> None:
        self._set_calib_buttons_busy(False)
        self.adv_dialog.tune_status_lbl.setText(res.summary)
        self._on_speed_changed(self.speed_slider.value())
        if res.last_report is not None and res.last_report.ok:
            self._populate_benchmark_table(res.last_report)
        QMessageBox.information(self, "速度段 MIT 自动闭环校准完成", res.summary)

    def _handle_smoothness_benchmark_done(self, rep: SmoothnessBenchmarkReport) -> None:
        self._set_calib_buttons_busy(False)
        self.adv_dialog.tune_status_lbl.setText(rep.summary)
        if rep.ok and rep.per_joint:
            self._populate_benchmark_table(rep)
            QMessageBox.information(self, "全关节 + 夹爪平稳度验证报告", rep.summary)
        else:
            QMessageBox.warning(self, "平稳度验证未完成", rep.summary)

    def _on_run_fk_audit(self) -> None:
        robot_api = self.real_ctrl.robot_api if self.is_real_mode else None
        rep = self._kin_verifier.run_audit(current_joints_deg=self.latest_angles_deg, robot_api=robot_api, save_yaml=True)
        self.adv_dialog.fk_result_lbl.setText(rep.summary)
        self.adv_dialog.fk_result_lbl.setStyleSheet("color: #3fb950;" if rep.passed else "color: #f85149;")
        lines = [rep.summary, ""] + [
            f"• {c.label}: tool0 差={c.tool0_pos_diff_mm:.2f} mm / {c.tool0_rot_diff_deg:.2f}°" for c in rep.comparisons
        ]
        QMessageBox.information(self, "结构一致性核验", "\n".join(lines))

    def _on_fit_table_height(self) -> None:
        _, depth_m, intr, _ = self._get_active_wrist_rgbd_and_pose("left")
        if depth_m is None or intr is None:
            QMessageBox.warning(self, "无深度帧", "请确保腕部 D405 在线且俯视桌面。")
            return
        self._current_T_base_cam_cv()
        ok, tz_m, _, msg = fit_table_height_from_depth(depth_m, intr, self.latest_link6_T, self.T_link6_cam_cv, save_yaml=False)
        self.adv_dialog.he_status_lbl.setText(msg)
        if ok:
            try:
                tz_val = finite_number(tz_m, "table_z_m")
            except (TypeError, ValueError, OverflowError) as exc:
                self._override_safety_banner("danger", f"拟合桌高无效，未应用：{exc}", 4.0)
                return
            z = self.ws_mgr.get_active()
            cand = WorkspaceZone(**{**z.__dict__, "z_table_m": tz_val, "scan_joints_deg": list(z.scan_joints_deg)})
            self._commit_workspace_mutation(
                op_type="add_and_activate",
                target_zone=cand,
                zones_to_add=[cand],
                success_msg=f"✓ 已应用并保存桌高 Z={tz_val:+.4f}m",
                failure_prefix="拟合桌高未生效",
                global_table_z_m=tz_val,
            )

    def _on_apply_bracket_extrinsic(self) -> None:
        sbs = self.adv_dialog.he_sbs
        pos_m = [sbs[0].value() / 1000.0, sbs[1].value() / 1000.0, sbs[2].value() / 1000.0]
        rpy_deg = [sbs[3].value(), sbs[4].value(), sbs[5].value()]
        self.T_link6_cam_cv = make_T(rpy_deg_to_rot(rpy_deg), pos_m)
        save_wrist_extrinsic_cv(self.T_link6_cam_cv, method="manual_bracket", calibrated=False)
        self.adv_dialog.he_status_lbl.setText(f"✓ 支架外参已保存 pos={[round(x*1000,1) for x in pos_m]}mm, RPY={rpy_deg}°")

    def _on_generate_charuco_png(self) -> None:
        out = generate_charuco_board_png(also_save_pdf=True)
        pdf_p = out.with_suffix(".pdf")
        msg = f"✓ 已生成 300 DPI A4 ChArUco 标定板 (含 100.0mm 校验尺)：\nPNG: {out}\nPDF: {pdf_p}"
        self.adv_dialog.he_status_lbl.setText(f"✓ 已生成：{pdf_p.name} / {out.name}")
        self.lesson_page.board_hint_lbl.setText(f"✓ 已保存：{pdf_p}")
        QMessageBox.information(self, "300 DPI A4 标定板已生成", f"{msg}\n\n请按 A4 100% 原始尺寸打印，并用直尺核对底部标尺为 100.0 mm。")

    def _on_capture_hand_eye(self) -> None:
        rgb, _, intr, _ = self._get_active_wrist_rgbd_and_pose("left")
        if rgb is None or intr is None:
            return
        ok, T_cb, vis, msg = self.hand_eye.detect_board_pose(rgb, intr)
        if not ok or T_cb is None:
            self.adv_dialog.he_status_lbl.setText(f"⚠ {msg}")
            return
        self._current_T_base_cam_cv()
        _, amsg = self.hand_eye.add_sample(self.latest_link6_T, T_cb, self.latest_angles_deg)
        self.adv_dialog.he_cap_btn.setText(f"📷 采集样本 ({len(self.hand_eye.samples)})")
        self.adv_dialog.he_status_lbl.setText(f"{amsg} | {msg}")
        self.left_cam.set_frame(vis, title="手眼标定角点检测")

    def _on_clear_hand_eye(self) -> None:
        self.hand_eye.clear()
        self.adv_dialog.he_cap_btn.setText("📷 采集样本 (0)")

    def _on_solve_hand_eye(self) -> None:
        ok, T_sol, _, msg = self.hand_eye.solve(save_yaml=True)
        self.adv_dialog.he_status_lbl.setText(msg)
        if ok and T_sol is not None:
            self.T_link6_cam_cv = T_sol
            pos_mm = T_sol[:3, 3] * 1000.0
            rpy = rot_to_rpy_deg(T_sol[:3, :3])
            for sb, v in zip(self.adv_dialog.he_sbs, [pos_mm[0], pos_mm[1], pos_mm[2], rpy[0], rpy[1], rpy[2]]):
                sb.setValue(float(v))
        QMessageBox.information(self, "手眼标定结果", msg)

    def _on_connect_tactile(self, lp: str, ls: int, rp: str, rs: int) -> None:
        self.tactile_worker.start(left_port=lp, left_slave=ls, right_port=rp, right_slave=rs)

    def _on_disconnect_tactile(self) -> None:
        self.tactile_worker.stop()
        self.tactile_widget.set_connection_state(False, "压触已断开")

    def _on_zero_tactile(self) -> None:
        self.tactile_worker.trigger_zero()

    def _on_probe_tactile_ports(self) -> None:
        self.tactile_widget.scan_btn.setEnabled(False)
        arm_port = self.port_cb.currentText().strip() or "COM9"

        def _bg():
            found = TactileDriverWorker.probe_ports(exclude_ports=("COM7", "COM9", arm_port))
            self.sig_tactile_probe_done.emit(found)

        threading.Thread(target=_bg, daemon=True).start()

    def _handle_tactile_probe_done(self, found: List[Dict[str, Any]]) -> None:
        self.tactile_widget.scan_btn.setEnabled(True)
        if not found:
            QMessageBox.information(self, "压触扫描", "未探测到电子皮肤（请确认 USB-RS485 已接好并关闭 Synria Desk）。")
            return
        self.tactile_widget.left_port_cb.setCurrentText(str(found[0]["port"]))
        self.tactile_widget.left_slave_sb.setValue(int(found[0]["slave"]))
        if len(found) >= 2:
            self.tactile_widget.right_port_cb.setCurrentText(str(found[1]["port"]))
            self.tactile_widget.right_slave_sb.setValue(int(found[1]["slave"]))

    # ==================================================================
    # 10. 路点表管理 & 修复后的全序列连续回放
    # ==================================================================
    def _refresh_wp_table(self) -> None:
        self.wp_table.setRowCount(len(self.waypoints))
        for r, wp in enumerate(self.waypoints):
            x, y, z = wp["xyz"]
            vals = [str(r + 1), wp["mode"], f"{x:+.3f}", f"{y:+.3f}", f"{z:+.3f}", str(int(round(wp["gripper"])))]
            for c, txt in enumerate(vals):
                self.wp_table.setItem(r, c, QTableWidgetItem(txt))

    def _on_add_waypoint(self) -> None:
        # 记录锁存的期望目标角（避免因重力静差把略下垂的实际角存进去！）
        q_save = self.real_ctrl.get_latched_target_deg() if (self.is_real_mode and self.real_ctrl.is_connected) else list(self.latest_angles_deg)
        self.waypoints.append(
            {
                "mode": self.motion_mode_cb.currentText(),
                "xyz": [round(float(v), 4) for v in self.latest_grasp_pos],
                "joints_deg": [round(float(a), 1) for a in q_save],
                "gripper": float(round(self.latest_gripper, 0)),
                "arch_h": round(float(self.safe_dist_sb.value()), 3),
            }
        )
        self._refresh_wp_table()

    def _on_cycle_wp_mode(self) -> None:
        r = self.wp_table.currentRow()
        if 0 <= r < len(self.waypoints):
            cur = self.waypoints[r]["mode"]
            nxt = VALID_MODES[(VALID_MODES.index(cur) + 1) % len(VALID_MODES)] if cur in VALID_MODES else "MoveL"
            self.waypoints[r]["mode"] = nxt
            self._refresh_wp_table()

    def _on_delete_waypoint(self) -> None:
        r = self.wp_table.currentRow()
        if 0 <= r < len(self.waypoints):
            self.waypoints.pop(r)
            self._refresh_wp_table()

    def _execute_single_waypoint(self, idx: int, wait_real_done: bool = False) -> bool:
        if not (0 <= idx < len(self.waypoints)):
            return False
        wp = self.waypoints[idx]
        self.wp_table.selectRow(idx)
        mode = wp.get("mode", "MoveL")
        if mode in ("MoveL", "Arch"):
            return self._dispatch_cartesian(
                wp["xyz"],
                mode=mode,
                arch_h=float(wp.get("arch_h", self.safe_dist_sb.value())),
                gripper=wp["gripper"],
                wait_real_done=wait_real_done,
            )
        return self._dispatch_joint_or_gripper(
            joints_deg=wp["joints_deg"],
            gripper=wp["gripper"],
            sync_plan=True,
            wait_real_done=wait_real_done,
        )

    def _on_replay_waypoints(self) -> None:
        if not self.waypoints:
            return
        self._replay_active = True
        self._replay_idx = 0
        self._sim_replay_waiting = False
        self._step_replay()

    def _step_replay(self) -> None:
        if not self._replay_active or self._closing:
            return
        if self._replay_idx >= len(self.waypoints):
            self._replay_active = False
            self._sim_replay_waiting = False
            self.statusBar().showMessage(f"✓ 全部 {len(self.waypoints)} 个路点已按顺序连续回放完成！")
            return
        idx = self._replay_idx
        self._replay_idx += 1
        self.statusBar().showMessage(f"▶ 正在回放路点 {idx + 1}/{len(self.waypoints)} [{self.waypoints[idx]['mode']}]...")
        if self.is_real_mode:
            ok = self._execute_single_waypoint(idx, wait_real_done=True)
            if not ok:
                self._replay_active = False
                self.statusBar().showMessage(f"🚨 路点 #{idx + 1} 未通过安全预检，回放中断")
        else:
            ok = self._execute_single_waypoint(idx, wait_real_done=False)
            if not ok:
                self._replay_active = False
                return
            self._sim_replay_waiting = True
            self._sim_replay_t0 = time.perf_counter()

    def _on_real_replay_step_finished(self, success: bool) -> None:
        """Qt 主线程槽函数：真机每走完一个路点由跨线程 Signal 唤醒，自动无缝进入下一个路点！"""
        if not self._replay_active or self._closing:
            return
        if not success:
            self._replay_active = False
            self.statusBar().showMessage("⚠ 路点回放已中止")
            return
        QTimer.singleShot(250, self._step_replay)

    def _on_save_wp_json(self) -> None:
        if not self.waypoints:
            return
        out_dir = Path(r"C:\Robotic\projects\grasp\01_data_collection\configs")
        out_dir.mkdir(parents=True, exist_ok=True)
        fname = str(out_dir / f"waypoints_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.json")
        path, _ = QFileDialog.getSaveFileName(self, "保存路点 JSON", fname, "JSON (*.json)")
        if path:
            Path(path).write_text(
                json.dumps({"robot": "Alicia_M_v1_2", "workspace": self.ws_mgr.active_zone_id, "waypoints": self.waypoints}, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )

    def _on_load_wp_json(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "读取路点 JSON", r"C:\Robotic\projects\grasp\01_data_collection\configs", "JSON (*.json)")
        if not path:
            return
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        self.waypoints = list(raw["waypoints"] if isinstance(raw, dict) and "waypoints" in raw else raw)
        self._refresh_wp_table()

    def _on_export_real_script(self) -> None:
        if not self.waypoints:
            return
        out_dir = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\scripts")
        out_dir.mkdir(parents=True, exist_ok=True)
        fname = str(out_dir / f"safe_real_v4_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.py")
        path, _ = QFileDialog.getSaveFileName(self, "导出安全真机脚本", fname, "Python (*.py)")
        if not path:
            return
        kp7, kd7 = self.adv_dialog.read_mit_gains()
        spd = min(float(self.speed_slider.value()), self.safety.real_max_speed)
        port = self.port_cb.currentText().strip() or "COM9"
        ws = self.ws_mgr.get_active()
        script = f'''"""Alicia-M V5.2 安全真机部署脚本（7段限加加速度 S 曲线柔顺缓启 + SysID 全物理前馈 + 安全停泊）"""
from __future__ import annotations
import argparse, sys
import numpy as np

sys.path.insert(0, r"C:\\Robotic")
sys.path.insert(0, r"C:\\Robotic\\apps")
import alicia_m_sdk
from studio.calibration.dynamics_sysid import DynamicsProfileManager
from studio.core.safety_guard import ARM_JOINTS, SafetyGuard
from studio.core.smooth_motion import stream_scurve_on_alicia_robot
from studio.core.trajectory_planner import TrajectoryPlanner
from studio.sim.scene_builder import build_workbench_model

SAFE_SPEED = {spd:.1f}
MIT_KP = {kp7}
MIT_KD = {kd7}
ZERO = [0.0] * 7
WORKSPACE = {ws.to_yaml_dict()!r}
WAYPOINTS = {json.dumps(self.waypoints, indent=4, ensure_ascii=False)}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="{port}")
    args = ap.parse_args()
    safety = SafetyGuard.load()
    safety.apply_workspace_bounds("{ws.zone_id}", WORKSPACE["label"], WORKSPACE["x_min"], WORKSPACE["x_max"], WORKSPACE["y_min"], WORKSPACE["y_max"], WORKSPACE["z_table_m"], WORKSPACE["z_clearance_m"])
    model, data = build_workbench_model()
    dof_cols = [int(model.joint(j).dofadr[0]) for j in ARM_JOINTS]
    planner = TrajectoryPlanner(model, safety)
    dyn_prof = DynamicsProfileManager().get_active()
    ff_fn = (lambda q, dq, ddq: dyn_prof.compute_feedforward_torque_7(model, data, dof_cols, q, dq, ddq)) if (dyn_prof and dyn_prof.calibrated) else None

    with alicia_m_sdk.create_robot(port=args.port, extended_polling=True) as robot:
        if robot.control_mode.value == "mit":
            robot.initialize_mit_gains(kp=MIT_KP, kd=MIT_KD, torque=ZERO, vel_ref=ZERO)
        try:
            for i, wp in enumerate(WAYPOINTS, 1):
                st = robot.get_robot_state("joint_gripper")
                q_cur = np.asarray(st["angles"], dtype=np.float64)
                mode = wp.get("mode", "MoveL")
                res = planner.plan_cartesian(q_cur, wp["xyz"], mode=mode, arch_clearance_m=wp.get("arch_h", 0.05)) if mode in ("MoveL", "Arch") else planner.plan_joint_sync(q_cur, np.deg2rad(wp["joints_deg"]))
                if not res.ok:
                    raise RuntimeError(f"WP#{{i}} 安全拦截: {{res.reason}}")
                stream_scurve_on_alicia_robot(robot, res.q_path_rad, speed=SAFE_SPEED, kp7=MIT_KP, kd7=MIT_KD, gripper_end=wp["gripper"], ff_fn=ff_fn)
        finally:
            stream_scurve_on_alicia_robot(robot, [np.deg2rad(safety.safe_park_joints_deg)], speed=16.0, kp7=MIT_KP, kd7=MIT_KD, gripper_end=900.0, ff_fn=ff_fn)

if __name__ == "__main__":
    main()
'''
        Path(path).write_text(script, encoding="utf-8")
        self.statusBar().showMessage(f"✓ 已导出真机脚本：{path}")

    # ==================================================================
    # 11. 退出前安全停泊
    # ==================================================================
    def closeEvent(self, event) -> None:
        if self._closing:
            event.accept()
            return
        self._closing = True
        self._poll_timer.stop()
        self.plugin_runner.stop()
        try:
            self.adv_dialog.close()
        except Exception:
            pass
        self._disconnect_real_all(ask_park=True)
        self.stop_evt.set()
        try:
            self.cmd_q.put_nowait({"type": "quit"})
        except Exception:
            pass
        for p in (self._sim_proc, self._d405_sim_proc):
            if p is not None and p.is_alive():
                p.join(timeout=1.5)
                if p.is_alive():
                    p.terminate()
        event.accept()


def launch_qt_studio(launch_viewer: bool = True, enable_d405_sim: bool = True) -> int:
    mp.freeze_support()
    app = QApplication.instance() or QApplication(sys.argv)
    app.setStyleSheet(DARK_STYLESHEET)

    win = AliciaStudioV4Window(launch_viewer=launch_viewer, enable_d405_sim=enable_d405_sim)

    def _handle_sig(_sig, _frame):
        win.close()

    try:
        signal.signal(signal.SIGINT, _handle_sig)
        signal.signal(signal.SIGTERM, _handle_sig)
    except Exception:
        pass

    win.show()
    return app.exec()
