"""
studio_app.py — Alicia-M v1.2 实验室上位机 V3.1（MoveL直线/Arch门型/MoveJ同步 + 可滚路点表格 + 安全护栏）

V3.1 核心升级：
    1. 轨迹规划模式一键切换：默认「MoveL 笛卡尔直线」+ 可选「Arch 门型抬移（可调抬高高度）」与「MoveJ 6轴同步」，
       底层 6 轴严格时间同步起停，彻底解决大跨度移 X + 小幅抬 Z 时腕部滞后下沉擦桌穿模问题！
    2. 全路径中间点安全预检 + MuJoCo 3D 场景 24 点青色轨迹实时预览；不通过则拦截并提示原因。
    3. 右侧保持单页纵览，但将路点区升级为「8 行独立垂直滚动条 Treeview 表格」：
       显示 序号 / 模式(MoveL·Arch·MoveJ) / X / Y / Z / 夹爪，支持鼠标滚轮独立翻阅、双击单步试跑、
       切换单行模式、上移/下移排序、删除单条、保存/读取路点 JSON，回放与导出脚本严格按每条路点模式执行！
"""

from __future__ import annotations

import datetime
import json
import multiprocessing as mp
import queue
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Any, Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.ticker import MultipleLocator
import numpy as np
from PIL import Image, ImageDraw, ImageTk

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

from studio.core.safety_guard import SafetyGuard
from studio.core.trajectory_planner import VALID_MODES
from studio.sim.sim_workers import CAM_H, CAM_W, d405_render_worker, mujoco_sim_worker, unproject_pixel_to_world
from studio.tactile.finger_tactile import AliciaMFingerTactileMapper


CAM_MODE_OPTIONS = [
    ("腕部 + 俯视双 RGB (推荐)", "dual_rgb"),
    ("腕部 D405 (RGB + 深度)", "wrist_rgbd"),
    ("工作台正俯视 (RGB + 深度)", "overhead_rgbd"),
]

GRASPABLE_KEYS = {"red_cube", "blue_cylinder", "green_block"}


class MuJoCoStudioPanel:
    def __init__(self, root: tk.Tk, launch_viewer: bool = True, enable_d405_worker: bool = True) -> None:
        self.root = root
        self.root.title("Alicia-M v1.2 实验室上位机 V3.1 — MoveL直线规划 / 路点表格 / 安全护栏")
        self.root.geometry("1360x890")
        self.root.minsize(1060, 700)

        self.safety = SafetyGuard.load()
        self.tactile_mapper = AliciaMFingerTactileMapper(resolution_mm=0.5)
        self.lim_min_deg = [float(x) for x in self.safety.soft_min_deg]
        self.lim_max_deg = [float(x) for x in self.safety.soft_max_deg]

        ctx = mp.get_context("spawn")
        self.cmd_q: mp.Queue = ctx.Queue(maxsize=48)
        self.state_q: mp.Queue = ctx.Queue(maxsize=2)
        self.d405_qpos_q: mp.Queue = ctx.Queue(maxsize=2)
        self.d405_img_q: mp.Queue = ctx.Queue(maxsize=2)
        self.stop_evt: mp.Event = ctx.Event()

        self._sim_proc: Optional[mp.Process] = None
        self._d405_proc: Optional[mp.Process] = None
        self._launch_viewer = launch_viewer
        self._enable_d405_worker = enable_d405_worker

        self.is_real_mode = False
        self.real_robot: Any = None
        self._fk_model: Any = None
        self._fk_data: Any = None
        self._real_planner: Any = None
        self.is_enabled = True
        self._seq_token = 0

        # 实时状态缓存
        self.latest_angles_deg = [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]
        self.latest_gripper = 1000.0
        self.latest_tool_pos = [0.35, 0.0, 0.21]
        self.latest_grasp_pos = [0.33, 0.0, 0.23]
        self.latest_tool_rpy = [0.0, 40.0, 0.0]
        self.latest_left_contacts: List[Tuple[float, float, float]] = []
        self.latest_right_contacts: List[Tuple[float, float, float]] = []
        self.latest_scene_points: List[Tuple[str, str, List[float]]] = []
        self.latest_traj_busy = False
        self.latest_plan_msg = ""
        self.latest_safety: Dict[str, Any] = {
            "level": "ok",
            "summary": "安全正常 | 软限位与防撞桌护栏已就绪",
            "min_clearance_mm": 180.0,
        }

        # 相机渲染与点选缓存
        self._latest_cam_payload: Optional[Dict[str, Any]] = None
        self._cam_draw_geom: Dict[str, Tuple[int, int, int, int]] = {}
        self._picked_overlay: Optional[Tuple[str, float, float, List[float]]] = None
        self._tk_left_img: Optional[ImageTk.PhotoImage] = None
        self._tk_right_img: Optional[ImageTk.PhotoImage] = None

        # 界面变量
        self.conn_mode_var = tk.StringVar(value="sim")
        self.port_var = tk.StringVar(value="COM9")
        self.ctrl_mode_var = tk.StringVar(value="MIT")
        self.cam_mode_label_var = tk.StringVar(value=CAM_MODE_OPTIONS[0][0])
        self.motion_mode_var = tk.StringVar(value="MoveL")
        self.arch_h_var = tk.DoubleVar(value=0.08)
        self.mocap_ik_var = tk.BooleanVar(value=False)
        self.mocap_orient_var = tk.StringVar(value="vertical")
        self.gravity_comp_var = tk.BooleanVar(value=True)
        self.safety_block_var = tk.BooleanVar(value=self.safety.block_unsafe)
        self.tactile_3d_var = tk.BooleanVar(value=False)
        self.show_taxels_var = tk.BooleanVar(value=True)
        self.show_cam_var = tk.BooleanVar(value=True)

        self.speed_var = tk.DoubleVar(value=30.0)
        self.kp_var = tk.DoubleVar(value=self.safety.mit_kp_default)
        self.kd_var = tk.DoubleVar(value=self.safety.mit_kd_default)
        self.z_offset_var = tk.DoubleVar(value=0.05)

        self.joint_vars = [tk.DoubleVar(value=a) for a in self.latest_angles_deg]
        self.joint_labels: List[tk.Label] = []
        self.gripper_var = tk.DoubleVar(value=1000.0)
        self.gripper_label: Optional[ttk.Label] = None

        self.ik_x_var = tk.StringVar(value="0.280")
        self.ik_y_var = tk.StringVar(value="0.000")
        self.ik_z_var = tk.StringVar(value="0.080")

        self.safety_banner_var = tk.StringVar(value="🛡 安全正常 | 软限位 + 防撞桌 + MoveL 全路径预检已启用")
        self.left_cam_title_var = tk.StringVar(value="腕部 D405 — 彩色图 (左键点选 3D 坐标)")
        self.right_cam_title_var = tk.StringVar(value="工作台正俯视 — 彩色图 (左键点选 3D 坐标)")
        self.pick_info_var = tk.StringVar(value="点选坐标：左键点击摄像头画面拾取精确 (X, Y, Z)，默认 MoveL 直线规划")
        self.left_tac_readout_var = tk.StringVar(value="左指 Link7：0 mN | 0.0 mN/cm² | 无接触")
        self.right_tac_readout_var = tk.StringVar(value="右指 Link8：0 mN | 0.0 mN/cm² | 无接触")
        self.wp_detail_var = tk.StringVar(value="路点详情：共 0 条（双击某行单步试跑，滚轮可独立上下翻阅）")
        self.pose_info_var = tk.StringVar(value="夹持中心 grasp_center: 初始化中...")
        self.status_var = tk.StringVar(value="V3.1 已就绪 — 默认 MoveL 笛卡尔直线 + 6轴时间同步；按 Esc 急停")

        # 结构化路点列表: [{"mode": str, "xyz": [x,y,z], "joints_deg": [6], "gripper": float, "arch_h": float}, ...]
        self.waypoints: List[Dict[str, Any]] = []
        self._updating_sliders = False
        self._slider_dragging = False
        self._closing = False
        self._last_right_w = 0
        self._last_cam_box = (0, 0)
        self._last_contact_sig: Optional[Tuple] = None
        self._blit_bg: Optional[Any] = None
        self._last_scene_sig: Optional[Tuple] = None
        self._ui_alert_override: Optional[Tuple[float, Dict[str, Any]]] = None
        self._last_seen_plan_msg = ""

        self._build_ui()
        self._start_workers()
        self._send_cmd({"type": "cam_config", "enabled": True, "mode": "dual_rgb"})
        self._send_cmd({"type": "set_speed", "speed": float(self.speed_var.get())})
        self._send_cmd({"type": "set_gravity_comp", "enabled": True})
        self._send_cmd({"type": "set_mit_gains", "kp": float(self.kp_var.get()), "kd": float(self.kd_var.get())})
        self._send_cmd({"type": "set_safety_block", "enabled": bool(self.safety_block_var.get())})

        self._show_code(
            "# V3.1 轨迹规划默认使用 MoveL 笛卡尔直线（全路径中间点安全预检 + 6轴同步起停）\n"
            "# 安全护栏：C:\\Robotic\\hardware\\configs\\safety_limits.yaml\n"
            "# 大跨度搬运方块可直接选 MoveL 直线或 Arch 门型抬移，避免中途下垂擦桌！"
        )

        self.root.bind("<Escape>", lambda _e: self._on_estop())
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(100, self._poll_updates)

    def _start_workers(self) -> None:
        ctx = mp.get_context("spawn")
        self._sim_proc = ctx.Process(
            target=mujoco_sim_worker,
            args=(self.cmd_q, self.state_q, self.d405_qpos_q, self.stop_evt, self._launch_viewer),
            daemon=True,
        )
        self._sim_proc.start()

        if self._enable_d405_worker:
            self._d405_proc = ctx.Process(
                target=d405_render_worker,
                args=(self.d405_qpos_q, self.d405_img_q, self.stop_evt),
                daemon=True,
            )
            self._d405_proc.start()

    def _send_cmd(self, payload: Dict[str, Any]) -> None:
        if self._closing:
            return
        try:
            self.cmd_q.put_nowait(payload)
        except queue.Full:
            pass

    def _cancel_active_sequences(self) -> None:
        self._seq_token += 1

    # ==================================================================
    # 1. 界面构建：顶部安全横幅 + 左侧摄像头/压触 + 右侧单页滚动（含独立滚动路点表）
    # ==================================================================
    def _build_ui(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass

        # ==================== 顶部：全局安全状态横幅 + 急停 ====================
        top_bar = tk.Frame(self.root, bg="#1f883d", padx=8, pady=5)
        top_bar.pack(fill=tk.X, side=tk.TOP)
        self.safety_bar = top_bar

        self.safety_lbl = tk.Label(
            top_bar, textvariable=self.safety_banner_var, bg="#1f883d", fg="white",
            font=("Microsoft YaHei", 10, "bold"), anchor="w",
        )
        self.safety_lbl.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.safety_chk = tk.Checkbutton(
            top_bar, text="防撞/超限自动拦截", variable=self.safety_block_var,
            command=self._on_toggle_safety_block, bg="#1f883d", fg="white",
            selectcolor="#11161d", activebackground="#1f883d", activeforeground="white",
            font=("Microsoft YaHei", 9, "bold"),
        )
        self.safety_chk.pack(side=tk.RIGHT, padx=(6, 10))

        self.estop_btn = tk.Button(
            top_bar, text="🛑 急停 E-Stop (Esc)", bg="#b60205", fg="white",
            activebackground="#8b0000", activeforeground="white",
            font=("Microsoft YaHei", 10, "bold"), relief=tk.RAISED, bd=2, padx=12, pady=2,
            command=self._on_estop,
        )
        self.estop_btn.pack(side=tk.RIGHT)

        # ==================== 主分栏 ====================
        pane = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        pane.pack(fill=tk.BOTH, expand=True, padx=6, pady=6)

        # -------------------- 左侧：上 68% 大摄像头 + 下 32% 紧凑压触 --------------------
        left_frame = ttk.Frame(pane)
        pane.add(left_frame, weight=3)
        left_frame.columnconfigure(0, weight=1)
        left_frame.rowconfigure(1, weight=7)
        left_frame.rowconfigure(3, weight=3)

        cam_bar = ttk.Frame(left_frame)
        cam_bar.grid(row=0, column=0, sticky="ew", pady=(0, 3))
        ttk.Label(cam_bar, text="相机视角:", font=("Microsoft YaHei", 9, "bold")).pack(side=tk.LEFT, padx=(2, 4))
        cam_cb = ttk.Combobox(
            cam_bar, textvariable=self.cam_mode_label_var, state="readonly", width=24,
            values=[lbl for lbl, _ in CAM_MODE_OPTIONS],
        )
        cam_cb.pack(side=tk.LEFT, padx=(0, 10))
        cam_cb.bind("<<ComboboxSelected>>", lambda _e: self._on_cam_mode_changed())

        ttk.Checkbutton(
            cam_bar, text="开启相机渲染", variable=self.show_cam_var,
            command=lambda: self._send_cmd({"type": "cam_config", "enabled": bool(self.show_cam_var.get())})
        ).pack(side=tk.LEFT, padx=4)

        ttk.Checkbutton(
            cam_bar, text="压触 3D 曲面", variable=self.tactile_3d_var, command=self._rebuild_tactile_axes
        ).pack(side=tk.RIGHT, padx=4)
        ttk.Checkbutton(
            cam_bar, text="60点格点/CoP", variable=self.show_taxels_var, command=self._force_tactile_redraw
        ).pack(side=tk.RIGHT, padx=4)

        self.cam_frame = ttk.Frame(left_frame)
        self.cam_frame.grid(row=1, column=0, sticky="nsew")
        self.cam_frame.columnconfigure(0, weight=1, uniform="cam")
        self.cam_frame.columnconfigure(1, weight=1, uniform="cam")
        self.cam_frame.rowconfigure(1, weight=1)

        ttk.Label(self.cam_frame, textvariable=self.left_cam_title_var, font=("Microsoft YaHei", 9, "bold"), foreground="#0969da").grid(
            row=0, column=0, sticky="w", padx=4
        )
        ttk.Label(self.cam_frame, textvariable=self.right_cam_title_var, font=("Microsoft YaHei", 9, "bold"), foreground="#0969da").grid(
            row=0, column=1, sticky="w", padx=4
        )

        self.left_cam_box = tk.Frame(self.cam_frame, bg="#0d1117", cursor="crosshair")
        self.left_cam_box.grid(row=1, column=0, sticky="nsew", padx=(0, 3), pady=2)
        self.left_cam_box.pack_propagate(False)
        self.left_cam_lbl = tk.Label(self.left_cam_box, bg="#0d1117", fg="#8b949e", text="等待摄像头画面...", cursor="crosshair")
        self.left_cam_lbl.pack(fill=tk.BOTH, expand=True)

        self.right_cam_box = tk.Frame(self.cam_frame, bg="#0d1117", cursor="crosshair")
        self.right_cam_box.grid(row=1, column=1, sticky="nsew", padx=(3, 0), pady=2)
        self.right_cam_box.pack_propagate(False)
        self.right_cam_lbl = tk.Label(self.right_cam_box, bg="#0d1117", fg="#8b949e", text="等待摄像头画面...", cursor="crosshair")
        self.right_cam_lbl.pack(fill=tk.BOTH, expand=True)

        self.left_cam_lbl.bind("<Button-1>", lambda e: self._on_cam_click("left", e.x, e.y, execute=False))
        self.right_cam_lbl.bind("<Button-1>", lambda e: self._on_cam_click("right", e.x, e.y, execute=False))
        self.left_cam_lbl.bind("<Double-Button-1>", lambda e: self._on_cam_click("left", e.x, e.y, execute=True))
        self.right_cam_lbl.bind("<Double-Button-1>", lambda e: self._on_cam_click("right", e.x, e.y, execute=True))

        def _on_cam_resize(_e):
            bw = self.left_cam_box.winfo_width()
            bh = self.left_cam_box.winfo_height()
            if abs(bw - self._last_cam_box[0]) >= 6 or abs(bh - self._last_cam_box[1]) >= 6:
                self._last_cam_box = (bw, bh)
                self._refresh_cam_labels()

        self.left_cam_box.bind("<Configure>", _on_cam_resize)

        ttk.Label(left_frame, textvariable=self.pick_info_var, font=("Consolas", 9, "bold"), foreground="#0b6e4f").grid(
            row=2, column=0, sticky="w", padx=4, pady=(2, 4)
        )

        # 下方紧凑双指压触
        tac_holder = ttk.Frame(left_frame)
        tac_holder.grid(row=3, column=0, sticky="nsew")
        tac_holder.columnconfigure(0, weight=1)
        tac_holder.rowconfigure(1, weight=1)

        tac_readout = ttk.Frame(tac_holder)
        tac_readout.grid(row=0, column=0, sticky="ew")
        tac_readout.columnconfigure(0, weight=1, uniform="tr")
        tac_readout.columnconfigure(1, weight=1, uniform="tr")
        ttk.Label(tac_readout, textvariable=self.left_tac_readout_var, font=("Microsoft YaHei", 8, "bold"), foreground="#38444d").grid(
            row=0, column=0, sticky="w", padx=4
        )
        ttk.Label(tac_readout, textvariable=self.right_tac_readout_var, font=("Microsoft YaHei", 8, "bold"), foreground="#38444d").grid(
            row=0, column=1, sticky="w", padx=4
        )

        self.fig = Figure(figsize=(6.8, 2.2), dpi=96, facecolor="#11161d")
        self._init_tactile_axes(is_3d=False)
        self.canvas = FigureCanvasTkAgg(self.fig, master=tac_holder)
        self.canvas.get_tk_widget().grid(row=1, column=0, sticky="nsew")
        self.canvas.mpl_connect("draw_event", self._on_mpl_full_draw)

        footer = ttk.Frame(left_frame)
        footer.grid(row=4, column=0, sticky="ew", pady=(3, 0))
        ttk.Label(footer, textvariable=self.pose_info_var, font=("Consolas", 9)).pack(anchor="w", padx=2)
        ttk.Label(footer, textvariable=self.status_var, foreground="#0b6e4f", font=("Microsoft YaHei", 9, "bold")).pack(
            anchor="w", padx=2
        )

        # -------------------- 右侧：单页上下滚动面板（含智能滚轮路由） --------------------
        right_outer = ttk.Frame(pane)
        pane.add(right_outer, weight=2)
        right_outer.rowconfigure(0, weight=1)
        right_outer.columnconfigure(0, weight=1)

        self.rcanvas = tk.Canvas(right_outer, highlightthickness=0)
        rscroll = ttk.Scrollbar(right_outer, orient=tk.VERTICAL, command=self.rcanvas.yview)
        rf = ttk.Frame(self.rcanvas)
        self._right_win_id = self.rcanvas.create_window((0, 0), window=rf, anchor="nw")

        def _on_right_resize(e):
            w = max(e.width, 390)
            if abs(w - self._last_right_w) >= 2:
                self._last_right_w = w
                self.rcanvas.itemconfigure(self._right_win_id, width=w)

        self.rcanvas.bind("<Configure>", _on_right_resize)
        rf.bind("<Configure>", lambda _e: self.rcanvas.configure(scrollregion=self.rcanvas.bbox("all")))
        self.rcanvas.configure(yscrollcommand=rscroll.set)

        self._wheel_target = "canvas"

        def _on_global_wheel(event):
            step = int(-1 * (event.delta / 120))
            if self._wheel_target == "wp_tree":
                self.wp_tree.yview_scroll(step, "units")
            elif self._wheel_target == "obj_list":
                self.obj_listbox.yview_scroll(step, "units")
            else:
                self.rcanvas.yview_scroll(step, "units")

        self.rcanvas.bind("<Enter>", lambda _e: self.root.bind_all("<MouseWheel>", _on_global_wheel))
        self.rcanvas.bind("<Leave>", lambda _e: self.root.unbind_all("<MouseWheel>"))

        self.rcanvas.grid(row=0, column=0, sticky="nsew")
        rscroll.grid(row=0, column=1, sticky="ns")
        rf.columnconfigure(0, weight=1)

        # --- 1. 模式切换 & 真物理抓取演示 ---
        b1 = ttk.LabelFrame(rf, text="1. 模式切换 & MuJoCo 真物理抓取", padding=6)
        b1.grid(row=0, column=0, sticky="ew", padx=5, pady=3)
        b1.columnconfigure(0, weight=1)

        r1a = ttk.Frame(b1)
        r1a.grid(row=0, column=0, sticky="ew")
        ttk.Radiobutton(r1a, text="MuJoCo 仿真", variable=self.conn_mode_var, value="sim").pack(side=tk.LEFT)
        ttk.Radiobutton(r1a, text="真机 SDK (安全限速)", variable=self.conn_mode_var, value="real").pack(side=tk.LEFT, padx=(8, 4))
        ttk.Entry(r1a, textvariable=self.port_var, width=7).pack(side=tk.LEFT, padx=2)
        ttk.Button(r1a, text="切换/连接", command=self._on_switch_connection).pack(side=tk.RIGHT)

        r1_ik = ttk.Frame(b1)
        r1_ik.grid(row=1, column=0, sticky="ew", pady=(4, 4))
        ttk.Checkbutton(
            r1_ik, text="3D 绿球 1:1 牵引",
            variable=self.mocap_ik_var, command=self._on_toggle_mocap_ik
        ).pack(side=tk.LEFT)
        ttk.Radiobutton(
            r1_ik, text="垂直向下", variable=self.mocap_orient_var, value="vertical",
            command=self._on_mocap_orient_changed,
        ).pack(side=tk.LEFT, padx=(8, 2))
        ttk.Radiobutton(
            r1_ik, text="锁当前姿态", variable=self.mocap_orient_var, value="lock",
            command=self._on_mocap_orient_changed,
        ).pack(side=tk.LEFT, padx=2)

        r1b = ttk.Frame(b1)
        r1b.grid(row=2, column=0, sticky="ew")
        r1b.columnconfigure(0, weight=2)
        r1b.columnconfigure(1, weight=1)
        ttk.Button(r1b, text="🤏 一键抓起选中物体并抬升", command=self._on_demo_pick_and_lift).grid(
            row=0, column=0, sticky="ew", padx=(0, 3)
        )
        ttk.Button(r1b, text="↺ 重置物体", command=self._on_reset_objects).grid(row=0, column=1, sticky="ew")

        # --- 2. 场景物体 & 标定锚点实时坐标（带滚动条） ---
        b_obj = ttk.LabelFrame(rf, text="2. 场景物体 & 标定锚点实时坐标 (base_link 系, m)", padding=6)
        b_obj.grid(row=1, column=0, sticky="ew", padx=5, pady=3)
        b_obj.columnconfigure(0, weight=1)

        obj_wrap = ttk.Frame(b_obj)
        obj_wrap.grid(row=0, column=0, sticky="ew")
        obj_wrap.columnconfigure(0, weight=1)
        self.obj_listbox = tk.Listbox(obj_wrap, height=5, font=("Consolas", 9), selectmode=tk.SINGLE)
        obj_sb = ttk.Scrollbar(obj_wrap, orient=tk.VERTICAL, command=self.obj_listbox.yview)
        self.obj_listbox.configure(yscrollcommand=obj_sb.set)
        self.obj_listbox.grid(row=0, column=0, sticky="ew")
        obj_sb.grid(row=0, column=1, sticky="ns")
        self.obj_listbox.bind("<<ListboxSelect>>", lambda _e: self._on_select_scene_point(execute=False))
        self.obj_listbox.bind("<Double-Button-1>", lambda _e: self._on_select_scene_point(execute=True))
        self.obj_listbox.bind("<Enter>", lambda _e: setattr(self, "_wheel_target", "obj_list"))
        self.obj_listbox.bind("<Leave>", lambda _e: setattr(self, "_wheel_target", "canvas"))

        r_obj = ttk.Frame(b_obj)
        r_obj.grid(row=1, column=0, sticky="ew", pady=(5, 0))
        ttk.Label(r_obj, text="+Z偏置(m):").pack(side=tk.LEFT)
        ttk.Spinbox(r_obj, from_=0.0, to=0.25, increment=0.01, textvariable=self.z_offset_var, width=5, format="%.2f").pack(
            side=tk.LEFT, padx=(2, 6)
        )
        ttk.Button(r_obj, text="预览填入IK", command=lambda: self._on_select_scene_point(execute=False)).pack(side=tk.LEFT, padx=2)
        ttk.Button(r_obj, text="▶ 飞到选中点", command=lambda: self._on_select_scene_point(execute=True)).pack(side=tk.RIGHT)

        # --- 3. 夹持中心 IK & 轨迹规划模式（MoveL 直线 / Arch 门型 / MoveJ 同步） ---
        b4 = ttk.LabelFrame(rf, text="3. 夹持中心 IK & 轨迹规划（全路径预检 + 3D 青点预览）", padding=6)
        b4.grid(row=2, column=0, sticky="ew", padx=5, pady=3)
        b4.columnconfigure(0, weight=1)

        r4_mode = ttk.Frame(b4)
        r4_mode.grid(row=0, column=0, sticky="ew", pady=(0, 5))
        ttk.Label(r4_mode, text="路径模式:", font=("Microsoft YaHei", 8, "bold")).pack(side=tk.LEFT)
        ttk.Radiobutton(r4_mode, text="MoveL直线", variable=self.motion_mode_var, value="MoveL").pack(side=tk.LEFT, padx=(4, 2))
        ttk.Radiobutton(r4_mode, text="Arch门型", variable=self.motion_mode_var, value="Arch").pack(side=tk.LEFT, padx=2)
        ttk.Radiobutton(r4_mode, text="MoveJ同步", variable=self.motion_mode_var, value="MoveJ").pack(side=tk.LEFT, padx=2)
        ttk.Label(r4_mode, text="抬高:").pack(side=tk.LEFT, padx=(6, 1))
        ttk.Spinbox(r4_mode, from_=0.02, to=0.22, increment=0.01, textvariable=self.arch_h_var, width=4, format="%.2f").pack(
            side=tk.LEFT
        )

        r4_xyz = ttk.Frame(b4)
        r4_xyz.grid(row=1, column=0, sticky="ew")
        for col in (1, 3, 5):
            r4_xyz.columnconfigure(col, weight=1)
        ttk.Label(r4_xyz, text="X:").grid(row=0, column=0, sticky="w")
        ttk.Entry(r4_xyz, textvariable=self.ik_x_var, width=6).grid(row=0, column=1, sticky="ew", padx=(2, 5))
        ttk.Label(r4_xyz, text="Y:").grid(row=0, column=2, sticky="w")
        ttk.Entry(r4_xyz, textvariable=self.ik_y_var, width=6).grid(row=0, column=3, sticky="ew", padx=(2, 5))
        ttk.Label(r4_xyz, text="Z:").grid(row=0, column=4, sticky="w")
        ttk.Entry(r4_xyz, textvariable=self.ik_z_var, width=6).grid(row=0, column=5, sticky="ew", padx=(2, 6))
        ttk.Button(r4_xyz, text="▶ IK 移动", command=self._on_ik_move).grid(row=0, column=6, sticky="e")

        # --- 4. 使能灯与平滑速度/MIT安全参数 ---
        b2 = ttk.LabelFrame(rf, text="4. 使能、模式与 6轴同步速度（真机限速≤35）", padding=6)
        b2.grid(row=3, column=0, sticky="ew", padx=5, pady=3)
        b2.columnconfigure(0, weight=1)

        r2a = ttk.Frame(b2)
        r2a.grid(row=0, column=0, sticky="ew")
        self.enable_btn = tk.Button(
            r2a, text="● 已使能 (绿灯)", bg="#1f883d", fg="white", relief=tk.FLAT, padx=8,
            command=self._on_toggle_enable
        )
        self.enable_btn.pack(side=tk.LEFT)
        ttk.Button(r2a, text="切换 MIT/PV", command=self._on_toggle_mode).pack(side=tk.LEFT, padx=(6, 4))
        ttk.Label(r2a, textvariable=self.ctrl_mode_var, font=("Consolas", 10, "bold"), foreground="#0969da").pack(side=tk.LEFT)
        ttk.Checkbutton(
            r2a, text="重力补偿", variable=self.gravity_comp_var, command=self._on_toggle_gravity_comp
        ).pack(side=tk.RIGHT)

        r2b = ttk.Frame(b2)
        r2b.grid(row=1, column=0, sticky="ew", pady=(5, 0))
        for col in range(6):
            r2b.columnconfigure(col, weight=1 if col % 2 == 1 else 0)
        ttk.Label(r2b, text="同步速度:").grid(row=0, column=0, sticky="w")
        spd_box = ttk.Spinbox(
            r2b, from_=5, to=150, increment=5, textvariable=self.speed_var, width=5,
            command=self._on_speed_changed
        )
        spd_box.bind("<Return>", lambda _e: self._on_speed_changed())
        spd_box.grid(row=0, column=1, sticky="ew", padx=(2, 6))
        ttk.Label(r2b, text="Kp:").grid(row=0, column=2, sticky="w")
        kp_box = ttk.Spinbox(
            r2b, from_=20, to=250, increment=10, textvariable=self.kp_var, width=5,
            command=self._on_mit_gains_changed
        )
        kp_box.bind("<Return>", lambda _e: self._on_mit_gains_changed())
        kp_box.bind("<FocusOut>", lambda _e: self._on_mit_gains_changed())
        kp_box.grid(row=0, column=3, sticky="ew", padx=(2, 6))
        ttk.Label(r2b, text="Kd:").grid(row=0, column=4, sticky="w")
        kd_box = ttk.Spinbox(
            r2b, from_=1.0, to=5.0, increment=0.5, textvariable=self.kd_var, width=5,
            command=self._on_mit_gains_changed
        )
        kd_box.bind("<Return>", lambda _e: self._on_mit_gains_changed())
        kd_box.bind("<FocusOut>", lambda _e: self._on_mit_gains_changed())
        kd_box.grid(row=0, column=5, sticky="ew", padx=(2, 0))

        # --- 5. 6 关节 & 夹爪滑块 ---
        b3 = ttk.LabelFrame(rf, text="5. 6 关节 & 夹爪（安全软限位，临近变橙/红）", padding=6)
        b3.grid(row=4, column=0, sticky="ew", padx=5, pady=3)
        b3.columnconfigure(1, weight=1)

        for i in range(6):
            lo, hi = self.lim_min_deg[i], self.lim_max_deg[i]
            ttk.Label(b3, text=f"J{i+1}[{lo:.0f},{hi:.0f}]", width=12, font=("Consolas", 8)).grid(row=i, column=0, sticky="w", pady=1)
            sc = ttk.Scale(
                b3, from_=lo, to=hi, variable=self.joint_vars[i], orient=tk.HORIZONTAL,
                command=lambda _v: self._on_slider_changed()
            )
            sc.bind("<ButtonPress-1>", lambda _e: self._set_dragging(True))
            sc.bind("<ButtonRelease-1>", lambda _e: self._set_dragging(False))
            sc.grid(row=i, column=1, sticky="ew", padx=4, pady=1)
            lbl = tk.Label(b3, text="  0.0°", width=7, anchor="e", font=("Consolas", 9, "bold"), fg="#24292f")
            lbl.grid(row=i, column=2, sticky="e", pady=1)
            self.joint_labels.append(lbl)

        ttk.Label(b3, text="夹爪[0~1000]", width=12, font=("Consolas", 8)).grid(row=6, column=0, sticky="w", pady=(4, 0))
        scg = ttk.Scale(
            b3, from_=0.0, to=1000.0, variable=self.gripper_var, orient=tk.HORIZONTAL,
            command=lambda _v: self._on_slider_changed()
        )
        scg.bind("<ButtonPress-1>", lambda _e: self._set_dragging(True))
        scg.bind("<ButtonRelease-1>", lambda _e: self._set_dragging(False))
        scg.grid(row=6, column=1, sticky="ew", padx=4, pady=(4, 0))
        self.gripper_label = ttk.Label(b3, text="1000", width=7, anchor="e", font=("Consolas", 9))
        self.gripper_label.grid(row=6, column=2, sticky="e", pady=(4, 0))

        # --- 6. 快捷动作 & 升级版独立滚动路点编排表格 ---
        b5 = ttk.LabelFrame(rf, text="6. 路点轨迹编排表格（支持上下翻阅 / 双击试跑 / JSON 存取）", padding=6)
        b5.grid(row=5, column=0, sticky="ew", padx=5, pady=3)
        b5.columnconfigure(0, weight=1)

        r5_quick = ttk.Frame(b5)
        r5_quick.grid(row=0, column=0, sticky="ew", pady=(0, 4))
        for col in range(4):
            r5_quick.columnconfigure(col, weight=1, uniform="qbtn")
        ttk.Button(r5_quick, text="安全回零", command=self._on_go_home).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(r5_quick, text="悬停预备", command=self._on_preset_ready).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(r5_quick, text="压触轻抓", command=self._on_tactile_grasp).grid(row=0, column=2, sticky="ew", padx=1)
        ttk.Button(r5_quick, text="松开夹爪", command=self._on_open_gripper).grid(row=0, column=3, sticky="ew", padx=1)

        # 路点表格 + 独立垂直滚动条（8行高，滚轮独立滚动！）
        wp_wrap = ttk.Frame(b5)
        wp_wrap.grid(row=1, column=0, sticky="ew", pady=(2, 3))
        wp_wrap.columnconfigure(0, weight=1)

        cols = ("idx", "mode", "x", "y", "z", "grip")
        self.wp_tree = ttk.Treeview(wp_wrap, columns=cols, show="headings", height=8, selectmode="browse")
        for cid, title, w_px in [
            ("idx", "#", 32),
            ("mode", "模式", 56),
            ("x", "X(m)", 64),
            ("y", "Y(m)", 64),
            ("z", "Z(m)", 64),
            ("grip", "夹爪", 48),
        ]:
            self.wp_tree.heading(cid, text=title)
            self.wp_tree.column(cid, width=w_px, anchor="center", stretch=(cid in ("x", "y", "z")))

        wp_sb = ttk.Scrollbar(wp_wrap, orient=tk.VERTICAL, command=self.wp_tree.yview)
        self.wp_tree.configure(yscrollcommand=wp_sb.set)
        self.wp_tree.grid(row=0, column=0, sticky="ew")
        wp_sb.grid(row=0, column=1, sticky="ns")

        self.wp_tree.bind("<<TreeviewSelect>>", lambda _e: self._on_wp_select())
        self.wp_tree.bind("<Double-Button-1>", lambda _e: self._on_wp_double_click())
        self.wp_tree.bind("<Enter>", lambda _e: setattr(self, "_wheel_target", "wp_tree"))
        self.wp_tree.bind("<Leave>", lambda _e: setattr(self, "_wheel_target", "canvas"))

        ttk.Label(b5, textvariable=self.wp_detail_var, font=("Consolas", 8), foreground="#38444d").grid(
            row=2, column=0, sticky="w", pady=(0, 4)
        )

        # 路点操作按钮行 1：记录 / 回放 / 切换模式 / 删除
        r5_act1 = ttk.Frame(b5)
        r5_act1.grid(row=3, column=0, sticky="ew", pady=(0, 3))
        for col in range(4):
            r5_act1.columnconfigure(col, weight=1, uniform="wp1")
        ttk.Button(r5_act1, text="+ 记录路点", command=self._on_add_waypoint).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(r5_act1, text="▶ 回放全部", command=self._on_replay_waypoints).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(r5_act1, text="↻ 切行模式", command=self._on_cycle_wp_mode).grid(row=0, column=2, sticky="ew", padx=1)
        ttk.Button(r5_act1, text="✕ 删除选中", command=self._on_delete_waypoint).grid(row=0, column=3, sticky="ew", padx=1)

        # 路点操作按钮行 2：上移 / 下移 / 保存JSON / 读取JSON / 清空
        r5_act2 = ttk.Frame(b5)
        r5_act2.grid(row=4, column=0, sticky="ew", pady=(0, 4))
        for col in range(5):
            r5_act2.columnconfigure(col, weight=1, uniform="wp2")
        ttk.Button(r5_act2, text="↑ 上移", command=lambda: self._on_move_waypoint(-1)).grid(row=0, column=0, sticky="ew", padx=1)
        ttk.Button(r5_act2, text="↓ 下移", command=lambda: self._on_move_waypoint(+1)).grid(row=0, column=1, sticky="ew", padx=1)
        ttk.Button(r5_act2, text="存JSON", command=self._on_save_waypoints_json).grid(row=0, column=2, sticky="ew", padx=1)
        ttk.Button(r5_act2, text="读JSON", command=self._on_load_waypoints_json).grid(row=0, column=3, sticky="ew", padx=1)
        ttk.Button(r5_act2, text="清空", command=self._on_clear_waypoints).grid(row=0, column=4, sticky="ew", padx=1)

        ttk.Button(
            b5, text="💾 导出安全加固版 alicia_m_sdk 真机脚本 (.py)", command=self._on_export_script
        ).grid(row=5, column=0, sticky="ew")

        # --- 7. 实时等价原厂代码 ---
        b6 = ttk.LabelFrame(rf, text="7. 实时等价原厂 alicia_m_sdk 代码", padding=5)
        b6.grid(row=6, column=0, sticky="ew", padx=5, pady=3)
        b6.columnconfigure(0, weight=1)
        self.code_text = tk.Text(
            b6, height=5, font=("Consolas", 9), bg="#0d1117", fg="#c9d1d9",
            insertbackground="white", wrap=tk.WORD
        )
        self.code_text.grid(row=0, column=0, sticky="ew")

    # ==================================================================
    # 2. 安全横幅 & 急停 E-Stop
    # ==================================================================
    def _set_ui_safety_override(self, safety_dict: Dict[str, Any], duration_sec: float = 3.5) -> None:
        self._ui_alert_override = (time.perf_counter() + duration_sec, safety_dict)
        self._update_safety_banner(safety_dict)

    def _update_safety_banner(self, safety_dict: Dict[str, Any]) -> None:
        level = safety_dict.get("level", "ok")
        summary = str(safety_dict.get("summary", "安全正常"))
        if level == "danger":
            bg = "#cf222e"
            prefix = "🚨 安全警报 | "
        elif level == "warn":
            bg = "#9a6700"
            prefix = "⚠ 安全预警 | "
        else:
            bg = "#1f883d"
            prefix = "🛡 " if summary.startswith("安全正常") else "🛡 安全正常 | "

        self.safety_bar.configure(bg=bg)
        self.safety_lbl.configure(bg=bg)
        self.safety_chk.configure(bg=bg, activebackground=bg)
        self.safety_banner_var.set(prefix + summary)

    def _on_toggle_safety_block(self) -> None:
        en = bool(self.safety_block_var.get())
        self._send_cmd({"type": "set_safety_block", "enabled": en})
        self.status_var.set("✓ 已开启全路径防撞/超限拦截" if en else "⚠ 已临时关闭拦截（仍会持续红/黄报警）")

    def _on_estop(self) -> None:
        self._cancel_active_sequences()
        self.mocap_ik_var.set(False)
        if self.is_real_mode and self.real_robot is not None:
            try:
                st = self.real_robot.get_robot_state("joint_gripper")
                q_now_deg = [float(a) for a in np.rad2deg(st["angles"])]
                self.real_robot.set_robot_state(
                    target_joints=q_now_deg, gripper_value=float(st["gripper"]),
                    joint_format="deg", speed=10.0, wait_for_completion=False,
                )
            except Exception as exc:
                self.status_var.set(f"真机急停异常: {exc}")
        else:
            self._send_cmd({"type": "estop"})

        self._set_ui_safety_override({
            "level": "danger",
            "summary": "🛑 急停已触发！已中止一切轨迹并在当前位置伺服锁停（未卸力防坠落）",
        }, duration_sec=4.5)
        self.status_var.set("🛑 已执行急停冻结！确认安全后可继续手动操作或点击「安全回零」。")

    # ==================================================================
    # 3. 摄像头高清贴图 + Click-to-Pick 3D 反投影
    # ==================================================================
    def _on_cam_mode_changed(self) -> None:
        lbl = self.cam_mode_label_var.get()
        mode = next((m for l, m in CAM_MODE_OPTIONS if l == lbl), "dual_rgb")
        self._picked_overlay = None
        self._send_cmd({"type": "cam_config", "mode": mode})
        self.status_var.set(f"已切换相机视角：{lbl}")

    def _refresh_cam_labels(self) -> None:
        if not self.show_cam_var.get() or self._latest_cam_payload is None or self.is_real_mode:
            return
        pay = self._latest_cam_payload
        self.left_cam_title_var.set(pay["left_title"])
        self.right_cam_title_var.set(pay["right_title"])

        for slot, arr, box, lbl, attr in [
            ("left", pay["left_img"], self.left_cam_box, self.left_cam_lbl, "_tk_left_img"),
            ("right", pay["right_img"], self.right_cam_box, self.right_cam_lbl, "_tk_right_img"),
        ]:
            avail_w = max(box.winfo_width() - 2, 200)
            avail_h = max(box.winfo_height() - 2, 150)
            scale = min(avail_w / float(CAM_W), avail_h / float(CAM_H))
            tw, th = max(120, int(CAM_W * scale)), max(90, int(CAM_H * scale))
            ox = (avail_w - tw) // 2
            oy = (avail_h - th) // 2
            self._cam_draw_geom[slot] = (ox, oy, tw, th)

            img = Image.fromarray(arr).resize((tw, th), Image.BILINEAR)
            if self._picked_overlay is not None and self._picked_overlay[0] == slot:
                _, pu, pv, pxyz = self._picked_overlay
                dx = int(pu * tw / CAM_W)
                dy = int(pv * th / CAM_H)
                draw = ImageDraw.Draw(img)
                r = 8
                draw.line([(dx - r, dy), (dx + r, dy)], fill=(0, 255, 255), width=2)
                draw.line([(dx, dy - r), (dx, dy + r)], fill=(0, 255, 255), width=2)
                draw.ellipse([(dx - 4, dy - 4), (dx + 4, dy + 4)], outline=(0, 255, 255), width=2)
                tag = f"({pxyz[0]:+.3f},{pxyz[1]:+.3f},{pxyz[2]:+.3f})m"
                tx = min(max(4, dx + 10), max(4, tw - 155))
                ty = max(4, dy - 18)
                draw.rectangle([(tx - 2, ty - 2), (tx + 150, ty + 14)], fill=(13, 17, 23))
                draw.text((tx, ty), tag, fill=(0, 255, 255))

            photo = ImageTk.PhotoImage(img)
            setattr(self, attr, photo)
            lbl.configure(image=photo, text="")

    def _on_cam_click(self, slot: str, click_x: int, click_y: int, execute: bool = False) -> None:
        if self._latest_cam_payload is None or slot not in self._cam_draw_geom:
            return
        ox, oy, tw, th = self._cam_draw_geom[slot]
        rx, ry = click_x - ox, click_y - oy
        if rx < 0 or ry < 0 or rx >= tw or ry >= th:
            return
        u = rx * (CAM_W / float(tw))
        v = ry * (CAM_H / float(th))
        meta = self._latest_cam_payload["left_meta" if slot == "left" else "right_meta"]

        p_world = unproject_pixel_to_world(u, v, meta)
        if p_world is None:
            self.pick_info_var.set("点选坐标：当前点击处无有效深度（点到背景/天空），请点工作台或物体！")
            return

        xyz = [float(p_world[0]), float(p_world[1]), float(p_world[2])]
        self._picked_overlay = (slot, u, v, xyz)
        self._refresh_cam_labels()
        self._apply_picked_xyz(xyz, label=f"画面点选({meta['cam_name']})", execute=execute)

    def _apply_picked_xyz(self, xyz: List[float], label: str, execute: bool = False) -> None:
        z_off = float(self.z_offset_var.get())
        z_floor = self.safety.table_z_m + self.safety.grasp_z_min
        tx, ty, tz = xyz[0], xyz[1], max(z_floor, xyz[2] + z_off)
        mode = self.motion_mode_var.get()

        self._send_cmd({"type": "set_pick_marker", "xyz": xyz})
        self.ik_x_var.set(f"{tx:.3f}")
        self.ik_y_var.set(f"{ty:.3f}")
        self.ik_z_var.set(f"{tz:.3f}")
        self.pick_info_var.set(
            f"✓ {label}: ({xyz[0]:+.3f},{xyz[1]:+.3f},{xyz[2]:+.3f})m → {mode}目标(+Z={z_off:.2f})=({tx:+.3f},{ty:+.3f},{tz:+.3f})m"
        )
        self._show_code(
            f"# {label} -> 采用 {mode} 轨迹规划到达 [{tx:.4f}, {ty:.4f}, {tz:.4f}] m\n"
            f"pose = robot.get_pose()['transform'].copy()\n"
            f"pose[:3, 3] = [{tx:.4f}, {ty:.4f}, {tz:.4f}]\n"
            f"robot.set_pose(pose, method='dls', execute=True, speed={min(self.speed_var.get(), self.safety.real_max_speed):.0f})"
        )
        if execute:
            self._on_ik_move()

    def _on_select_scene_point(self, execute: bool = False) -> None:
        sel = self.obj_listbox.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if idx >= len(self.latest_scene_points):
            return
        _key, label, xyz = self.latest_scene_points[idx]
        self._apply_picked_xyz(xyz, label=label, execute=execute)

    # ==================================================================
    # 4. 紧凑双指 1:1 高精压触热力图 (Blit 零卡顿)
    # ==================================================================
    def _init_tactile_axes(self, is_3d: bool) -> None:
        self.fig.clear()
        self._blit_bg = None
        self._last_contact_sig = None
        gs = self.fig.add_gridspec(1, 2, wspace=0.22, left=0.08, right=0.98, top=0.92, bottom=0.22)
        self._im_tactile: Dict[str, Any] = {}
        self._contour_artists: Dict[str, Any] = {}
        self._taxel_artists: Dict[str, Any] = {}
        self._cop_artists: Dict[str, Any] = {}

        if is_3d:
            self.ax_left = self.fig.add_subplot(gs[0, 0], projection="3d", facecolor="#0d1117")
            self.ax_right = self.fig.add_subplot(gs[0, 1], projection="3d", facecolor="#0d1117")
            return

        self.ax_left = self.fig.add_subplot(gs[0, 0], facecolor="#0d1117")
        self.ax_right = self.fig.add_subplot(gs[0, 1], facecolor="#0d1117")
        blank = np.full_like(self.tactile_mapper.XX, np.nan, dtype=np.float32)

        for side, ax in [("left", self.ax_left), ("right", self.ax_right)]:
            contour = self.tactile_mapper.contours[side]
            taxels = self.tactile_mapper.taxels[side]
            im = ax.imshow(
                blank, extent=[0.0, 60.0, -22.5, 22.5], origin="lower",
                cmap="turbo", vmin=0.0, vmax=120.0, interpolation="bilinear", aspect="equal",
                animated=True,
            )
            (cline,) = ax.plot(contour[:, 0], contour[:, 1], color="#e6edf3", linewidth=1.4, animated=True)
            sc_tax = ax.scatter(taxels[:, 0], taxels[:, 1], s=5, c="#ffffff", alpha=0.45, linewidths=0, animated=True)
            (cop_pt,) = ax.plot(
                [], [], marker="+", markersize=10, markeredgewidth=2.0, color="#00ffff", linestyle="None", animated=True
            )
            ax.set_xlim(-2, 62)
            ax.set_ylim(-24, 24)
            ax.xaxis.set_major_locator(MultipleLocator(10))
            ax.xaxis.set_minor_locator(MultipleLocator(2))
            ax.yaxis.set_major_locator(MultipleLocator(10))
            ax.yaxis.set_minor_locator(MultipleLocator(2))
            ax.grid(which="major", color="#30363d", linestyle="--", linewidth=0.5, alpha=0.6)
            ax.set_xlabel("X(mm) [0指尖→60指根]", color="#9da7b3", fontsize=7)
            ax.set_ylabel("Y(mm)", color="#9da7b3", fontsize=7)
            ax.tick_params(colors="#9da7b3", labelsize=6.5)
            self._im_tactile[side] = im
            self._contour_artists[side] = cline
            self._taxel_artists[side] = sc_tax
            self._cop_artists[side] = cop_pt

    def _on_mpl_full_draw(self, _event) -> None:
        if not self.tactile_3d_var.get():
            self._blit_bg = self.canvas.copy_from_bbox(self.fig.bbox)
            self._blit_tactile_artists()

    def _blit_tactile_artists(self) -> None:
        if self._blit_bg is None or self.tactile_3d_var.get():
            return
        self.canvas.restore_region(self._blit_bg)
        show_taxels = bool(self.show_taxels_var.get())
        for side, ax in [("left", self.ax_left), ("right", self.ax_right)]:
            ax.draw_artist(self._im_tactile[side])
            ax.draw_artist(self._contour_artists[side])
            if show_taxels:
                ax.draw_artist(self._taxel_artists[side])
                ax.draw_artist(self._cop_artists[side])
        self.canvas.blit(self.fig.bbox)

    def _force_tactile_redraw(self) -> None:
        self._last_contact_sig = None
        self._draw_tactile()

    def _rebuild_tactile_axes(self) -> None:
        self._init_tactile_axes(is_3d=bool(self.tactile_3d_var.get()))
        self.canvas.draw()
        self._draw_tactile()

    def _draw_tactile(self) -> None:
        sig = (
            bool(self.tactile_3d_var.get()),
            bool(self.show_taxels_var.get()),
            tuple((round(u, 1), round(v, 1), round(f, -1)) for u, v, f in self.latest_left_contacts),
            tuple((round(u, 1), round(v, 1), round(f, -1)) for u, v, f in self.latest_right_contacts),
        )
        if sig == self._last_contact_sig:
            return
        self._last_contact_sig = sig

        frames = self.tactile_mapper.render_from_contacts(self.latest_left_contacts, self.latest_right_contacts)
        is_3d = bool(self.tactile_3d_var.get())
        show_taxels = bool(self.show_taxels_var.get())

        for side, var, label in [
            ("left", self.left_tac_readout_var, "左指 Link7"),
            ("right", self.right_tac_readout_var, "右指 Link8"),
        ]:
            fr = frames[side]
            cop_str = f"CoP({fr.cop_mm[0]:.1f},{fr.cop_mm[1]:.1f})mm" if fr.cop_mm else "无接触"
            var.set(f"{label}：{fr.total_force_mn:.0f} mN | 峰 {fr.peak_pressure:.1f} mN/cm² | {cop_str}")

        if is_3d:
            for side, ax in [("left", self.ax_left), ("right", self.ax_right)]:
                fr = frames[side]
                vmax = max(120.0, fr.peak_pressure * 1.15)
                contour = self.tactile_mapper.contours[side]
                elev, azim = ax.elev, ax.azim
                ax.cla()
                Z = np.nan_to_num(fr.pressure_map, nan=0.0)[::4, ::4]
                X = self.tactile_mapper.XX[::4, ::4]
                Y = self.tactile_mapper.YY[::4, ::4]
                mask_sub = self.tactile_mapper.masks[side][::4, ::4]
                ax.plot_surface(
                    X, Y, np.where(mask_sub, Z, np.nan),
                    cmap="turbo", vmin=0.0, vmax=vmax, linewidth=0, antialiased=False,
                )
                ax.plot(contour[:, 0], contour[:, 1], np.zeros(len(contour)), color="#58a6ff", linewidth=1.1)
                ax.set_xlim(0, 60)
                ax.set_ylim(-23, 23)
                ax.set_zlim(0, vmax)
                ax.tick_params(colors="#9da7b3", labelsize=6)
                ax.view_init(elev=elev, azim=azim)
            self.canvas.draw_idle()
            return

        for side in ("left", "right"):
            fr = frames[side]
            vmax = max(120.0, fr.peak_pressure * 1.15)
            im = self._im_tactile[side]
            im.set_data(fr.pressure_map)
            im.set_clim(0.0, vmax)
            if show_taxels and fr.cop_mm is not None:
                self._cop_artists[side].set_data([fr.cop_mm[0]], [fr.cop_mm[1]])
            else:
                self._cop_artists[side].set_data([], [])

        if self._blit_bg is None:
            self.canvas.draw_idle()
        else:
            self._blit_tactile_artists()

    # ==================================================================
    # 5. 状态轮询 & UI 同步
    # ==================================================================
    def _poll_updates(self) -> None:
        if self._closing:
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
                    self._on_close()
                    return
                self.latest_angles_deg = latest_st["angles_deg"]
                self.latest_gripper = latest_st["gripper"]
                self.latest_tool_pos = latest_st["tool_pos"]
                self.latest_grasp_pos = latest_st.get("grasp_pos", latest_st["tool_pos"])
                self.latest_tool_rpy = latest_st["tool_rpy_deg"]
                self.latest_left_contacts = latest_st["left_contacts"]
                self.latest_right_contacts = latest_st["right_contacts"]
                self.latest_traj_busy = bool(latest_st.get("traj_busy", False))
                pmsg = str(latest_st.get("plan_msg", ""))
                if pmsg and pmsg != self._last_seen_plan_msg:
                    self._last_seen_plan_msg = pmsg
                    self.status_var.set(pmsg)

                if "scene_points" in latest_st:
                    self.latest_scene_points = latest_st["scene_points"]
                    self._refresh_scene_points_list()
                if "safety" in latest_st:
                    self.latest_safety = latest_st["safety"]
                    if self._ui_alert_override is not None and time.perf_counter() < self._ui_alert_override[0]:
                        self._update_safety_banner(self._ui_alert_override[1])
                    else:
                        self._ui_alert_override = None
                        self._update_safety_banner(self.latest_safety)
                self._sync_ui_from_cache()
                self._draw_tactile()

            latest_cam = None
            try:
                while True:
                    latest_cam = self.d405_img_q.get_nowait()
            except queue.Empty:
                pass
            if latest_cam is not None:
                self._latest_cam_payload = latest_cam
                self._refresh_cam_labels()
        else:
            if self.real_robot is not None:
                try:
                    st = self.real_robot.get_robot_state("joint_gripper")
                    self.latest_angles_deg = [float(a) for a in np.rad2deg(st["angles"])]
                    self.latest_gripper = float(st["gripper"])
                    pose = self.real_robot.get_pose()
                    if pose is not None:
                        self.latest_tool_pos = pose["position"].tolist()
                        self.latest_grasp_pos = self.latest_tool_pos
                        self.latest_tool_rpy = np.rad2deg(pose["euler_xyz"]).tolist()
                    rep = self.safety.check_and_clamp_joints_deg(self.latest_angles_deg)
                    if self._ui_alert_override is None or time.perf_counter() >= self._ui_alert_override[0]:
                        self._ui_alert_override = None
                        self._update_safety_banner(rep.to_dict())
                    self._sync_ui_from_cache()
                except Exception:
                    pass

        self.root.after(100, self._poll_updates)

    def _refresh_scene_points_list(self) -> None:
        sig = tuple((k, round(p[0], 3), round(p[1], 3), round(p[2], 3)) for k, _, p in self.latest_scene_points)
        if sig == self._last_scene_sig:
            return
        self._last_scene_sig = sig
        prev_sel = self.obj_listbox.curselection()
        self.obj_listbox.delete(0, tk.END)
        for _k, label, p in self.latest_scene_points:
            self.obj_listbox.insert(tk.END, f"{label:<11}  X={p[0]:+.3f}  Y={p[1]:+.3f}  Z={p[2]:+.3f}")
        if prev_sel and prev_sel[0] < len(self.latest_scene_points):
            self.obj_listbox.selection_set(prev_sel[0])

    def _color_joint_label(self, idx: int, deg: float) -> None:
        lo, hi = self.lim_min_deg[idx], self.lim_max_deg[idx]
        check_hi = not (idx in (1, 2) and abs(hi) < 1e-3)
        if deg <= lo + 0.5 or (check_hi and deg >= hi - 0.5):
            fg = "#cf222e"
        elif deg <= lo + self.safety.warn_margin_deg or (check_hi and deg >= hi - self.safety.warn_margin_deg):
            fg = "#9a6700"
        else:
            fg = "#24292f"
        self.joint_labels[idx].configure(text=f"{deg:+6.1f}°", fg=fg)

    def _sync_ui_from_cache(self) -> None:
        gp = self.latest_grasp_pos
        rpy = self.latest_tool_rpy
        clr = self.latest_safety.get("min_clearance_mm")
        clr_str = f" | 桌距 {clr:.1f}mm" if clr is not None else ""
        busy_str = " [运动中]" if self.latest_traj_busy else ""
        self.pose_info_var.set(
            f"夹持中心 grasp_center: X={gp[0]:+.3f}m Y={gp[1]:+.3f}m Z={gp[2]:+.3f}m | RPY=({rpy[0]:+.0f}°,{rpy[1]:+.0f}°,{rpy[2]:+.0f}°){clr_str}{busy_str}"
        )
        if self._slider_dragging:
            return
        self._updating_sliders = True
        try:
            for i in range(6):
                self.joint_vars[i].set(self.latest_angles_deg[i])
                self._color_joint_label(i, self.latest_angles_deg[i])
            self.gripper_var.set(self.latest_gripper)
            if self.gripper_label is not None:
                self.gripper_label.configure(text=f"{self.latest_gripper:5.0f}")
        finally:
            self._updating_sliders = False

    def _set_dragging(self, flag: bool) -> None:
        self._slider_dragging = flag

    def _show_code(self, code: str) -> None:
        self.code_text.delete("1.0", tk.END)
        self.code_text.insert(tk.END, code)

    def _ensure_real_planner(self) -> None:
        if self._fk_model is None:
            from studio.core.trajectory_planner import TrajectoryPlanner
            from studio.sim.scene_builder import build_workbench_model

            self._fk_model, self._fk_data = build_workbench_model()
            self._real_planner = TrajectoryPlanner(self._fk_model, self.safety)

    # ==================================================================
    # 6. 指令分发（支持 MoveL/Arch/MoveJ 仿真 & 真机统一预检）
    # ==================================================================
    def _on_speed_changed(self) -> None:
        try:
            spd = float(self.speed_var.get())
        except Exception:
            return
        if self.is_real_mode and spd > self.safety.real_max_speed:
            spd = self.safety.real_max_speed
            self.speed_var.set(spd)
            self.status_var.set(f"⚠ 真机模式安全限速：最高允许 speed={spd:.0f}")
        else:
            self.status_var.set(f"已更新 6 轴同步运动速度上限：speed={spd:.0f}")
        self._send_cmd({"type": "set_speed", "speed": spd})

    def _play_real_q_path(
        self,
        q_path_deg: List[List[float]],
        gripper_end: Optional[float],
        on_done: Optional[Any] = None,
    ) -> None:
        """把全路径预检通过的密集关节序列平稳发送到真机"""
        safe_spd = float(np.clip(float(self.speed_var.get()), 5.0, self.safety.real_max_speed))
        safe_kp = float(np.clip(float(self.kp_var.get()), 20.0, self.safety.mit_kp_max))
        safe_kd = float(np.clip(float(self.kd_var.get()), self.safety.mit_kd_min, 5.0))
        # 对密集轨迹按步距抽稀到每步约 4°~6°，保证真机既丝滑又严守 MoveL 直线
        sampled: List[List[float]] = []
        last_q = np.asarray(self.latest_angles_deg, dtype=np.float64)
        for qd in q_path_deg:
            arr = np.asarray(qd, dtype=np.float64)
            if float(np.max(np.abs(arr - last_q))) >= 3.5 or qd is q_path_deg[-1]:
                sampled.append([round(float(x), 2) for x in arr])
                last_q = arr
        if not sampled:
            sampled = [q_path_deg[-1]]

        token = self._seq_token

        def _step(idx: int):
            if self._closing or token != self._seq_token or not self.is_enabled:
                return
            if idx >= len(sampled):
                if on_done:
                    on_done()
                return
            g_arg = gripper_end if idx == len(sampled) - 1 else None
            self.real_robot.set_robot_state(
                target_joints=sampled[idx], gripper_value=g_arg, joint_format="deg",
                speed=safe_spd, wait_for_completion=False,
                kp=[safe_kp] * 7, kd=[safe_kd] * 7,
            )
            self.root.after(130, lambda: _step(idx + 1))

        _step(0)

    def _dispatch_state(
        self,
        joints_deg: Optional[List[float]] = None,
        gripper: Optional[float] = None,
        sync_plan: bool = False,
    ) -> None:
        if not self.is_enabled:
            self.status_var.set("当前处于失能（红灯），指令被忽略")
            return

        if self.is_real_mode and self.real_robot is not None:
            self._ensure_real_planner()
            rep, traj, safe_spd, safe_kp, safe_kd = self.safety.sanitize_real_command(
                q_current_deg=self.latest_angles_deg,
                q_target_deg=joints_deg,
                speed=float(self.speed_var.get()),
                kp=float(self.kp_var.get()),
                kd=float(self.kd_var.get()),
                fk_model=self._fk_model,
                fk_data=self._fk_data,
            )
            self._set_ui_safety_override(rep.to_dict(), duration_sec=3.5)
            if rep.blocked and self.safety_block_var.get():
                self.status_var.set(f"🚨 真机防撞拦截：{rep.summary_text}")
                return
            if not traj:
                self.real_robot.set_robot_state(
                    target_joints=None, gripper_value=gripper, joint_format="deg",
                    speed=safe_spd, wait_for_completion=False,
                    kp=[safe_kp] * 7, kd=[safe_kd] * 7,
                )
                return
            self._play_real_q_path(traj, gripper_end=gripper)
        else:
            self._send_cmd({"type": "set_speed", "speed": float(self.speed_var.get())})
            self._send_cmd({
                "type": "set_state",
                "joints_deg": joints_deg,
                "gripper": gripper,
                "sync_plan": sync_plan,
            })

    def _dispatch_cartesian(
        self,
        xyz: List[float],
        mode: str,
        arch_h: float,
        gripper: Optional[float] = None,
        on_real_done: Optional[Any] = None,
    ) -> bool:
        """统一执行 MoveL / Arch / MoveJ 笛卡尔目标（带全路径安全预检）"""
        if not self.is_enabled:
            self.status_var.set("当前处于失能（红灯），指令被忽略")
            return False

        c_rep = self.safety.check_cartesian_target(xyz)
        if c_rep.blocked and self.safety_block_var.get():
            self._set_ui_safety_override(c_rep.to_dict(), duration_sec=3.5)
            self.status_var.set(f"🚨 终点围栏拦截：{c_rep.summary_text}")
            return False

        if self.is_real_mode and self.real_robot is not None:
            self._ensure_real_planner()
            res = self._real_planner.plan_cartesian(
                q_start_rad=np.deg2rad(self.latest_angles_deg),
                target_xyz=xyz,
                mode=mode,
                arch_clearance_m=arch_h,
                safety_block_enabled=bool(self.safety_block_var.get()),
            )
            if not res.ok:
                self._set_ui_safety_override({"level": "danger", "summary": res.reason}, duration_sec=4.0)
                self.status_var.set(f"🚨 真机 {mode} 拦截：{res.reason}")
                return False
            q_path_deg = [np.rad2deg(q).tolist() for q in res.q_path_rad]
            self._play_real_q_path(q_path_deg, gripper_end=gripper, on_done=on_real_done)
            return True

        self._send_cmd({"type": "set_speed", "speed": float(self.speed_var.get())})
        self._send_cmd({
            "type": "set_ik_xyz",
            "xyz": xyz,
            "mode": mode,
            "arch_clearance": arch_h,
            "gripper": gripper,
        })
        return True

    def _on_slider_changed(self) -> None:
        if self._updating_sliders:
            return
        self._cancel_active_sequences()
        if self.mocap_ik_var.get():
            self.mocap_ik_var.set(False)
            self._send_cmd({"type": "mocap_ik", "enabled": False})
        q_deg = [round(v.get(), 1) for v in self.joint_vars]
        g_val = round(self.gripper_var.get(), 0)
        for i in range(6):
            self._color_joint_label(i, q_deg[i])
        if self.gripper_label is not None:
            self.gripper_label.configure(text=f"{g_val:5.0f}")
        self._dispatch_state(joints_deg=q_deg, gripper=g_val, sync_plan=False)
        spd, kp, kd = float(self.speed_var.get()), float(self.kp_var.get()), float(self.kd_var.get())
        self._show_code(
            f"robot.set_robot_state(\n"
            f"    target_joints={q_deg}, gripper_value={int(g_val)},\n"
            f"    joint_format='deg', speed={min(spd, self.safety.real_max_speed):.0f}, kp=[{kp:.1f}]*7, kd=[{kd:.1f}]*7\n"
            f")"
        )

    def _on_toggle_mocap_ik(self) -> None:
        self._cancel_active_sequences()
        en = bool(self.mocap_ik_var.get())
        omode = self.mocap_orient_var.get()
        self._send_cmd({"type": "mocap_ik", "enabled": en, "orient_mode": omode})
        if en:
            otxt = "垂直向下" if omode == "vertical" else "锁定当前姿态"
            self.status_var.set(f"✓ 3D 绿球 1:1 牵引已开启（{otxt} | 绿正常/黄近边/红拦截 | 已屏蔽连杆误拖）")
        else:
            self.status_var.set("3D 绿球牵引已关闭")

    def _on_mocap_orient_changed(self) -> None:
        omode = self.mocap_orient_var.get()
        if self.mocap_ik_var.get():
            self._send_cmd({"type": "mocap_ik", "enabled": True, "orient_mode": omode})
            otxt = "垂直向下" if omode == "vertical" else "锁定当前姿态"
            self.status_var.set(f"已切换 3D 绿球姿态模式：{otxt}")

    def _on_toggle_gravity_comp(self) -> None:
        gc = bool(self.gravity_comp_var.get())
        self._send_cmd({"type": "set_gravity_comp", "enabled": gc})
        self.status_var.set("✓ 已开启主动重力补偿（零下垂，1:1 轻盈跟手）" if gc else "⚠ 已关闭重力补偿（可直观感受自重下垂与 MIT Kp 抗重力效果）")

    def _on_mit_gains_changed(self) -> None:
        try:
            kp = float(self.kp_var.get())
            kd = float(self.kd_var.get())
        except Exception:
            return
        self._send_cmd({"type": "set_mit_gains", "kp": kp, "kd": kd})
        if self.ctrl_mode_var.get().upper() == "MIT":
            self.status_var.set(f"MIT 实时物理刚度已更新：Kp={kp:.0f}, Kd={kd:.1f}（调低更柔顺，调高更硬朗）")

    def _on_reset_objects(self) -> None:
        self._cancel_active_sequences()
        self._send_cmd({"type": "reset_objects"})
        self.status_var.set("已重置工作台上的红方块、蓝圆柱与绿长方体")

    # ==================================================================
    # 7. 一键真物理抓起抬升（MoveL 严格直线垂直下探与抬升！）
    # ==================================================================
    def _wait_traj_then(self, token: int, callback: Any, min_wait_ms: int = 350, settle_ms: int = 220) -> None:
        """精准等待上一段规划轨迹真正执行完成再衔接下一步（告别死等/抢跑！）"""
        t_start = time.perf_counter()

        def _poll():
            if self._closing or token != self._seq_token:
                return
            elapsed_ms = (time.perf_counter() - t_start) * 1000.0
            if elapsed_ms < min_wait_ms or self.latest_traj_busy:
                self.root.after(100, _poll)
            else:
                self.root.after(settle_ms, lambda: callback() if (not self._closing and token == self._seq_token) else None)

        self.root.after(120, _poll)

    def _on_demo_pick_and_lift(self) -> None:
        if self.is_real_mode:
            messagebox.showinfo("提示", "一键抓起演示仅用于 MuJoCo 桌面物体，真机请通过标定路点执行。")
            return
        if not self.is_enabled:
            messagebox.showwarning("已失能", "请先点击恢复使能（绿灯）。")
            return

        target_key, target_label, target_xyz = "red_cube", "红方块中心", [0.28, 0.0, 0.0205]
        sel = self.obj_listbox.curselection()
        if sel and int(sel[0]) < len(self.latest_scene_points):
            k, lbl, xyz = self.latest_scene_points[int(sel[0])]
            if k in GRASPABLE_KEYS:
                target_key, target_label, target_xyz = k, lbl, list(xyz)
        else:
            for k, lbl, xyz in self.latest_scene_points:
                if k == "red_cube":
                    target_key, target_label, target_xyz = k, lbl, list(xyz)
                    break

        self._cancel_active_sequences()
        token = self._seq_token
        self.mocap_ik_var.set(False)
        self._send_cmd({"type": "mocap_ik", "enabled": False})
        self._send_cmd({"type": "set_speed", "speed": 42.0})

        z_floor = self.safety.table_z_m + self.safety.grasp_z_min
        gx, gy, gz = target_xyz[0], target_xyz[1], max(z_floor, target_xyz[2])
        hover_xyz = [gx, gy, gz + 0.09]
        grasp_xyz = [gx, gy, gz]
        lift_xyz = [gx, gy, gz + 0.14]

        self._send_cmd({"type": "set_pick_marker", "xyz": grasp_xyz})
        self.status_var.set(f"🤏 [1/4] Arch 门型飞抵 {target_label} 上方悬停...")
        self._send_cmd({"type": "set_state", "joints_deg": None, "gripper": 950.0})
        self._send_cmd({"type": "set_ik_xyz", "xyz": hover_xyz, "mode": "Arch", "arch_clearance": 0.06})

        def _stage2_descend():
            self.status_var.set(f"🤏 [2/4] MoveL 直线垂直下降，对齐 {target_label} 腰部...")
            self._send_cmd({"type": "set_speed", "speed": 26.0})
            self._send_cmd({"type": "set_ik_xyz", "xyz": grasp_xyz, "mode": "MoveL"})
            self._wait_traj_then(token, _stage3_close, min_wait_ms=400, settle_ms=200)

        def _stage3_close():
            self.status_var.set(f"🤏 [3/4] 闭合高摩擦指垫夹紧 {target_label}...")
            self._send_cmd({"type": "set_state", "joints_deg": None, "gripper": 200.0})
            self.root.after(900, lambda: _stage4_lift() if (not self._closing and token == self._seq_token) else None)

        def _stage4_lift():
            self.status_var.set(f"🤏 [4/4] MoveL 直线垂直抬升 +14 cm...")
            self._send_cmd({"type": "set_speed", "speed": 28.0})
            self._send_cmd({"type": "set_ik_xyz", "xyz": lift_xyz, "mode": "MoveL"})
            self._wait_traj_then(token, _stage5_report, min_wait_ms=450, settle_ms=250)

        def _stage5_report():
            fl = sum(c[2] for c in self.latest_left_contacts)
            fr = sum(c[2] for c in self.latest_right_contacts)
            self.status_var.set(f"✓ 抓取抬升完成！左指={fl:.0f}mN, 右指={fr:.0f}mN（此时可切 MoveL 平移 X 测试！）")

        self._wait_traj_then(token, _stage2_descend, min_wait_ms=400, settle_ms=180)

    def _on_tactile_grasp(self) -> None:
        if not self.is_enabled:
            messagebox.showwarning("已失能", "请先点击恢复使能（绿灯）。")
            return
        self._cancel_active_sequences()
        token = self._seq_token
        self.status_var.set("压触闭环轻抓中：平滑闭合直至双指均建立稳定接触力...")

        def _step():
            if self._closing or token != self._seq_token:
                return
            f_l = sum(c[2] for c in self.latest_left_contacts)
            f_r = sum(c[2] for c in self.latest_right_contacts)
            if (f_l >= 1200.0 and f_r >= 1200.0) or (f_l + f_r >= 4500.0):
                self.status_var.set(f"✓ 双指压触夹稳！左指={f_l:.0f}mN, 右指={f_r:.0f}mN (夹爪={self.latest_gripper:.0f})")
                return
            if self.latest_gripper <= 80.0:
                self.status_var.set("夹爪已闭合至下限（两指间可能无物体）")
                return
            self._dispatch_state(gripper=max(0.0, self.latest_gripper - 45.0))
            self.root.after(110, _step)

        _step()

    def _on_open_gripper(self) -> None:
        self._cancel_active_sequences()
        self._dispatch_state(gripper=950.0)
        self.status_var.set("已松开夹爪 (gripper=950)")
        self._show_code("robot.set_robot_state(gripper_value=950)")

    # ==================================================================
    # 8. 路点编排表格（增/删/改序/切模式/双击试跑/回放/JSON存取/安全脚本导出）
    # ==================================================================
    def _refresh_wp_tree(self, select_idx: Optional[int] = None) -> None:
        self.wp_tree.delete(*self.wp_tree.get_children())
        for idx, wp in enumerate(self.waypoints):
            x, y, z = wp["xyz"]
            self.wp_tree.insert(
                "", tk.END, iid=str(idx),
                values=(idx + 1, wp["mode"], f"{x:+.3f}", f"{y:+.3f}", f"{z:+.3f}", int(round(wp["gripper"]))),
            )
        if select_idx is not None and 0 <= select_idx < len(self.waypoints):
            self.wp_tree.selection_set(str(select_idx))
            self.wp_tree.see(str(select_idx))
            self._on_wp_select()
        else:
            self.wp_detail_var.set(f"路点详情：共 {len(self.waypoints)} 条（双击某行单步试跑，滚轮可上下翻阅）")

    def _selected_wp_index(self) -> Optional[int]:
        sel = self.wp_tree.selection()
        if not sel:
            return None
        try:
            idx = int(sel[0])
            return idx if 0 <= idx < len(self.waypoints) else None
        except Exception:
            return None

    def _on_wp_select(self) -> None:
        idx = self._selected_wp_index()
        if idx is None:
            return
        wp = self.waypoints[idx]
        q_str = ", ".join(f"{a:+.1f}°" for a in wp["joints_deg"])
        self.wp_detail_var.set(f"WP#{idx+1} [{wp['mode']}]: [{q_str}]")

    def _on_add_waypoint(self) -> None:
        wp = {
            "mode": self.motion_mode_var.get(),
            "xyz": [round(float(v), 4) for v in self.latest_grasp_pos],
            "joints_deg": [round(float(a), 1) for a in self.latest_angles_deg],
            "gripper": float(round(self.latest_gripper, 0)),
            "arch_h": round(float(self.arch_h_var.get()), 3),
        }
        self.waypoints.append(wp)
        self._refresh_wp_tree(select_idx=len(self.waypoints) - 1)
        self.status_var.set(f"✓ 已记录 WP#{len(self.waypoints)} [{wp['mode']}] XYZ={wp['xyz']} grip={int(wp['gripper'])}")

    def _on_cycle_wp_mode(self) -> None:
        idx = self._selected_wp_index()
        if idx is None:
            messagebox.showinfo("提示", "请先在路点表格中选中一行。")
            return
        cur = self.waypoints[idx]["mode"]
        nxt = VALID_MODES[(VALID_MODES.index(cur) + 1) % len(VALID_MODES)] if cur in VALID_MODES else "MoveL"
        self.waypoints[idx]["mode"] = nxt
        self._refresh_wp_tree(select_idx=idx)
        self.status_var.set(f"已将 WP#{idx+1} 的执行模式切换为 {nxt}")

    def _on_delete_waypoint(self) -> None:
        idx = self._selected_wp_index()
        if idx is None:
            messagebox.showinfo("提示", "请先选中要删除的路点行。")
            return
        self.waypoints.pop(idx)
        nxt_sel = min(idx, len(self.waypoints) - 1) if self.waypoints else None
        self._refresh_wp_tree(select_idx=nxt_sel)

    def _on_move_waypoint(self, delta: int) -> None:
        idx = self._selected_wp_index()
        if idx is None:
            return
        nxt = idx + delta
        if 0 <= nxt < len(self.waypoints):
            self.waypoints[idx], self.waypoints[nxt] = self.waypoints[nxt], self.waypoints[idx]
            self._refresh_wp_tree(select_idx=nxt)

    def _on_clear_waypoints(self) -> None:
        self._cancel_active_sequences()
        self.waypoints.clear()
        self._refresh_wp_tree()

    def _execute_single_waypoint(self, idx: int, on_real_done: Optional[Any] = None) -> bool:
        wp = self.waypoints[idx]
        mode = wp.get("mode", "MoveL")
        self.wp_tree.selection_set(str(idx))
        self.wp_tree.see(str(idx))
        self._on_wp_select()

        if mode in ("MoveL", "Arch"):
            return self._dispatch_cartesian(
                xyz=wp["xyz"],
                mode=mode,
                arch_h=float(wp.get("arch_h", self.arch_h_var.get())),
                gripper=wp["gripper"],
                on_real_done=on_real_done,
            )
        else:
            self._dispatch_state(joints_deg=wp["joints_deg"], gripper=wp["gripper"], sync_plan=True)
            if self.is_real_mode and on_real_done:
                self.root.after(1200, on_real_done)
            return True

    def _on_wp_double_click(self) -> None:
        idx = self._selected_wp_index()
        if idx is None:
            return
        self._cancel_active_sequences()
        self.mocap_ik_var.set(False)
        self._send_cmd({"type": "mocap_ik", "enabled": False})
        wp = self.waypoints[idx]
        self.status_var.set(f"▶ 单步试跑 WP#{idx+1} [{wp['mode']}] ...")
        self._execute_single_waypoint(idx)

    def _on_replay_waypoints(self) -> None:
        if not self.waypoints:
            messagebox.showinfo("提示", "请先点击「+ 记录路点」添加路点。")
            return
        self._cancel_active_sequences()
        token = self._seq_token
        self.mocap_ik_var.set(False)
        self._send_cmd({"type": "mocap_ik", "enabled": False})

        def _play(idx: int):
            if self._closing or token != self._seq_token:
                return
            if idx >= len(self.waypoints):
                self.status_var.set("✓ 全部路点已按各自模式平滑回放完成！")
                return
            wp = self.waypoints[idx]
            self.status_var.set(f"▶ 回放路点 {idx+1}/{len(self.waypoints)} [{wp['mode']}] ...")
            if self.is_real_mode:
                ok = self._execute_single_waypoint(idx, on_real_done=lambda: self.root.after(400, lambda: _play(idx + 1)))
                if not ok:
                    self.status_var.set(f"🚨 回放中断：WP#{idx+1} 未通过安全预检")
            else:
                ok = self._execute_single_waypoint(idx)
                if not ok:
                    self.status_var.set(f"🚨 回放中断：WP#{idx+1} 未通过安全预检")
                    return
                self._wait_traj_then(token, lambda: _play(idx + 1), min_wait_ms=420, settle_ms=260)

        _play(0)

    def _on_save_waypoints_json(self) -> None:
        if not self.waypoints:
            messagebox.showinfo("提示", "当前没有可保存的路点。")
            return
        out_dir = Path(r"C:\Robotic\projects\grasp\01_data_collection\configs")
        out_dir.mkdir(parents=True, exist_ok=True)
        fname = f"waypoints_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
        path = filedialog.asksaveasfilename(
            title="保存路点序列 (JSON)", initialdir=str(out_dir), initialfile=fname,
            defaultextension=".json", filetypes=[("JSON File", "*.json")],
        )
        if not path:
            return
        Path(path).write_text(json.dumps({"robot": "Alicia_M_v1_2", "waypoints": self.waypoints}, indent=2, ensure_ascii=False), encoding="utf-8")
        self.status_var.set(f"✓ 已保存 {len(self.waypoints)} 条路点至 {path}")

    def _on_load_waypoints_json(self) -> None:
        init_dir = Path(r"C:\Robotic\projects\grasp\01_data_collection\configs")
        path = filedialog.askopenfilename(
            title="读取路点序列 (JSON)", initialdir=str(init_dir if init_dir.exists() else Path(r"C:\Robotic")),
            filetypes=[("JSON File", "*.json")],
        )
        if not path:
            return
        try:
            raw = json.loads(Path(path).read_text(encoding="utf-8"))
            wps = raw["waypoints"] if isinstance(raw, dict) and "waypoints" in raw else raw
            cleaned = []
            for item in wps:
                cleaned.append({
                    "mode": item.get("mode", "MoveL") if item.get("mode") in VALID_MODES else "MoveL",
                    "xyz": [float(v) for v in item["xyz"][:3]],
                    "joints_deg": [float(a) for a in item["joints_deg"][:6]],
                    "gripper": float(item.get("gripper", 900.0)),
                    "arch_h": float(item.get("arch_h", 0.08)),
                })
            self.waypoints = cleaned
            self._refresh_wp_tree(select_idx=0 if cleaned else None)
            self.status_var.set(f"✓ 已加载 {len(cleaned)} 条路点：{Path(path).name}")
        except Exception as exc:
            messagebox.showerror("读取失败", f"无法解析路点文件：\n{exc}")

    def _on_export_script(self) -> None:
        if not self.waypoints:
            messagebox.showinfo("提示", "请先记录至少 1 个路点。")
            return
        out_dir = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\scripts")
        out_dir.mkdir(parents=True, exist_ok=True)
        fname = f"safe_real_deploy_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.py"
        save_path = filedialog.asksaveasfilename(
            title="导出安全加固版 alicia_m_sdk 真机脚本",
            initialdir=str(out_dir), initialfile=fname,
            defaultextension=".py", filetypes=[("Python Script", "*.py")],
        )
        if not save_path:
            return

        spd = int(min(float(self.speed_var.get()), self.safety.real_max_speed))
        kp = float(min(float(self.kp_var.get()), self.safety.mit_kp_max))
        kd = float(max(float(self.kd_var.get()), self.safety.mit_kd_min))
        port = self.port_var.get().strip() or "COM9"

        lines = [
            '"""由 Alicia-M 上位机 V3.1 导出的真机脚本（内置 MoveL/Arch/MoveJ 全路径安全预检 + 退出安全停泊）"""',
            "import argparse, signal, sys, time",
            "import numpy as np",
            "import alicia_m_sdk",
            "",
            "sys.path.insert(0, r'C:\\Robotic')",
            "from studio.core.safety_guard import SafetyGuard",
            "from studio.core.trajectory_planner import TrajectoryPlanner",
            "from studio.sim.scene_builder import build_workbench_model",
            "",
            f"SAFE_SPEED = {spd}",
            f"MIT_KP = [{kp}] * 7",
            f"MIT_KD = [{kd}] * 7",
            "ZERO = [0.0] * 7",
            "WAYPOINTS = [",
        ]
        for wp in self.waypoints:
            lines.append(f"    {wp!r},")
        lines += [
            "]",
            "",
            "def send_q_path(robot, safety, q_path_deg, gripper_val, speed=SAFE_SPEED):",
            "    st = robot.get_robot_state('joint_gripper')",
            "    last_q = np.rad2deg(st['angles'])",
            "    sampled = []",
            "    for qd in q_path_deg:",
            "        arr = np.asarray(qd, dtype=np.float64)",
            "        if float(np.max(np.abs(arr - last_q))) >= 4.0 or qd is q_path_deg[-1]:",
            "            sampled.append([round(float(x), 2) for x in arr])",
            "            last_q = arr",
            "    if not sampled:",
            "        sampled = [q_path_deg[-1]]",
            "    for idx, q_step in enumerate(sampled):",
            "        g_arg = gripper_val if idx == len(sampled) - 1 else None",
            "        robot.set_robot_state(",
            "            target_joints=q_step, gripper_value=g_arg, joint_format='deg',",
            "            speed=min(speed, safety.real_max_speed), wait_for_completion=True,",
            "            kp=MIT_KP, kd=MIT_KD, torque=ZERO, vel_ref=ZERO,",
            "        )",
            "",
            "def main():",
            "    parser = argparse.ArgumentParser()",
            f"    parser.add_argument('--port', default='{port}')",
            "    args = parser.parse_args()",
            "    safety = SafetyGuard.load()",
            "    fk_model, _ = build_workbench_model()",
            "    planner = TrajectoryPlanner(fk_model, safety)",
            "    aborted = {'flag': False}",
            "    def _on_sig(_s, _f):",
            "        print('\\n[安全中断] 收到中止信号，即将平滑停泊后再退出...')",
            "        aborted['flag'] = True",
            "    signal.signal(signal.SIGINT, _on_sig)",
            "    signal.signal(signal.SIGTERM, _on_sig)",
            "",
            "    with alicia_m_sdk.create_robot(port=args.port) as robot:",
            "        if robot.control_mode.value == 'mit':",
            "            robot.initialize_mit_gains(kp=MIT_KP, kd=MIT_KD, torque=ZERO, vel_ref=ZERO)",
            "        try:",
            "            for i, wp in enumerate(WAYPOINTS, 1):",
            "                if aborted['flag']:",
            "                    break",
            "                st = robot.get_robot_state('joint_gripper')",
            "                q_cur_rad = np.asarray(st['angles'], dtype=np.float64)",
            "                mode = wp.get('mode', 'MoveL')",
            "                print(f'规划路点 {i}/{len(WAYPOINTS)} [{mode}] XYZ={wp[\"xyz\"]} grip={wp[\"gripper\"]}')",
            "                if mode in ('MoveL', 'Arch'):",
            "                    res = planner.plan_cartesian(q_cur_rad, wp['xyz'], mode=mode, arch_clearance_m=wp.get('arch_h', 0.08))",
            "                else:",
            "                    res = planner.plan_joint_sync(q_cur_rad, np.deg2rad(wp['joints_deg']))",
            "                if not res.ok:",
            "                    print(f'  [安全拦截] {res.reason}')",
            "                    break",
            "                q_path_deg = [np.rad2deg(q).tolist() for q in res.q_path_rad]",
            "                send_q_path(robot, safety, q_path_deg, wp['gripper'])",
            "                time.sleep(0.35)",
            "        finally:",
            "            print('[安全停泊] 正在平滑返回安全停泊姿态...')",
            "            st = robot.get_robot_state('joint_gripper')",
            "            cur_deg = [float(a) for a in np.rad2deg(st['angles'])]",
            "            park_traj = safety.cosine_interpolate_joints(cur_deg, safety.safe_park_joints_deg, max_step_deg=6.0)",
            "            send_q_path(robot, safety, park_traj, 900.0, speed=15.0)",
            "",
            "if __name__ == '__main__':",
            "    main()",
            "",
        ]
        Path(save_path).write_text("\n".join(lines), encoding="utf-8")
        messagebox.showinfo(
            "导出成功",
            f"已导出安全加固版真机脚本（按每条路点的 MoveL/Arch/MoveJ 执行并内置全路径预检）：\n{save_path}",
        )

    # ==================================================================
    # 9. 使能 / 模式 / 快捷动作 / 真机安全连接
    # ==================================================================
    def _on_toggle_enable(self) -> None:
        if self.is_enabled and self.is_real_mode:
            if not messagebox.askokcancel(
                "真机失能安全确认",
                "失能后机械臂电机将立即卸力！\n请先用手托住机械臂，防止悬空坠落撞击桌面！\n\n确认继续失能吗？",
            ):
                return
        self._cancel_active_sequences()
        self.is_enabled = not self.is_enabled
        if self.is_real_mode and self.real_robot is not None:
            self.real_robot.enable_robot() if self.is_enabled else self.real_robot.disable_robot()
        else:
            self._send_cmd({"type": "enable", "enabled": self.is_enabled})
        if self.is_enabled:
            self.enable_btn.configure(text="● 已使能 (绿灯)", bg="#1f883d")
            self.status_var.set("已使能（绿灯）：恢复伺服保持")
            self._show_code("robot.enable_robot()   # 绿灯上电受控")
        else:
            self.mocap_ik_var.set(False)
            self.enable_btn.configure(text="● 已失能 (红灯)", bg="#cf222e")
            self.status_var.set("已失能（红灯）：注意机械臂已卸力")
            self._show_code("robot.disable_robot()  # 红灯失能卸力")

    def _on_toggle_mode(self) -> None:
        nxt = "pv" if self.ctrl_mode_var.get().upper() == "MIT" else "mit"
        if self.is_real_mode and self.real_robot is not None:
            if not messagebox.askokcancel("安全确认", f"切换真机到 {nxt.upper()} 模式瞬间会短暂失能，请扶住机械臂！"):
                return
            self.real_robot.switch_mode(nxt)
        else:
            self._send_cmd({"type": "switch_mode", "mode": nxt})
        self.ctrl_mode_var.set(nxt.upper())
        if nxt == "pv":
            self.status_var.set("已切换至 PV 模式（高刚度位置-速度硬朗追踪，几乎零静差）")
        else:
            self.status_var.set(f"已切换至 MIT 模式（阻抗柔顺追踪，实时联动 Kp={self.kp_var.get():.0f} / Kd={self.kd_var.get():.1f}）")
        self._show_code(f"robot.switch_mode('{nxt}')")

    def _safe_park_and_disconnect_real(self) -> None:
        if self.real_robot is None:
            return
        try:
            if self.is_enabled and messagebox.askyesno(
                "断开真机前安全停泊",
                "是否先以低速 (speed=15) 平滑移动至安全停泊姿态后再断开串口？",
            ):
                st = self.real_robot.get_robot_state("joint_gripper")
                q_now = [float(a) for a in np.rad2deg(st["angles"])]
                traj = self.safety.cosine_interpolate_joints(q_now, self.safety.safe_park_joints_deg, max_step_deg=6.0)
                for q_step in traj:
                    self.real_robot.set_robot_state(
                        target_joints=q_step, joint_format="deg", speed=15.0, wait_for_completion=True,
                        kp=[self.safety.mit_kp_default] * 7, kd=[self.safety.mit_kd_default] * 7,
                    )
        except Exception:
            pass
        try:
            self.real_robot.disconnect()
        except Exception:
            pass
        self.real_robot = None

    def _on_switch_connection(self) -> None:
        self._cancel_active_sequences()
        want_real = self.conn_mode_var.get() == "real"
        if not want_real:
            self._safe_park_and_disconnect_real()
            self.is_real_mode = False
            self.status_var.set("已安全切回 MuJoCo 物理仿真工作台")
            return

        port = self.port_var.get().strip()
        if not messagebox.askokcancel(
            "连接真机安全检查清单",
            f"即将连接真机串口 {port}，请确认：\n"
            f"1. 已关闭 Synria Desk（避免抢占串口）；\n"
            f"2. 机械臂周围工作台已清空障碍物，手边可随时按 Esc 急停；\n"
            f"3. 已自动开启全路径预检、防撞桌拦截、速度上限≤{self.safety.real_max_speed:.0f}。\n\n"
            f"确认连接真机吗？",
        ):
            self.conn_mode_var.set("sim")
            return

        try:
            import alicia_m_sdk
            real_r = alicia_m_sdk.create_robot(port=port)
            st = real_r.get_robot_state("joint_gripper")
            self.latest_angles_deg = [float(a) for a in np.rad2deg(st["angles"])]
            self.latest_gripper = float(st["gripper"])
            self._sync_ui_from_cache()

            if real_r.control_mode.value == "mit":
                kp0, kd0 = self.safety.mit_kp_default, self.safety.mit_kd_default
                real_r.initialize_mit_gains(kp=[kp0] * 7, kd=[kd0] * 7, torque=[0.0] * 7, vel_ref=[0.0] * 7)
                self.kp_var.set(kp0)
                self.kd_var.set(kd0)

            self.speed_var.set(self.safety.real_default_speed)
            self.safety_block_var.set(True)
            self.real_robot = real_r
            self.is_real_mode = True
            self.mocap_ik_var.set(False)
            self._send_cmd({"type": "mocap_ik", "enabled": False})
            self.ctrl_mode_var.set(real_r.control_mode.value.upper())
            self.status_var.set(
                f"✓ 已安全连接真机 {port} ({self.ctrl_mode_var.get()})，已同步姿态并限速 speed={self.safety.real_default_speed:.0f}"
            )
        except Exception as exc:
            self.conn_mode_var.set("sim")
            messagebox.showerror("真机连接失败", f"串口 {port} 连接失败：\n{exc}")

    def _on_go_home(self) -> None:
        self._cancel_active_sequences()
        self.mocap_ik_var.set(False)
        self._send_cmd({"type": "mocap_ik", "enabled": False})
        self._dispatch_state(joints_deg=[0.0] * 6, gripper=1000.0, sync_plan=True)
        self._show_code(f"robot.go_home(speed={min(self.speed_var.get(), self.safety.real_max_speed):.0f})")

    def _on_preset_ready(self) -> None:
        self._cancel_active_sequences()
        self.mocap_ik_var.set(False)
        self._send_cmd({"type": "mocap_ik", "enabled": False})
        preset = [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]
        self._dispatch_state(joints_deg=preset, gripper=900.0, sync_plan=True)
        self._show_code(
            f"robot.set_robot_state(target_joints={preset}, gripper_value=900, joint_format='deg', "
            f"speed={min(self.speed_var.get(), self.safety.real_max_speed):.0f})"
        )

    def _on_ik_move(self) -> None:
        try:
            x, y, z = float(self.ik_x_var.get()), float(self.ik_y_var.get()), float(self.ik_z_var.get())
        except ValueError:
            messagebox.showerror("输入错误", "X / Y / Z 请输入有效数字（单位：米）。")
            return

        self._cancel_active_sequences()
        self.mocap_ik_var.set(False)
        self._send_cmd({"type": "mocap_ik", "enabled": False})
        mode = self.motion_mode_var.get()
        arch_h = float(self.arch_h_var.get())
        if self._dispatch_cartesian([x, y, z], mode=mode, arch_h=arch_h):
            self.status_var.set(f"▶ 正在执行 {mode} 轨迹到 ({x:+.3f}, {y:+.3f}, {z:+.3f}) m...")

    def _on_close(self) -> None:
        if self._closing:
            return
        self._closing = True
        self._cancel_active_sequences()
        self.stop_evt.set()
        try:
            self.cmd_q.put_nowait({"type": "quit"})
        except Exception:
            pass
        if self.real_robot is not None:
            self._safe_park_and_disconnect_real()
        for p in (self._sim_proc, self._d405_proc):
            if p is not None and p.is_alive():
                p.join(timeout=1.2)
                if p.is_alive():
                    p.terminate()
        try:
            self.root.destroy()
        except Exception:
            pass


def launch(launch_viewer: bool = True) -> None:
    mp.freeze_support()
    root = tk.Tk()
    MuJoCoStudioPanel(root, launch_viewer=launch_viewer)
    root.mainloop()
