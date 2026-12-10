"""
advanced_dialog.py — 独立的「⚙ 高级与标定」工程弹窗

将低频/进阶工程能力从主界面剥离，确保日常操控极致简洁：
    - 标签 1：MIT 逐关节调参 + 重力前馈 + 高空安全自动校准向导 + PyQtGraph 实时波形
    - 标签 2：多工作区管理/多视角巡检 + SDK vs MuJoCo FK 结构一致性核验 + 腕部 D405 手眼标定
    - 标签 3：等价原厂 `alicia_m_sdk` 实时代码预览
"""

from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from studio.calibration.hand_eye import rot_to_rpy_deg
from studio.core.safety_guard import SafetyGuard
from studio.ui_qt.telemetry_widget import TelemetryPlotWidget


class AdvancedSettingsDialog(QDialog):
    """非模态高级设置与标定工程弹窗（日常关闭零干扰，调参/标定时一键打开）。"""

    def __init__(self, safety: SafetyGuard, T_link6_cam_cv, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.safety = safety
        self.setWindowTitle("⚙ 高级设置、MIT 自校准与 Sim-to-Real 标定")
        self.resize(980, 720)
        self.setModal(False)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 8, 8, 8)
        self.tabs = QTabWidget()
        lay.addWidget(self.tabs, 1)

        self.tabs.addTab(self._wrap_scroll(self._build_mit_tab()), "⚙ MIT 调参与自校准")
        self.tabs.addTab(self._build_calib_tab(T_link6_cam_cv), "📐 手眼标定、结构核验与工作区管理")
        self.tabs.addTab(self._build_code_tab(), "💻 等价原厂 SDK 代码")

    def _wrap_scroll(self, inner: QWidget) -> QScrollArea:
        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sc.setFrameShape(QScrollArea.NoFrame)
        sc.setWidget(inner)
        return sc

    def _build_mit_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(8)

        # 上半区：左右并排（左：预设 + 7轴增益；右：自动校准向导）
        top_row = QHBoxLayout()
        top_row.setSpacing(8)

        # 左侧：预设 + 全物理前馈 + SysID 辨识 + 逐关节增益
        left_col = QVBoxLayout()
        gb1 = QGroupBox("1. 阻抗预设、全物理前馈与动力学辨识 (SysID)")
        g1 = QVBoxLayout(gb1)
        prow = QHBoxLayout()
        self.mit_soft_btn = QPushButton("柔顺 (Soft)")
        self.mit_bal_btn = QPushButton("平衡推荐 (Balanced)")
        self.mit_bal_btn.setObjectName("primaryBtn")
        self.mit_stiff_btn = QPushButton("高刚度 (Stiff)")
        for b in (self.mit_soft_btn, self.mit_bal_btn, self.mit_stiff_btn):
            prow.addWidget(b)
        g1.addLayout(prow)

        ff_row = QHBoxLayout()
        self.mit_ff_chk = QCheckBox("重力前馈")
        self.mit_ff_chk.setChecked(True)
        ff_row.addWidget(self.mit_ff_chk)
        ff_row.addWidget(QLabel("比例:"))
        self.mit_ff_sb = QDoubleSpinBox()
        self.mit_ff_sb.setRange(0.0, 1.0)
        self.mit_ff_sb.setSingleStep(0.05)
        self.mit_ff_sb.setValue(self.safety.mit_gravity_comp_scale)
        ff_row.addWidget(self.mit_ff_sb)
        self.mit_fric_chk = QCheckBox("摩擦前馈")
        self.mit_fric_chk.setChecked(True)
        self.mit_fric_chk.setToolTip("启用 SysID 辨识的库仑静摩擦 + 粘性摩擦前馈（严格由参考速度驱动，根治低速卡顿）")
        ff_row.addWidget(self.mit_fric_chk)
        self.mit_iner_chk = QCheckBox("惯量前馈")
        self.mit_iner_chk.setChecked(True)
        self.mit_iner_chk.setToolTip("启用 SysID 辨识的等效转动惯量加速前馈")
        ff_row.addWidget(self.mit_iner_chk)
        g1.addLayout(ff_row)

        sys_row = QHBoxLayout()
        self.sysid_full_btn = QPushButton("🔬 15s 动力学/摩擦辨识 (SysID)")
        self.sysid_full_btn.setObjectName("primaryBtn")
        self.sysid_payload_btn = QPushButton("⚖ 3s 末端负载快检")
        sys_row.addWidget(self.sysid_full_btn, 3)
        sys_row.addWidget(self.sysid_payload_btn, 2)
        g1.addLayout(sys_row)

        self.sysid_status_lbl = QLabel("动力学档案：尚未实机辨识（当前使用 URDF 重力前馈）")
        self.sysid_status_lbl.setWordWrap(True)
        self.sysid_status_lbl.setStyleSheet("color: #8b949e; font-size: 11px;")
        g1.addWidget(self.sysid_status_lbl)
        left_col.addWidget(gb1)

        gb2 = QGroupBox("2. 7 电机逐关节 Kp / Kd")
        g2 = QVBoxLayout(gb2)
        grid = QGridLayout()
        grid.addWidget(QLabel("电机"), 0, 0)
        grid.addWidget(QLabel("Kp"), 0, 1)
        grid.addWidget(QLabel("Kd"), 0, 2)
        grid.addWidget(QLabel("上限"), 0, 3)

        self.kp_sbs: List[QDoubleSpinBox] = []
        self.kd_sbs: List[QDoubleSpinBox] = []
        names = ["J1 底座", "J2 大臂", "J3 小臂", "J4 腕旋", "J5 腕俯", "J6 末端", "M7 夹爪"]
        for i in range(7):
            grid.addWidget(QLabel(names[i]), i + 1, 0)
            kps = QDoubleSpinBox()
            kps.setRange(20.0, float(self.safety.mit_kp_per_joint_max[i]))
            kps.setSingleStep(10.0)
            kps.setDecimals(1)
            kps.setValue(self.safety.mit_kp_per_joint_default[i])
            grid.addWidget(kps, i + 1, 1)

            kds = QDoubleSpinBox()
            kd_lo = min(float(self.safety.mit_kd_min), [1.0, 1.0, 1.0, 0.55, 0.65, 0.50, 1.0][i])
            kds.setRange(kd_lo, float(self.safety.mit_kd_per_joint_max[i]))
            kds.setSingleStep(0.1)
            kds.setDecimals(2)
            kds.setValue(self.safety.mit_kd_per_joint_default[i])
            grid.addWidget(kds, i + 1, 2)

            lim_lbl = QLabel(f"Kp≤{self.safety.mit_kp_per_joint_max[i]:.0f} Kd≤{self.safety.mit_kd_per_joint_max[i]:.1f}")
            lim_lbl.setStyleSheet("color: #8b949e; font-size: 10px;")
            grid.addWidget(lim_lbl, i + 1, 3)
            self.kp_sbs.append(kps)
            self.kd_sbs.append(kds)
        g2.addLayout(grid)

        arow = QHBoxLayout()
        self.mit_apply_btn = QPushButton("✓ 立即应用")
        self.mit_apply_btn.setObjectName("primaryBtn")
        self.mit_save_btn = QPushButton("💾 保存至 YAML")
        arow.addWidget(self.mit_apply_btn)
        arow.addWidget(self.mit_save_btn)
        g2.addLayout(arow)
        left_col.addWidget(gb2)
        top_row.addLayout(left_col, 1)

        # 右侧：8 档速度区间贝叶斯寻优表 (SysID + GP-BO 自动达标 >=90 并保存)
        gb3 = QGroupBox("3. 速度分段 MIT 贝叶斯寻优表 (GP-BO 自动达标 ≥90 落盘)")
        g3 = QVBoxLayout(gb3)
        tip = QLabel(
            "推荐先跑左侧「15s 动力学/摩擦 SysID」再点「一键全段建表」：每段基于 Matérn-5/2 高斯过程贝叶斯优化 (丝滑45%+精度40%+零超调15%) "
            "自动寻优至 ≥90 分并保存至 safety_limits.yaml，日常切速度自动查表调用！"
        )
        tip.setWordWrap(True)
        tip.setStyleSheet("color: #8b949e; font-size: 11px;")
        g3.addWidget(tip)

        # 8 档速度区间总表 (11-15 ~ 46-50)
        self.speed_band_table = QTableWidget(0, 5)
        self.speed_band_table.setHorizontalHeaderLabels(["速度区间", "状态", "平稳分", "重力补偿", "J1~J6 Kp 摘要"])
        self.speed_band_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.speed_band_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.speed_band_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.speed_band_table.setMaximumHeight(145)
        g3.addWidget(self.speed_band_table)

        tparam = QHBoxLayout()
        tparam.addWidget(QLabel("目标达标分:"))
        self.target_score_sb = QDoubleSpinBox()
        self.target_score_sb.setRange(75.0, 98.0)
        self.target_score_sb.setValue(90.0)
        self.target_score_sb.setDecimals(1)
        tparam.addWidget(self.target_score_sb)
        tparam.addWidget(QLabel("单段最大轮数:"))
        self.tune_rounds_sb = QSpinBox()
        self.tune_rounds_sb.setRange(1, 10)
        self.tune_rounds_sb.setValue(6)
        tparam.addWidget(self.tune_rounds_sb)
        g3.addLayout(tparam)

        tbtns = QHBoxLayout()
        self.calib_sel_band_btn = QPushButton("🚀 闭环校准选中段 (≥90自动存)")
        self.calib_sel_band_btn.setObjectName("primaryBtn")
        self.calib_all_bands_btn = QPushButton("⚡ 一键全段建表 (11~50)")
        self.calib_all_bands_btn.setObjectName("warnBtn")
        self.bench_start_btn = QPushButton("🧪 单次验证")
        self.bench_start_btn.setObjectName("successBtn")
        self.tune_abort_btn = QPushButton("⏹ 中止")
        self.tune_abort_btn.setObjectName("dangerBtn")
        self.tune_abort_btn.setEnabled(False)
        for b in (self.calib_sel_band_btn, self.calib_all_bands_btn, self.bench_start_btn, self.tune_abort_btn):
            tbtns.addWidget(b)
        g3.addLayout(tbtns)

        self.tune_status_lbl = QLabel("待机：切入真机 MIT 模式后可一键闭环校准当前段或自动建全表")
        self.tune_status_lbl.setWordWrap(True)
        self.tune_status_lbl.setStyleSheet("color: #79c0ff;")
        g3.addWidget(self.tune_status_lbl)

        self.tune_table = QTableWidget(0, 7)
        self.tune_table.setHorizontalHeaderLabels(["轴", "Kp/Kd", "跟踪RMS°", "顿挫°/s", "力矩纹波", "评分", "结论与建议"])
        self.tune_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        g3.addWidget(self.tune_table, 1)
        top_row.addWidget(gb3, 2)
        lay.addLayout(top_row, 3)

        self.refresh_speed_band_table()

        # 下半区：实时遥测波形
        self.telemetry_widget = TelemetryPlotWidget()
        self.telemetry_widget.setMinimumHeight(195)
        lay.addWidget(self.telemetry_widget, 2)
        return w

    def refresh_speed_band_table(self, active_band: str = "") -> None:
        items = list(self.safety.mit_speed_table.items())
        self.speed_band_table.setRowCount(len(items))
        sel_row = 0
        for r, (bkey, entry) in enumerate(items):
            cal = bool(entry.get("calibrated", False))
            sc = float(entry.get("score", 0.0))
            gs = float(entry.get("gravity_scale", 0.65))
            kps = [int(round(x)) for x in entry.get("kp", [])[:6]]
            prefix = "★ " if bkey == active_band else ""
            if bkey == active_band:
                sel_row = r
            st_txt = f"✓ 已校准" if cal else "默认预设"
            sc_txt = f"{sc:.1f}" if sc > 0 else "--"
            vals = [prefix + bkey, st_txt, sc_txt, f"{gs:.2f}", str(kps)]
            for c, txt in enumerate(vals):
                it = QTableWidgetItem(txt)
                if c == 0:
                    it.setData(Qt.UserRole, bkey)
                self.speed_band_table.setItem(r, c, it)
        if items:
            self.speed_band_table.selectRow(sel_row)

    def selected_speed_band(self) -> str:
        r = self.speed_band_table.currentRow()
        if r >= 0:
            it = self.speed_band_table.item(r, 0)
            if it is not None and it.data(Qt.UserRole):
                return str(it.data(Qt.UserRole))
        keys = self.safety.get_speed_band_keys()
        return keys[1] if len(keys) > 1 else (keys[0] if keys else "16-20")

    def _build_calib_tab(self, T_link6_cam_cv) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(8)

        # A. 工作区管理与多视角巡检
        gb_ws = QGroupBox("A. 已保存工作区列表与多视角巡检")
        gws = QVBoxLayout(gb_ws)
        self.ws_table = QTableWidget(0, 4)
        self.ws_table.setHorizontalHeaderLabels(["工作区名称", "XY 范围 (cm)", "台面 Z(mm)", "来源"])
        self.ws_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.ws_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.ws_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.ws_table.setMinimumHeight(130)
        gws.addWidget(self.ws_table)

        wbtn = QHBoxLayout()
        self.ws_activate_btn = QPushButton("✓ 激活选中区")
        self.ws_activate_btn.setObjectName("successBtn")
        self.ws_goto_scan_btn = QPushButton("移至该区俯视位")
        self.ws_scan_btn = QPushButton("🔍 多视角巡检发现 (ArUco+台面)")
        self.ws_del_btn = QPushButton("删除选中区")
        for b in (self.ws_activate_btn, self.ws_goto_scan_btn, self.ws_scan_btn, self.ws_del_btn):
            wbtn.addWidget(b)
        gws.addLayout(wbtn)
        lay.addWidget(gb_ws)

        # B. 结构一致性核验
        gb_fk = QGroupBox("B. 仿真 vs 真机结构一致性核验 (SDK FK vs MuJoCo FK)")
        gfk = QHBoxLayout(gb_fk)
        self.fk_audit_btn = QPushButton("📐 一键核验结构一致性")
        self.fk_audit_btn.setObjectName("primaryBtn")
        gfk.addWidget(self.fk_audit_btn)
        self.fk_result_lbl = QLabel("自动比对官方 SDK (v1_2) 与 MuJoCo 多姿态误差及 tool0↔grasp_center 偏置。")
        self.fk_result_lbl.setWordWrap(True)
        self.fk_result_lbl.setStyleSheet("color: #8b949e;")
        gfk.addWidget(self.fk_result_lbl, 1)
        lay.addWidget(gb_fk)

        # C. 腕部 D405 手眼标定与快速测桌
        gb_he = QGroupBox("C. 腕部 D405 眼在手上标定 & 快速深度测桌")
        ghe = QVBoxLayout(gb_he)

        self.fit_table_btn = QPushButton("📏 一键深度 RANSAC 拟合桌面高度 (table_z)")
        ghe.addWidget(self.fit_table_btn)

        bgrid = QGridLayout()
        pos_mm = T_link6_cam_cv[:3, 3] * 1000.0
        rpy0 = rot_to_rpy_deg(T_link6_cam_cv[:3, :3])
        self.he_sbs: List[QDoubleSpinBox] = []
        labels = ["X(mm)", "Y(mm)", "Z(mm)", "Roll°", "Pitch°", "Yaw°"]
        vals = [pos_mm[0], pos_mm[1], pos_mm[2], rpy0[0], rpy0[1], rpy0[2]]
        for idx, (lbl, val) in enumerate(zip(labels, vals)):
            r, c = idx // 3, (idx % 3) * 2
            bgrid.addWidget(QLabel(lbl), r, c)
            sb = QDoubleSpinBox()
            sb.setRange(-300.0, 300.0)
            sb.setDecimals(1)
            sb.setValue(float(val))
            bgrid.addWidget(sb, r, c + 1)
            self.he_sbs.append(sb)
        ghe.addLayout(bgrid)

        he_row = QHBoxLayout()
        self.he_apply_bracket_btn = QPushButton("保存支架初值外参")
        self.he_gen_png_btn = QPushButton("🖨 生成 A4 ChArUco 板")
        self.he_cap_btn = QPushButton("📷 采集样本 (0)")
        self.he_clear_btn = QPushButton("清空")
        self.he_solve_btn = QPushButton("🧮 解算并保存")
        self.he_solve_btn.setObjectName("successBtn")
        for b in (self.he_apply_bracket_btn, self.he_gen_png_btn, self.he_cap_btn, self.he_clear_btn, self.he_solve_btn):
            he_row.addWidget(b)
        ghe.addLayout(he_row)

        self.he_status_lbl = QLabel("支架初值可立即开用；需毫米级精度时打印 ChArUco 板采 6~10 组手腕姿态后解算。")
        self.he_status_lbl.setWordWrap(True)
        self.he_status_lbl.setStyleSheet("color: #8b949e;")
        ghe.addWidget(self.he_status_lbl)
        lay.addWidget(gb_he)
        lay.addStretch(1)
        return self._wrap_scroll(w)

    def _build_code_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        self.code_edit = QPlainTextEdit()
        self.code_edit.setReadOnly(True)
        self.code_edit.setStyleSheet("font-family: Consolas, monospace; font-size: 12px; color: #a5d6ff;")
        self.code_edit.setPlainText("# 实时等价原厂 alicia_m_sdk 调用示例将同步显示在此处")
        lay.addWidget(self.code_edit)
        return w

    def read_mit_gains(self) -> Tuple[List[float], List[float]]:
        kp7 = [sb.value() for sb in self.kp_sbs]
        kd7 = [sb.value() for sb in self.kd_sbs]
        return self.safety.sanitize_mit_gains(kp7, kd7)

    def write_mit_gains(self, kp7: Sequence[float], kd7: Sequence[float]) -> None:
        for i in range(7):
            self.kp_sbs[i].setValue(float(kp7[i]))
            self.kd_sbs[i].setValue(float(kd7[i]))

    def refresh_sysid_status(self, profile: object) -> None:
        if profile is not None and getattr(profile, "calibrated", False):
            m_g = float(getattr(profile, "payload_mass_kg", 0.0)) * 1000.0
            r2 = float(getattr(profile, "r2_overall", 0.0))
            pid = str(getattr(profile, "profile_id", "default"))
            fc = [round(float(x), 2) for x in getattr(profile, "coulomb_nm", [0.0] * 6)[:6]]
            self.sysid_status_lbl.setText(
                f"✓ 已激活档案 [{pid}] | R²={r2:.3f} | 末端负载={m_g:.0f}g | 静摩擦={fc} N·m"
            )
            self.sysid_status_lbl.setStyleSheet("color: #3fb950; font-size: 11px;")
        else:
            self.sysid_status_lbl.setText("动力学档案：尚未实机辨识（当前使用 URDF 重力前馈）")
            self.sysid_status_lbl.setStyleSheet("color: #8b949e; font-size: 11px;")
