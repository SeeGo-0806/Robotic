"""
telemetry_widget.py — PyQtGraph 实时 MIT 跟踪误差、关节力矩与电机线圈温度波形面板
"""

from __future__ import annotations

from collections import deque
import time
from typing import List, Optional, Sequence

import numpy as np
import pyqtgraph as pg
from PySide6.QtWidgets import QComboBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget


JOINT_COLORS = ["#ff7b72", "#ffa657", "#d29922", "#3fb950", "#58a6ff", "#bc8cff"]


class TelemetryPlotWidget(QWidget):
    """三通道实时遥测波形图（跟踪误差 / 关节力矩 / 电机温度），专用于 MIT 调参观测。"""

    def __init__(self, max_points: int = 240, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.max_points = int(max_points)
        self._idx = 0
        self._frozen_benchmark = False
        self._last_plot_ts = 0.0
        self._plot_interval_s = 0.125  # 8 Hz 上限重绘，彻底消除 20 Hz 拖窗卡顿
        self._t = deque(maxlen=self.max_points)
        self._err = [deque(maxlen=self.max_points) for _ in range(6)]
        self._tau = [deque(maxlen=self.max_points) for _ in range(6)]
        self._temp = [deque(maxlen=self.max_points) for _ in range(6)]
        self._target = [deque(maxlen=self.max_points) for _ in range(6)]
        self._actual = [deque(maxlen=self.max_points) for _ in range(6)]

        pg.setConfigOptions(antialias=False, background="#0d1117", foreground="#8b949e")

        lay = QVBoxLayout(self)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(4)

        top = QHBoxLayout()
        top.addWidget(QLabel("显示视角:"))
        self.view_cb = QComboBox()
        self.view_cb.addItems(["全部 6 轴跟踪误差 (deg)", "单轴目标 vs 实际: J1", "单轴目标 vs 实际: J2", "单轴目标 vs 实际: J3", "单轴目标 vs 实际: J4", "单轴目标 vs 实际: J5", "单轴目标 vs 实际: J6"])
        self.view_cb.currentIndexChanged.connect(self._refresh_plots)
        top.addWidget(self.view_cb)

        self.readout_lbl = QLabel("最大跟踪误差: 0.0° | 最大力矩: 0.0 N·m | 最高温度: -- °C")
        self.readout_lbl.setStyleSheet("color: #79c0ff;")
        top.addWidget(self.readout_lbl, 1)

        clr_btn = QPushButton("恢复实时/清空")
        clr_btn.clicked.connect(self.clear)
        top.addWidget(clr_btn)
        lay.addLayout(top)

        plots_row = QHBoxLayout()
        plots_row.setSpacing(6)

        self.p_err = pg.PlotWidget(title="跟踪误差 / 角度 (deg)")
        self.p_err.showGrid(x=True, y=True, alpha=0.25)
        self.p_tau = pg.PlotWidget(title="关节力矩 (N·m)")
        self.p_tau.showGrid(x=True, y=True, alpha=0.25)
        self.p_temp = pg.PlotWidget(title="线圈温度 (°C)")
        self.p_temp.showGrid(x=True, y=True, alpha=0.25)
        self.p_temp.addLine(y=65.0, pen=pg.mkPen("#f85149", style=pg.QtCore.Qt.DashLine))

        plots_row.addWidget(self.p_err, 2)
        plots_row.addWidget(self.p_tau, 1)
        plots_row.addWidget(self.p_temp, 1)
        lay.addLayout(plots_row, 1)

        self._err_curves = [self.p_err.plot(pen=pg.mkPen(JOINT_COLORS[i], width=1.6), name=f"J{i+1}") for i in range(6)]
        self._tgt_curve = self.p_err.plot(pen=pg.mkPen("#f0b429", width=1.8, style=pg.QtCore.Qt.DashLine))
        self._act_curve = self.p_err.plot(pen=pg.mkPen("#58a6ff", width=2.0))
        self._tau_curves = [self.p_tau.plot(pen=pg.mkPen(JOINT_COLORS[i], width=1.5)) for i in range(6)]
        self._temp_curves = [self.p_temp.plot(pen=pg.mkPen(JOINT_COLORS[i], width=1.5)) for i in range(6)]

    def clear(self) -> None:
        self._idx = 0
        self._frozen_benchmark = False
        self._last_plot_ts = 0.0
        self._plot_interval_s = 0.125  # 8 Hz 上限重绘，彻底消除 20 Hz 拖窗卡顿
        self._t = deque(maxlen=self.max_points)
        self._err = [deque(maxlen=self.max_points) for _ in range(6)]
        self._tau = [deque(maxlen=self.max_points) for _ in range(6)]
        self._temp = [deque(maxlen=self.max_points) for _ in range(6)]
        self._target = [deque(maxlen=self.max_points) for _ in range(6)]
        self._actual = [deque(maxlen=self.max_points) for _ in range(6)]
        self._refresh_plots()

    def load_benchmark_curves(
        self,
        timestamps: Sequence[float],
        q_target_deg: Sequence[Sequence[float]],
        q_actual_deg: Sequence[Sequence[float]],
        torques_nm: Sequence[Sequence[float]],
        summary_text: str = "",
    ) -> None:
        """定格展示 7.5s 平稳度验证完整曲线（支持下拉切换任意单轴查看目标虚线 vs 实测实线）。"""
        n = len(timestamps)
        if n == 0:
            return
        self._frozen_benchmark = True
        self._t = deque(timestamps, maxlen=n)
        qt = np.asarray(q_target_deg, dtype=np.float64)
        qa = np.asarray(q_actual_deg, dtype=np.float64)
        tau = np.asarray(torques_nm, dtype=np.float64)
        for i in range(6):
            self._target[i] = deque(qt[:, i].tolist(), maxlen=n)
            self._actual[i] = deque(qa[:, i].tolist(), maxlen=n)
            self._err[i] = deque((qt[:, i] - qa[:, i]).tolist(), maxlen=n)
            self._tau[i] = deque(tau[:, i].tolist(), maxlen=n)
            self._temp[i] = deque([0.0] * n, maxlen=n)
        if summary_text:
            self.readout_lbl.setText(f"[验证曲线定格] {summary_text}")
        self._refresh_plots()

    def push_sample(
        self,
        actual_deg: Sequence[float],
        target_deg: Sequence[float],
        torques_nm: Sequence[float],
        temps_c: Sequence[float],
    ) -> None:
        if self._frozen_benchmark:
            return
        self._idx += 1
        self._t.append(self._idx * 0.05)
        max_e = 0.0
        max_t = 0.0
        max_c = 0.0
        for i in range(6):
            a = float(actual_deg[i]) if i < len(actual_deg) else 0.0
            tg = float(target_deg[i]) if i < len(target_deg) else a
            e = tg - a
            tau = float(torques_nm[i]) if i < len(torques_nm) else 0.0
            tc = float(temps_c[i]) if i < len(temps_c) else 0.0
            self._actual[i].append(a)
            self._target[i].append(tg)
            self._err[i].append(e)
            self._tau[i].append(tau)
            self._temp[i].append(tc)
            max_e = max(max_e, abs(e))
            max_t = max(max_t, abs(tau))
            max_c = max(max_c, tc)

        temp_s = f"{max_c:.1f} °C" if max_c > 1.0 else "-- °C"
        self.readout_lbl.setText(f"最大跟踪误差: {max_e:.2f}° | 最大力矩: {max_t:.2f} N·m | 最高温度: {temp_s}")
        now = time.perf_counter()
        if self.isVisible() and (now - self._last_plot_ts) >= self._plot_interval_s:
            self._last_plot_ts = now
            self._refresh_plots()

    def _refresh_plots(self) -> None:
        x = np.asarray(self._t, dtype=np.float64)
        mode_idx = self.view_cb.currentIndex()
        if mode_idx == 0:
            self._tgt_curve.setData([], [])
            self._act_curve.setData([], [])
            for i in range(6):
                self._err_curves[i].setData(x, np.asarray(self._err[i], dtype=np.float64))
        else:
            j = mode_idx - 1
            for i in range(6):
                self._err_curves[i].setData([], [])
            self._tgt_curve.setData(x, np.asarray(self._target[j], dtype=np.float64))
            self._act_curve.setData(x, np.asarray(self._actual[j], dtype=np.float64))

        for i in range(6):
            self._tau_curves[i].setData(x, np.asarray(self._tau[i], dtype=np.float64))
            self._temp_curves[i].setData(x, np.asarray(self._temp[i], dtype=np.float64))
