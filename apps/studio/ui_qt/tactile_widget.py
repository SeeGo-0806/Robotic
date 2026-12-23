"""
tactile_widget.py — 零卡顿 QPainter/QImage 双指 1:1 Link7/Link8 压触热力图 + 真机热插拔控制台
"""

from __future__ import annotations

from typing import Dict, List, Optional, Tuple
import time

import cv2
import numpy as np
from PySide6.QtCore import QPointF, QRect, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import (
    QComboBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from studio.tactile.finger_tactile import AliciaMFingerTactileMapper, FingerTactileFrame


class _SingleFingerCanvas(QWidget):
    """单指 0.5mm 热力图 + 真实 STL 外轮廓 + 60 点传感器叠加 + CoP 十字标。"""

    def __init__(self, side_title: str, mapper: AliciaMFingerTactileMapper, side: str, parent=None) -> None:
        super().__init__(parent)
        self.side_title = side_title
        self.mapper = mapper
        self.side = side
        self._frame: Optional[FingerTactileFrame] = None
        self._qimg: Optional[QImage] = None
        self.show_taxels = True
        self.setMinimumSize(180, 115)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def clear_reading(self) -> None:
        if self._frame is not None or self._qimg is not None:
            self._frame = None
            self._qimg = None
            self.update()

    def update_frame(self, frame: FingerTactileFrame) -> None:
        self._frame = frame
        pmap = frame.pressure_map  # (ny, nx), NaN outside contour
        vmax = max(120.0, float(frame.peak_pressure) * 1.15)
        valid = np.isfinite(pmap)
        norm = np.clip(np.nan_to_num(pmap, nan=0.0) / vmax, 0.0, 1.0)
        u8 = (norm * 255.0).astype(np.uint8)
        bgr = cv2.applyColorMap(u8, cv2.COLORMAP_TURBO)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        rgb[~valid] = (13, 17, 23)
        # 垂直翻转使 Y 轴朝上（匹配 origin="lower"）
        rgb = np.ascontiguousarray(rgb[::-1, :, :])
        h, w, _ = rgb.shape
        self._qimg = QImage(rgb.data, w, h, w * 3, QImage.Format_RGB888).copy()
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor("#0d1117"))

        hdr_h = 20
        p.setPen(QColor("#79c0ff"))
        p.setFont(QFont("Microsoft YaHei UI", 8, QFont.Bold))
        if self._frame is not None:
            cop_s = f"CoP({self._frame.cop_mm[0]:.1f},{self._frame.cop_mm[1]:.1f})" if self._frame.cop_mm else "无接触"
            hdr = f"{self.side_title}: {self._frame.total_force_mn:.0f} mN | 峰 {self._frame.peak_pressure:.1f} | {cop_s}"
        else:
            hdr = f"{self.side_title} · 无有效读数"
        p.drawText(6, 14, hdr)

        box = QRect(6, hdr_h + 2, max(10, self.width() - 12), max(10, self.height() - hdr_h - 6))
        # 保持 60mm x 45mm 真实宽高比 (4:3)
        scale = min(box.width() / 60.0, box.height() / 45.0)
        tw = max(10, int(60.0 * scale))
        th = max(10, int(45.0 * scale))
        ox = box.x() + (box.width() - tw) // 2
        oy = box.y() + (box.height() - th) // 2
        draw_r = QRect(ox, oy, tw, th)

        if self._qimg is not None:
            p.drawImage(draw_r, self._qimg)

        def _mm_to_px(u_mm: float, v_mm: float) -> QPointF:
            x = draw_r.x() + (u_mm / 60.0) * draw_r.width()
            y = draw_r.y() + ((22.5 - v_mm) / 45.0) * draw_r.height()
            return QPointF(x, y)

        # 绘制真实 STL 外轮廓
        contour = self.mapper.contours[self.side]
        poly = QPolygonF([_mm_to_px(float(pt[0]), float(pt[1])) for pt in contour])
        p.setPen(QPen(QColor("#e6edf3"), 1.5))
        p.drawPolyline(poly)

        # 绘制 60 点传感器采样阵
        if self.show_taxels:
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(255, 255, 255, 110))
            for pt in self.mapper.taxels[self.side]:
                c = _mm_to_px(float(pt[0]), float(pt[1]))
                p.drawEllipse(c, 1.5, 1.5)

        # 绘制压力中心 CoP 十字
        if self._frame is not None and self._frame.cop_mm is not None:
            c = _mm_to_px(self._frame.cop_mm[0], self._frame.cop_mm[1])
            p.setPen(QPen(QColor("#00ffff"), 2.0))
            p.drawLine(QPointF(c.x() - 6, c.y()), QPointF(c.x() + 6, c.y()))
            p.drawLine(QPointF(c.x(), c.y() - 6), QPointF(c.x(), c.y() + 6))

        p.end()


class TactileHeatmapWidget(QWidget):
    """双指压触热力图面板（支持仿真/真机无缝切换 + 独立串口热插拔与动态归零）。"""

    connect_requested = Signal(str, int, str, int)   # left_port, left_slave, right_port, right_slave
    disconnect_requested = Signal()
    scan_requested = Signal()
    zero_requested = Signal()

    def __init__(self, mapper: AliciaMFingerTactileMapper, parent=None) -> None:
        super().__init__(parent)
        self.mapper = mapper

        lay = QVBoxLayout(self)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(4)

        # 顶部真机压触热插拔控制栏
        ctrl = QHBoxLayout()
        ctrl.setSpacing(4)
        ctrl.addWidget(QLabel("左指串口:"))
        self.left_port_cb = QComboBox()
        self.left_port_cb.setEditable(True)
        self.left_port_cb.setMinimumWidth(78)
        ctrl.addWidget(self.left_port_cb)

        self.left_slave_sb = QSpinBox()
        self.left_slave_sb.setRange(1, 32)
        self.left_slave_sb.setValue(1)
        self.left_slave_sb.setPrefix("#")
        self.left_slave_sb.setFixedWidth(48)
        ctrl.addWidget(self.left_slave_sb)

        ctrl.addWidget(QLabel("右指:"))
        self.right_port_cb = QComboBox()
        self.right_port_cb.setEditable(True)
        self.right_port_cb.setMinimumWidth(78)
        ctrl.addWidget(self.right_port_cb)

        self.right_slave_sb = QSpinBox()
        self.right_slave_sb.setRange(1, 32)
        self.right_slave_sb.setValue(2)
        self.right_slave_sb.setPrefix("#")
        self.right_slave_sb.setFixedWidth(48)
        ctrl.addWidget(self.right_slave_sb)

        self.scan_btn = QPushButton("扫描")
        self.scan_btn.clicked.connect(self.scan_requested.emit)
        ctrl.addWidget(self.scan_btn)

        self.conn_btn = QPushButton("连接压触")
        self.conn_btn.setObjectName("primaryBtn")
        self.conn_btn.clicked.connect(self._on_conn_click)
        ctrl.addWidget(self.conn_btn)

        self.zero_btn = QPushButton("归零")
        self.zero_btn.clicked.connect(self.zero_requested.emit)
        ctrl.addWidget(self.zero_btn)

        self.status_lbl = QLabel("仿真压触模式")
        self.status_lbl.setStyleSheet("color: #8b949e;")
        ctrl.addWidget(self.status_lbl, 1)
        lay.addLayout(ctrl)

        # 双指热力图
        row = QHBoxLayout()
        row.setSpacing(6)
        self.left_canvas = _SingleFingerCanvas("左指 Link7", mapper, "left")
        self.right_canvas = _SingleFingerCanvas("右指 Link8", mapper, "right")
        row.addWidget(self.left_canvas, 1)
        row.addWidget(self.right_canvas, 1)
        lay.addLayout(row, 1)

        self._connected = False
        self._last_contacts_empty = False
        self._last_draw_ts = 0.0
        self._real_validity = None
        self.update_from_contacts([], [])

    def set_available_ports(self, ports: List[str]) -> None:
        cur_l = self.left_port_cb.currentText()
        cur_r = self.right_port_cb.currentText()
        self.left_port_cb.clear()
        self.right_port_cb.clear()
        self.left_port_cb.addItem("")
        self.right_port_cb.addItem("")
        for p in ports:
            self.left_port_cb.addItem(p)
            self.right_port_cb.addItem(p)
        if cur_l:
            self.left_port_cb.setCurrentText(cur_l)
        if cur_r:
            self.right_port_cb.setCurrentText(cur_r)

    def set_connection_state(self, connected: bool, msg: str) -> None:
        self._connected = connected
        self.conn_btn.setText("断开压触" if connected else "连接压触")
        self.status_lbl.setText(msg)
        self.status_lbl.setStyleSheet("color: #3fb950;" if connected else "color: #d29922;")

    def _on_conn_click(self) -> None:
        if self._connected:
            self.disconnect_requested.emit()
        else:
            self.connect_requested.emit(
                self.left_port_cb.currentText().strip(),
                int(self.left_slave_sb.value()),
                self.right_port_cb.currentText().strip(),
                int(self.right_slave_sb.value()),
            )

    def update_from_contacts(
        self,
        left_contacts: List[Tuple[float, float, float]],
        right_contacts: List[Tuple[float, float, float]],
    ) -> None:
        if self._real_validity is not None:
            self._last_draw_ts = 0.0
            self._last_contacts_empty = False
            self._real_validity = None
        is_empty = (len(left_contacts) == 0) and (len(right_contacts) == 0)
        # 空接触态脏检测：连续无接触直接跳过高斯热力图计算与 QImage 拷贝，待机 0% CPU！
        if is_empty and self._last_contacts_empty:
            return
        now = time.perf_counter()
        if not is_empty and (now - self._last_draw_ts) < 0.095:
            return
        self._last_contacts_empty = is_empty
        self._last_draw_ts = now
        frames = self.mapper.render_from_contacts(left_contacts, right_contacts)
        self.left_canvas.update_frame(frames["left"])
        self.right_canvas.update_frame(frames["right"])

    def update_from_real_60pt(self, left_60: Optional[np.ndarray], right_60: Optional[np.ndarray]) -> None:
        validity = (left_60 is not None, right_60 is not None)
        if validity != self._real_validity:
            self._last_draw_ts = 0.0
            self._real_validity = validity
        if left_60 is None:
            self.left_canvas.clear_reading()
        if right_60 is None:
            self.right_canvas.clear_reading()
        if left_60 is None and right_60 is None:
            return
        now = time.perf_counter()
        if (now - self._last_draw_ts) < 0.095:
            return
        self._last_draw_ts = now
        self._last_contacts_empty = False
        if left_60 is not None:
            self.left_canvas.update_frame(self.mapper.from_real_60pt_values("left", left_60))
        if right_60 is not None:
            self.right_canvas.update_frame(self.mapper.from_real_60pt_values("right", right_60))
