"""
camera_widget.py — 高帧率交互式视觉画布（支持 Click-to-Pick 3D 点选、拖拽框选多工作区 ROI、ArUco/工作区叠加层）
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from PySide6.QtCore import QPoint, QPointF, QRect, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QMouseEvent, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QSizePolicy, QWidget


class InteractiveCameraCanvas(QWidget):
    """
    支持以下交互的高帧率视觉画布：
      - 左键单击：发射 pixel_clicked(u, v)（用于 Click-to-Pick 3D 反投影）
      - 左键双击：发射 pixel_double_clicked(u, v)（用于直接规划到达）
      - 框选模式左键拖拽（或任意时刻右键拖拽）：发射 roi_selected(u0, v0, u1, v1)（用于新建 3D 工作区）
    """

    pixel_clicked = Signal(float, float)
    pixel_double_clicked = Signal(float, float)
    roi_selected = Signal(float, float, float, float)

    def __init__(self, title: str = "Camera", parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.title = title
        self._qimg: Optional[QImage] = None
        self._img_w = 0
        self._img_h = 0
        self._draw_rect = QRect(0, 0, 1, 1)

        self._roi_mode = False
        self._dragging = False
        self._drag_start_w: Optional[QPoint] = None
        self._drag_curr_w: Optional[QPoint] = None

        self._picked_uv: Optional[Tuple[float, float, str]] = None
        self._ws_polygon_uv: Optional[Tuple[np.ndarray, str]] = None
        self._aruco_overlays: List[Dict[str, Any]] = []
        self._placeholder_text = "等待图像流..."

        self.setMinimumSize(260, 195)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(True)

    def set_roi_mode(self, enabled: bool) -> None:
        self._roi_mode = bool(enabled)
        self.setCursor(Qt.CrossCursor if enabled else Qt.ArrowCursor)
        self.update()

    def set_placeholder(self, text: str) -> None:
        self._placeholder_text = text
        self._qimg = None
        self.update()

    def set_frame(
        self,
        rgb: np.ndarray,
        title: Optional[str] = None,
        picked_uv: Optional[Tuple[float, float, str]] = None,
        ws_polygon_uv: Optional[Tuple[np.ndarray, str]] = None,
        aruco_overlays: Optional[List[Dict[str, Any]]] = None,
    ) -> None:
        if title is not None:
            self.title = title
        arr = np.ascontiguousarray(rgb, dtype=np.uint8)
        h, w, ch = arr.shape
        if ch == 3:
            qimg = QImage(arr.data, w, h, w * 3, QImage.Format_RGB888).copy()
        else:
            qimg = QImage(arr.data, w, h, w * 4, QImage.Format_RGBA8888).copy()
        self._qimg = qimg
        self._img_w = w
        self._img_h = h
        if picked_uv is not None:
            self._picked_uv = picked_uv
        if ws_polygon_uv is not None:
            self._ws_polygon_uv = ws_polygon_uv
        if aruco_overlays is not None:
            self._aruco_overlays = aruco_overlays
        self.update()

    def clear_overlays(self) -> None:
        self._picked_uv = None
        self._ws_polygon_uv = None
        self._aruco_overlays = []
        self.update()

    def _widget_to_img(self, pt: QPoint) -> Optional[Tuple[float, float]]:
        if self._img_w <= 0 or self._img_h <= 0:
            return None
        r = self._draw_rect
        if r.width() <= 1 or r.height() <= 1:
            return None
        if not r.contains(pt):
            return None
        u = (pt.x() - r.x()) * (self._img_w / float(r.width()))
        v = (pt.y() - r.y()) * (self._img_h / float(r.height()))
        return (float(np.clip(u, 0, self._img_w - 1)), float(np.clip(v, 0, self._img_h - 1)))

    def _img_to_widget(self, u: float, v: float) -> QPointF:
        r = self._draw_rect
        x = r.x() + (u / max(1.0, float(self._img_w))) * r.width()
        y = r.y() + (v / max(1.0, float(self._img_h))) * r.height()
        return QPointF(x, y)

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if self._qimg is None:
            return
        pos = event.position().toPoint()
        if event.button() == Qt.RightButton or (event.button() == Qt.LeftButton and self._roi_mode):
            if self._draw_rect.contains(pos):
                self._dragging = True
                self._drag_start_w = pos
                self._drag_curr_w = pos
                self.update()
        elif event.button() == Qt.LeftButton:
            uv = self._widget_to_img(pos)
            if uv is not None:
                self.pixel_clicked.emit(uv[0], uv[1])

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self._dragging:
            pos = event.position().toPoint()
            x = max(self._draw_rect.left(), min(pos.x(), self._draw_rect.right()))
            y = max(self._draw_rect.top(), min(pos.y(), self._draw_rect.bottom()))
            self._drag_curr_w = QPoint(x, y)
            self.update()

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        if self._dragging and self._drag_start_w is not None and self._drag_curr_w is not None:
            p0 = self._widget_to_img(self._drag_start_w)
            p1 = self._widget_to_img(self._drag_curr_w)
            self._dragging = False
            self._drag_start_w = None
            self._drag_curr_w = None
            self.update()
            if p0 is not None and p1 is not None and abs(p1[0] - p0[0]) >= 12 and abs(p1[1] - p0[1]) >= 12:
                self.roi_selected.emit(p0[0], p0[1], p1[0], p1[1])

    def mouseDoubleClickEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.LeftButton and not self._roi_mode and self._qimg is not None:
            uv = self._widget_to_img(event.position().toPoint())
            if uv is not None:
                self.pixel_double_clicked.emit(uv[0], uv[1])

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.fillRect(self.rect(), QColor("#0b0f14"))

        # 顶部标题条
        hdr_h = 22
        p.fillRect(0, 0, self.width(), hdr_h, QColor("#161b22"))
        p.setPen(QColor("#79c0ff") if not self._roi_mode else QColor("#f0b429"))
        f = QFont("Microsoft YaHei UI", 9, QFont.Bold)
        p.setFont(f)
        suffix = "  [拖拽框选工作区模式]" if self._roi_mode else ""
        p.drawText(8, 15, self.title + suffix)

        body = QRect(2, hdr_h + 2, max(1, self.width() - 4), max(1, self.height() - hdr_h - 4))
        if self._qimg is None:
            p.setPen(QColor("#8b949e"))
            p.drawText(body, Qt.AlignCenter, self._placeholder_text)
            p.end()
            return

        # 保持宽高比居中绘制
        scale = min(body.width() / float(self._img_w), body.height() / float(self._img_h))
        tw = max(1, int(self._img_w * scale))
        th = max(1, int(self._img_h * scale))
        ox = body.x() + (body.width() - tw) // 2
        oy = body.y() + (body.height() - th) // 2
        self._draw_rect = QRect(ox, oy, tw, th)
        p.drawImage(self._draw_rect, self._qimg)

        # 绘制当前激活工作区 3D 投影高亮多边形
        if self._ws_polygon_uv is not None:
            poly_uv, ws_lbl = self._ws_polygon_uv
            if len(poly_uv) == 4:
                poly = QPolygonF([self._img_to_widget(float(pt[0]), float(pt[1])) for pt in poly_uv])
                p.setPen(QPen(QColor("#f0b429"), 2, Qt.DashLine))
                p.setBrush(QColor(240, 180, 41, 28))
                p.drawPolygon(poly)
                p.setBrush(Qt.NoBrush)
                p.setPen(QColor("#f0b429"))
                p.drawText(poly[0] + QPointF(4, -6), f"工作区: {ws_lbl}")

        # 绘制检测到的 ArUco 标牌
        for ov in self._aruco_overlays:
            pts = ov.get("corners", [])
            if len(pts) == 4:
                poly = QPolygonF([self._img_to_widget(float(pt[0]), float(pt[1])) for pt in pts])
                p.setPen(QPen(QColor("#3fb950"), 2))
                p.drawPolygon(poly)
                p.setPen(QColor("#3fb950"))
                p.drawText(poly[0] + QPointF(0, -4), f"ArUco #{ov.get('id')}")

        # 绘制点选十字准星
        if self._picked_uv is not None:
            pu, pv, tag = self._picked_uv
            cpt = self._img_to_widget(pu, pv)
            p.setPen(QPen(QColor("#00ffff"), 2))
            p.drawLine(QPointF(cpt.x() - 9, cpt.y()), QPointF(cpt.x() + 9, cpt.y()))
            p.drawLine(QPointF(cpt.x(), cpt.y() - 9), QPointF(cpt.x(), cpt.y() + 9))
            p.drawEllipse(cpt, 4.5, 4.5)
            p.fillRect(QRectF(cpt.x() + 8, cpt.y() - 18, 165, 16), QColor(13, 17, 23, 210))
            p.setPen(QColor("#00ffff"))
            p.drawText(QPointF(cpt.x() + 11, cpt.y() - 6), tag)

        # 绘制正在拖拽的 ROI 框
        if self._dragging and self._drag_start_w is not None and self._drag_curr_w is not None:
            sel = QRect(self._drag_start_w, self._drag_curr_w).normalized()
            p.setPen(QPen(QColor("#f0b429"), 2, Qt.SolidLine))
            p.setBrush(QColor(240, 180, 41, 45))
            p.drawRect(sel)

        p.end()
