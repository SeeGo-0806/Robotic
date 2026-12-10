"""
realsense_d405.py — Intel RealSense D405 独立线程取流引擎（RGB + 对齐深度 + 3D 反投影）

核心特性：
    1. 独立后台线程取流（与 Qt UI、串口控臂完全解耦，绝不阻塞电机心跳）。
    2. 强制将深度帧对齐到彩色帧 (rs.align(rs.stream.color))，保证 RGB 与 Depth 像素 1:1 严格重合。
    3. 自动读取出厂内参 (fx, fy, cx, cy)，提供单像素与矩形 ROI 的 3D 相机坐标反投影。
    4. 设备被 RealSense Viewer 占用或热插拔掉线时优雅报错与支持一键重连，不崩溃主界面。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    coeffs: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)

    def to_matrix(self) -> np.ndarray:
        return np.array(
            [
                [self.fx, 0.0, self.cx],
                [0.0, self.fy, self.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def to_plugin_dict(self) -> dict:
        return {
            "width": int(self.width),
            "height": int(self.height),
            "fx": float(self.fx),
            "fy": float(self.fy),
            "cx": float(self.cx),
            "cy": float(self.cy),
            "coeffs": [float(c) for c in self.coeffs],
        }


@dataclass
class D405FramePacket:
    rgb: np.ndarray                 # (H, W, 3) uint8 RGB
    depth_m: np.ndarray             # (H, W) float32 meters
    depth_vis: np.ndarray           # (H, W, 3) uint8 RGB colormap
    intrinsics: CameraIntrinsics
    timestamp: float
    fps: float
    serial_number: str = ""
    center_depth_mm: float = 0.0


def colorize_depth_m(
    depth_m: np.ndarray,
    min_mm: float = 70.0,
    max_mm: float = 650.0,
) -> np.ndarray:
    """将 D405 深度图（米）转为高对比度伪彩 RGB 图（无效深度像素置深灰）。"""
    d_mm = depth_m * 1000.0
    valid = np.isfinite(d_mm) & (d_mm > 20.0) & (d_mm < 2500.0)
    norm = np.clip((d_mm - min_mm) / max(1.0, max_mm - min_mm), 0.0, 1.0)
    u8 = (norm * 255.0).astype(np.uint8)
    bgr = cv2.applyColorMap(u8, cv2.COLORMAP_TURBO)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    rgb[~valid] = (18, 22, 28)
    return rgb


def unproject_pixel_to_cam_cv(
    u: float,
    v: float,
    depth_m: np.ndarray,
    intr: CameraIntrinsics,
    patch_radius: int = 2,
    min_depth_m: float = 0.05,
    max_depth_m: float = 2.0,
) -> Optional[np.ndarray]:
    """
    将像素 (u, v) 反投影到 OpenCV 相机光学坐标系 (+X 右, +Y 下, +Z 前)，单位：米。
    采用局部中值滤波消除单点深度噪点或空洞。
    """
    h, w = depth_m.shape
    ui = int(np.clip(round(u), 0, w - 1))
    vi = int(np.clip(round(v), 0, h - 1))
    r = max(0, int(patch_radius))
    patch = depth_m[max(0, vi - r) : min(h, vi + r + 1), max(0, ui - r) : min(w, ui + r + 1)]
    valid = patch[np.isfinite(patch) & (patch >= min_depth_m) & (patch <= max_depth_m)]
    if valid.size == 0:
        return None
    z = float(np.median(valid))
    x = (float(u) - intr.cx) * z / intr.fx
    y = (float(v) - intr.cy) * z / intr.fy
    return np.array([x, y, z], dtype=np.float64)


def unproject_roi_to_points_cam_cv(
    u0: float,
    v0: float,
    u1: float,
    v1: float,
    depth_m: np.ndarray,
    intr: CameraIntrinsics,
    stride: int = 2,
    min_depth_m: float = 0.06,
    max_depth_m: float = 1.6,
) -> np.ndarray:
    """
    将像素矩形 ROI [u0..u1, v0..v1] 内的有效深度点批量反投影到 OpenCV 相机坐标系，返回 (N, 3) float64。
    """
    h, w = depth_m.shape
    x_lo = int(np.clip(min(u0, u1), 0, w - 1))
    x_hi = int(np.clip(max(u0, u1), 0, w - 1))
    y_lo = int(np.clip(min(v0, v1), 0, h - 1))
    y_hi = int(np.clip(max(v0, v1), 0, h - 1))
    if x_hi <= x_lo + 1 or y_hi <= y_lo + 1:
        return np.empty((0, 3), dtype=np.float64)

    step = max(1, int(stride))
    sub = depth_m[y_lo : y_hi + 1 : step, x_lo : x_hi + 1 : step]
    vs, us = np.mgrid[y_lo : y_hi + 1 : step, x_lo : x_hi + 1 : step]
    mask = np.isfinite(sub) & (sub >= min_depth_m) & (sub <= max_depth_m)
    if not np.any(mask):
        return np.empty((0, 3), dtype=np.float64)

    z = sub[mask].astype(np.float64)
    x = (us[mask].astype(np.float64) - intr.cx) * z / intr.fx
    y = (vs[mask].astype(np.float64) - intr.cy) * z / intr.fy
    return np.column_stack([x, y, z])


class RealSenseD405Worker:
    """Intel RealSense D405 真机后台取流器（线程安全，支持自动诊断与重启）。"""

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        serial_number: str = "",
    ) -> None:
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.target_serial = str(serial_number).strip()

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._latest: Optional[D405FramePacket] = None
        self._connected = False
        self._serial = ""
        self._status_msg = "D405 未启动"

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def status_message(self) -> str:
        with self._lock:
            return self._status_msg

    @property
    def serial_number(self) -> str:
        with self._lock:
            return self._serial

    def get_latest(self) -> Optional[D405FramePacket]:
        with self._lock:
            return self._latest

    @staticmethod
    def list_devices() -> list[dict]:
        """枚举当前在线的 RealSense 设备（不占用数据流）。"""
        try:
            import pyrealsense2 as rs
        except Exception:
            return []
        out = []
        try:
            ctx = rs.context()
            for dev in ctx.query_devices():
                name = dev.get_info(rs.camera_info.name) if dev.supports(rs.camera_info.name) else "RealSense"
                sn = dev.get_info(rs.camera_info.serial_number) if dev.supports(rs.camera_info.serial_number) else ""
                fw = dev.get_info(rs.camera_info.firmware_version) if dev.supports(rs.camera_info.firmware_version) else ""
                out.append({"name": name, "serial": sn, "firmware": fw})
        except Exception:
            pass
        return out

    def start(self, serial_number: Optional[str] = None) -> None:
        self.stop()
        if serial_number is not None:
            self.target_serial = str(serial_number).strip()
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, name="RealSenseD405Worker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        with self._lock:
            self._connected = False
            self._status_msg = "D405 已停止"

    def _set_status(self, connected: bool, msg: str, serial: str = "") -> None:
        with self._lock:
            self._connected = connected
            self._status_msg = msg
            if serial:
                self._serial = serial

    def _run_loop(self) -> None:
        try:
            import pyrealsense2 as rs
        except Exception as exc:
            self._set_status(False, f"缺少 pyrealsense2: {exc}")
            return

        pipeline = None
        try:
            devs = self.list_devices()
            if not devs:
                self._set_status(False, "未检测到 RealSense D405（请检查 USB 线或关闭 RealSense Viewer）")
                return

            pipeline = rs.pipeline()
            cfg = rs.config()
            if self.target_serial:
                cfg.enable_device(self.target_serial)

            # D405 支持 640x480@30 或 480x270@30；若首选分辨率失败则自动降级
            profile = None
            last_err = None
            for w, h, f in [(self.width, self.height, self.fps), (640, 480, 15), (424, 240, 30)]:
                try:
                    cfg_try = rs.config()
                    if self.target_serial:
                        cfg_try.enable_device(self.target_serial)
                    cfg_try.enable_stream(rs.stream.depth, w, h, rs.format.z16, f)
                    cfg_try.enable_stream(rs.stream.color, w, h, rs.format.rgb8, f)
                    profile = pipeline.start(cfg_try)
                    break
                except Exception as exc:
                    last_err = exc
                    try:
                        pipeline.stop()
                    except Exception:
                        pass
                    pipeline = rs.pipeline()

            if profile is None:
                msg = str(last_err or "未知错误")
                if "busy" in msg.lower() or "resource" in msg.lower():
                    self._set_status(False, "D405 被占用：请先关闭桌面 RealSense.Viewer.exe 后重试")
                else:
                    self._set_status(False, f"D405 启动失败: {msg}")
                return

            dev = profile.get_device()
            sn = dev.get_info(rs.camera_info.serial_number) if dev.supports(rs.camera_info.serial_number) else ""
            depth_sensor = dev.first_depth_sensor()
            depth_scale = float(depth_sensor.get_depth_scale())

            color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            intr_rs = color_stream.get_intrinsics()
            intr = CameraIntrinsics(
                width=int(intr_rs.width),
                height=int(intr_rs.height),
                fx=float(intr_rs.fx),
                fy=float(intr_rs.fy),
                cx=float(intr_rs.ppx),
                cy=float(intr_rs.ppy),
                coeffs=tuple(float(c) for c in getattr(intr_rs, "coeffs", (0.0, 0.0, 0.0, 0.0, 0.0))),
            )

            align = rs.align(rs.stream.color)
            spatial = rs.spatial_filter()
            spatial.set_option(rs.option.filter_magnitude, 2)
            spatial.set_option(rs.option.filter_smooth_alpha, 0.5)
            spatial.set_option(rs.option.filter_smooth_delta, 20)
            hole_fill = rs.hole_filling_filter(1)

            self._set_status(True, f"D405 在线 ({intr.width}×{intr.height}, SN:{sn})", serial=sn)

            fps_acc = 0.0
            t_prev = time.perf_counter()
            timeout_streak = 0

            while not self._stop_evt.is_set():
                try:
                    frames = pipeline.wait_for_frames(timeout_ms=1000)
                except Exception as exc:
                    timeout_streak += 1
                    if timeout_streak >= 3:
                        self._set_status(False, f"D405 取流超时/断开: {exc}")
                        break
                    continue

                timeout_streak = 0
                aligned = align.process(frames)
                depth_f = aligned.get_depth_frame()
                color_f = aligned.get_color_frame()
                if not depth_f or not color_f:
                    continue

                depth_f = spatial.process(depth_f)
                depth_f = hole_fill.process(depth_f)

                rgb = np.asanyarray(color_f.get_data()).copy()
                depth_raw = np.asanyarray(depth_f.get_data())
                depth_m = (depth_raw.astype(np.float32) * depth_scale)
                depth_vis = colorize_depth_m(depth_m)

                cy_i, cx_i = depth_m.shape[0] // 2, depth_m.shape[1] // 2
                c_patch = depth_m[max(0, cy_i - 3) : cy_i + 4, max(0, cx_i - 3) : cx_i + 4]
                c_valid = c_patch[(c_patch > 0.04) & (c_patch < 2.0)]
                center_mm = float(np.median(c_valid) * 1000.0) if c_valid.size > 0 else 0.0

                now = time.perf_counter()
                dt = max(1e-4, now - t_prev)
                t_prev = now
                inst_fps = 1.0 / dt
                fps_acc = inst_fps if fps_acc <= 0.1 else (0.85 * fps_acc + 0.15 * inst_fps)

                pkt = D405FramePacket(
                    rgb=rgb,
                    depth_m=depth_m,
                    depth_vis=depth_vis,
                    intrinsics=intr,
                    timestamp=now,
                    fps=fps_acc,
                    serial_number=sn,
                    center_depth_mm=center_mm,
                )
                with self._lock:
                    self._latest = pkt
                    self._connected = True
                    self._status_msg = f"D405 在线 ({intr.width}×{intr.height} @ {fps_acc:.1f} FPS, SN:{sn})"
        except Exception as exc:
            self._set_status(False, f"D405 运行异常: {exc}")
        finally:
            if pipeline is not None:
                try:
                    pipeline.stop()
                except Exception:
                    pass
            with self._lock:
                self._connected = False
