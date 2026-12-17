"""
robot_core.adapters.realsense_d405 — Intel RealSense D405 相机适配器（实现标准 CameraAdapter 协议）

直接复用 `RealSenseD405Worker`（彩色对齐深度 + 真实内参畸变 coeffs + 热插拔容错），
向上输出硬件无关的标准 `CameraFrame`。
"""

from __future__ import annotations

import time
from typing import Any, Tuple

from robot_core.interfaces import AdapterRegistry, CameraAdapter
from robot_core.types import CameraFrame, CameraIntrinsicsData


@AdapterRegistry.register_camera("realsense_d405")
class RealSenseD405Adapter(CameraAdapter):
    """Intel RealSense D405 标准相机适配器。"""

    def __init__(self, name: str = "wrist_d405", width: int = 640, height: int = 480, fps: int = 30, **_kw: Any) -> None:
        self._name = str(name)
        self._w = int(width)
        self._h = int(height)
        self._fps = int(fps)
        self._worker: Any = None

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        from studio.drivers.realsense_d405 import RealSenseD405Worker

        if self._worker is None:
            self._worker = RealSenseD405Worker(width=self._w, height=self._h, fps=self._fps)
        self._worker.start()
        wait_s = float(kwargs.get("wait_first_frame_s", 2.0))
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < wait_s:
            if self._worker.get_latest() is not None:
                return True, f"RealSense D405 ({self._name}) 出流正常"
            time.sleep(0.05)
        return False, str(self._worker.status_message)

    def disconnect(self) -> None:
        if self._worker is not None:
            try:
                self._worker.stop()
            except Exception:
                pass

    @property
    def is_connected(self) -> bool:
        return bool(self._worker is not None and self._worker.get_latest() is not None)

    def get_frame(self) -> CameraFrame:
        if self._worker is None:
            return CameraFrame(name=self._name)
        pkt = self._worker.get_latest()
        if pkt is None:
            return CameraFrame(name=self._name, connected=False, status_msg=str(self._worker.status_message))
        intr = pkt.intrinsics
        return CameraFrame(
            name=self._name,
            connected=True,
            rgb=pkt.rgb,
            depth_m=pkt.depth_m,
            intrinsics=CameraIntrinsicsData(
                width=int(intr.width),
                height=int(intr.height),
                fx=float(intr.fx),
                fy=float(intr.fy),
                cx=float(intr.cx),
                cy=float(intr.cy),
                coeffs=list(getattr(intr, "coeffs", [0.0] * 5)),
            ),
            fps=float(pkt.fps),
            timestamp=float(pkt.timestamp),
            status_msg=f"D405 在线 ({pkt.fps:.0f} FPS)",
        )
