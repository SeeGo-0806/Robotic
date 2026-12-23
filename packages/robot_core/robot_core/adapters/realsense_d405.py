"""
robot_core.adapters.realsense_d405 — Intel RealSense D405 相机适配器（实现标准 CameraAdapter 协议）

直接复用 `RealSenseD405Worker`（彩色对齐深度 + 真实内参畸变 coeffs + 热插拔容错），
向上输出硬件无关的标准 `CameraFrame`。
"""

from __future__ import annotations

import math
from typing import Any, Tuple

from robot_core.interfaces import AdapterRegistry, CameraAdapter
from robot_core.realsense_d405 import RealSenseD405Worker
from robot_core.types import CameraFrame, CameraIntrinsicsData


@AdapterRegistry.register_camera("realsense_d405")
class RealSenseD405Adapter(CameraAdapter):
    """Intel RealSense D405 标准相机适配器。"""

    def __init__(self, name: str = "wrist_d405", width: int = 640, height: int = 480,
                 fps: int = 30, serial_number: str = "", **_kw: Any) -> None:
        self._name = str(name)
        # One worker per adapter. Construction never imports or enumerates the SDK.
        self._worker = RealSenseD405Worker(width, height, fps, serial_number)

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        wait_s = float(kwargs.get("wait_first_frame_s", 2.0))
        if not math.isfinite(wait_s) or wait_s <= 0:
            return False, "D405 wait_first_frame_s 必须为有限正数"
        self._worker.start()
        if self._worker.wait_first_frame(wait_s):
            return True, f"RealSense D405 ({self._name}) 出流正常"
        reason = self._worker.status_message
        self._worker.stop()
        return False, f"D405 首帧不可用: {reason}"

    def disconnect(self) -> None:
        self._worker.stop()

    @property
    def is_connected(self) -> bool:
        return self._worker.is_connected

    def get_frame(self) -> CameraFrame:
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
            received_at_s=pkt.received_at_s,
            received_clock_domain="host.perf_counter" if pkt.received_at_s is not None else "unknown",
            serial_number=str(getattr(pkt, "serial_number", "") or ""),
            status_msg=f"D405 在线 ({pkt.fps:.0f} FPS)",
        )
