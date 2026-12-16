"""
cameras/mock_adapter.py — 离线自测与 CI 仿真用虚拟相机适配器

支持无硬件状态下验证：
    - BaseCameraAdapter 接口契约与上下文管理
    - 取流体检统计（FPS、丢帧、深度有效率）
    - 深度/单目双模式无缝切换
"""

from __future__ import annotations

import time
from typing import List, Optional

import numpy as np

from cameras.base import BaseCameraAdapter, CameraFrame, CameraIntrinsics, DeviceInfo


class MockCameraAdapter(BaseCameraAdapter):
    """可控合成 RGB / Depth 的虚拟相机适配器（默认不出现在真机 discover_all 中）。"""

    ADAPTER_TYPE = "mock"
    SUPPORTS_DEPTH = True

    def __init__(
        self,
        device_id: str = "mock-0",
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        has_depth: bool = True,
        nominal_depth_m: float = 0.28,
        intrinsics: Optional[CameraIntrinsics] = None,
    ) -> None:
        super().__init__(device_id=device_id or "mock-0", width=width, height=height, fps=fps)
        self._has_depth = bool(has_depth)
        self._nominal_depth_m = float(nominal_depth_m)
        self._custom_intrinsics = intrinsics

    @classmethod
    def probe(cls) -> List[DeviceInfo]:
        return [
            DeviceInfo(
                adapter_type=cls.ADAPTER_TYPE,
                device_id="mock-0",
                name="Mock RGB-D Camera",
                serial="MOCK0001",
                firmware="1.0.0-sim",
                has_depth=True,
                default_width=640,
                default_height=480,
                default_fps=30,
            )
        ]

    def open(self) -> DeviceInfo:
        if self._is_open and self._device_info is not None:
            return self._device_info

        w, h = self._requested_width, self._requested_height
        self._intrinsics = self._custom_intrinsics or CameraIntrinsics(
            width=w,
            height=h,
            fx=float(w) * 0.60,
            fy=float(w) * 0.60,
            cx=float(w) * 0.5,
            cy=float(h) * 0.5,
            coeffs=(0.0, 0.0, 0.0, 0.0, 0.0),
            distortion_model="none",
            calibrated=True,
            source="factory_eeprom",
        )
        self._device_info = DeviceInfo(
            adapter_type=self.ADAPTER_TYPE,
            device_id=self._requested_device_id or "mock-0",
            name="Mock RGB-D Camera" if self._has_depth else "Mock Mono Camera",
            serial="MOCK0001",
            firmware="1.0.0-sim",
            has_depth=self._has_depth,
            default_width=w,
            default_height=h,
            default_fps=self._requested_fps,
        )
        self._is_open = True
        self._frame_counter = 0
        return self._device_info

    def get_frame(self, timeout_ms: int = 2000) -> CameraFrame:
        if not self._is_open or self._intrinsics is None:
            raise RuntimeError("MockCameraAdapter 未打开，请先调用 open()")

        w, h = self._requested_width, self._requested_height
        self._frame_counter += 1

        # 构造稳定可复现的 RGB 测试画面
        yy, xx = np.mgrid[0:h, 0:w]
        r = ((xx * 255) // max(1, w - 1)).astype(np.uint8)
        g = ((yy * 255) // max(1, h - 1)).astype(np.uint8)
        b = np.full((h, w), (self._frame_counter * 17) % 256, dtype=np.uint8)
        rgb = np.stack([r, g, b], axis=-1)

        depth_m: Optional[np.ndarray] = None
        if self._has_depth:
            depth_m = np.full((h, w), self._nominal_depth_m, dtype=np.float32)
            # 在画面中央放一块略微抬高的虚拟物体（距相机更近 3 cm）
            depth_m[h // 3 : 2 * h // 3, w // 3 : 2 * w // 3] = max(0.08, self._nominal_depth_m - 0.03)
            # 边缘 2% 像素置 0 模拟真实深度盲区
            depth_m[:, : max(1, w // 50)] = 0.0

        return CameraFrame(
            rgb=rgb,
            depth_m=depth_m,
            intrinsics=self._intrinsics,
            timestamp=time.time(),
            frame_id=self._frame_counter,
            device_id=self._device_info.device_id if self._device_info else "mock-0",
        )

    def close(self) -> None:
        self._is_open = False
