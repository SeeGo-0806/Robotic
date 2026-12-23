"""Studio-compatible D405 imports and depth preview. No independent capture loop."""
from __future__ import annotations

import cv2
import numpy as np

from robot_core.realsense_d405 import (
    CameraIntrinsics, D405FramePacket, RealSenseD405Worker as _CaptureWorker,
    unproject_pixel_to_cam_cv, unproject_roi_to_points_cam_cv,
)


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


class RealSenseD405Worker(_CaptureWorker):
    """Keep the original preview packet for the Studio UI."""

    def _preview(self, depth_m: np.ndarray) -> np.ndarray:
        return colorize_depth_m(depth_m)
