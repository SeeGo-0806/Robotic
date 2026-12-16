"""
calibration/intrinsic_calib.py — ChArUco 通用内参标定与出厂内参复核模块

兼容 OpenCV 4.x / 5.1.0，默认参数与仓库已有实体标定板 100% 一致：
    - C:\\Robotic\\hardware\\calibration\\charuco_a4_5x7_30mm.pdf
    - 规格：5 × 7 格，DICT_4X4_50，方格 30.0 mm，ArUco 标签 22.0 mm
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List, Optional, Tuple

import cv2
import numpy as np

from cameras.base import CameraIntrinsics


ARUCO_DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
    "DICT_APRILTAG_36h11": cv2.aruco.DICT_APRILTAG_36h11,
}


@dataclass(frozen=True)
class CharucoBoardSpec:
    """ChArUco 标定板物理规格（默认与 hardware/calibration/charuco_a4_5x7_30mm.pdf 一致）。"""

    squares_x: int = 5
    squares_y: int = 7
    square_len_m: float = 0.030
    marker_len_m: float = 0.022
    dictionary: str = "DICT_4X4_50"
    single_marker_len_m: float = 0.050

    def create_dictionary(self) -> Any:
        key = str(self.dictionary).strip().upper()
        if key not in ARUCO_DICT_MAP:
            raise ValueError(f"不支持的 ArUco 字典 '{self.dictionary}'，可选: {sorted(ARUCO_DICT_MAP)}")
        return cv2.aruco.getPredefinedDictionary(ARUCO_DICT_MAP[key])

    def create_board(self) -> cv2.aruco.CharucoBoard:
        return cv2.aruco.CharucoBoard(
            (int(self.squares_x), int(self.squares_y)),
            float(self.square_len_m),
            float(self.marker_len_m),
            self.create_dictionary(),
        )


def draw_charuco_corners_safe(
    rgb: np.ndarray,
    ch_corners: np.ndarray,
    ch_ids: np.ndarray,
) -> np.ndarray:
    """OpenCV 4.x / 5.1.0 通用安全角点绘制（规避 5.1.0 drawDetectedCornersCharuco .total() 崩溃）。"""
    vis = rgb.copy()
    pts2d = np.asarray(ch_corners, dtype=np.float32).reshape(-1, 2)
    ids1d = np.asarray(ch_ids, dtype=np.int32).reshape(-1)
    for pt, cid in zip(pts2d, ids1d):
        u, v = int(round(float(pt[0]))), int(round(float(pt[1])))
        cv2.circle(vis, (u, v), 4, (0, 255, 180), -1, cv2.LINE_AA)
        cv2.putText(
            vis,
            str(int(cid)),
            (u + 4, v - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            (255, 240, 120),
            1,
            cv2.LINE_AA,
        )
    return vis


@dataclass
class IntrinsicCalibResult:
    ok: bool
    intrinsics: Optional[CameraIntrinsics]
    reproj_error_px: float
    num_views: int
    message: str


class IntrinsicCalibrator:
    """基于 ChArUco 多视角图像的单目相机内参标定器（主要服务 USB-UVC 及内参复核）。"""

    def __init__(self, spec: CharucoBoardSpec = CharucoBoardSpec()) -> None:
        self.spec = spec
        self._board = spec.create_board()
        self._detector = cv2.aruco.CharucoDetector(self._board)
        self._obj_points: List[np.ndarray] = []
        self._img_points: List[np.ndarray] = []
        self._image_size: Optional[Tuple[int, int]] = None  # (width, height)

    @property
    def num_views(self) -> int:
        return len(self._obj_points)

    def clear(self) -> None:
        self._obj_points.clear()
        self._img_points.clear()
        self._image_size = None

    def detect_corners(
        self,
        rgb: np.ndarray,
        min_corners: int = 6,
    ) -> Tuple[bool, Optional[np.ndarray], Optional[np.ndarray], np.ndarray, str]:
        """检测单帧 RGB 图像中的 ChArUco 角点并返回匹配好的 (obj_pts, img_pts) 与可视化图。"""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        ch_corners, ch_ids, _, _ = self._detector.detectBoard(gray)
        if ch_ids is None or len(ch_ids) < min_corners:
            n = 0 if ch_ids is None else len(ch_ids)
            return False, None, None, rgb.copy(), f"检测到角点不足 ({n} < {min_corners})"

        obj_pts, img_pts = self._board.matchImagePoints(ch_corners, ch_ids)
        if obj_pts is None or img_pts is None or len(obj_pts) < min_corners:
            return False, None, None, rgb.copy(), "ChArUco 角点三维匹配失败"

        vis = draw_charuco_corners_safe(rgb, ch_corners, ch_ids)
        return True, obj_pts.astype(np.float32), img_pts.astype(np.float32), vis, f"检测到 {len(obj_pts)} 个 ChArUco 角点"

    def add_frame(self, rgb: np.ndarray, min_corners: int = 6) -> Tuple[bool, np.ndarray, str]:
        """采集一帧用于内参标定。"""
        h, w = int(rgb.shape[0]), int(rgb.shape[1])
        if self._image_size is not None and self._image_size != (w, h):
            return False, rgb.copy(), f"图像分辨率变化 ({w}x{h} != {self._image_size[0]}x{self._image_size[1]})"

        ok, obj_pts, img_pts, vis, msg = self.detect_corners(rgb, min_corners=min_corners)
        if not ok or obj_pts is None or img_pts is None:
            return False, vis, msg

        self._image_size = (w, h)
        self._obj_points.append(obj_pts)
        self._img_points.append(img_pts)
        return True, vis, f"已采集第 {self.num_views} 帧内参样本（{len(obj_pts)} 角点）"

    def solve(self, min_views: int = 6) -> IntrinsicCalibResult:
        """执行 cv2.calibrateCamera 解算针孔内参 K 与 5 参数畸变 coeffs。"""
        if self.num_views < min_views or self._image_size is None:
            return IntrinsicCalibResult(
                ok=False,
                intrinsics=None,
                reproj_error_px=0.0,
                num_views=self.num_views,
                message=f"内参标定至少需要 {min_views} 帧不同倾角/位置的画面（当前 {self.num_views} 帧）",
            )

        w, h = self._image_size
        rms, K, dist, _, _ = cv2.calibrateCamera(
            self._obj_points,
            self._img_points,
            (w, h),
            None,
            None,
        )
        dist_flat = np.asarray(dist, dtype=np.float64).ravel()
        intr = CameraIntrinsics(
            width=w,
            height=h,
            fx=float(K[0, 0]),
            fy=float(K[1, 1]),
            cx=float(K[0, 2]),
            cy=float(K[1, 2]),
            coeffs=tuple(float(c) for c in dist_flat[:5]),
            distortion_model="brown_conrady",
            calibrated=True,
            source="charuco_calib",
        )
        return IntrinsicCalibResult(
            ok=True,
            intrinsics=intr,
            reproj_error_px=round(float(rms), 4),
            num_views=self.num_views,
            message=f"内参标定成功 ({self.num_views} 帧) | 重投影 RMS = {rms:.3f} px | fx={intr.fx:.2f}, fy={intr.fy:.2f}",
        )

    def verify_intrinsics_on_frame(
        self,
        rgb: np.ndarray,
        intrinsics: CameraIntrinsics,
        min_corners: int = 6,
    ) -> Tuple[bool, float, str]:
        """使用给定内参（如 RealSense EEPROM 出厂内参）检测单帧 ChArUco 并返回重投影 RMSE (px)。"""
        ok, obj_pts, img_pts, _, msg = self.detect_corners(rgb, min_corners=min_corners)
        if not ok or obj_pts is None or img_pts is None:
            return False, 0.0, msg
        K = intrinsics.to_matrix()
        dist = intrinsics.to_dist_coeffs()
        pnp_ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not pnp_ok:
            return False, 0.0, "solvePnP 求解失败"
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
        err = np.linalg.norm(proj.reshape(-1, 2) - img_pts.reshape(-1, 2), axis=1)
        rmse_px = float(np.sqrt(np.mean(err ** 2)))
        return True, round(rmse_px, 4), f"重投影验证成功 ({len(obj_pts)} 角点) | RMSE = {rmse_px:.3f} px"
