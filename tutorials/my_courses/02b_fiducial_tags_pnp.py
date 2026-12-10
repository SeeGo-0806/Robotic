"""
02b_fiducial_tags_pnp.py — 第 2 课 (B)：视觉标签（ChArUco / ArUco / AprilTag）识别与 6-DoF PnP 位姿估计

学习目标：
    1. 理解三大主流机器人视觉标签的区别：
       - ChArUco (DICT_4X4_50)：棋盘格亚像素角点 + ArUco ID，部分遮挡仍可解算，手眼标定首选！
       - ArUco   (DICT_4X4_50)：单标签快速定位，适合桌面工作区/托盘识别（OpenCV 原生高速）。
       - AprilTag (36h11)     ：抗光照、ROS2 / MoveIt 官方教程最常用（OpenCV 5.1 亦原生内置）。
    2. 掌握 `cv2.solvePnP`：已知物体 3D 角点 + 图像 2D 角点 + 内参 K/畸变 dist -> 求解 T_cam_tag (4x4)。
    3. 学会工程级防呆校验：**单目 PnP 算出的距离 Z_pnp vs D405 实测深度 Z_depth 交叉核对**！
       如果两者差值 > 10 mm，大概率是打印缩放比例不对或 `--square-mm` / `--tag-mm` 填错了！
    4. 同样遵循 `create_plugin()` + `process_frame(...)` 标准接口，未来可直接挂载进 `launch_studio.py`。

运行方式：
    - 连 D405 实测（自动检测 ChArUco / ArUco / AprilTag）：
        python tutorials/my_courses/02b_fiducial_tags_pnp.py
    - 如果用平板/手机显示标定板（用直尺实测格宽例如 18.5 mm）：
        python tutorials/my_courses/02b_fiducial_tags_pnp.py --square-mm 18.5 --marker-mm 13.6
    - 离线数学自测（合成倾斜虚拟标定板并验证 PnP 误差 < 1mm）：
        python tutorials/my_courses/02b_fiducial_tags_pnp.py --offline
"""

from __future__ import annotations

import argparse
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np


def make_T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=np.float64).ravel()[:3]
    return T


def rot_to_rpy_deg(R: np.ndarray) -> Tuple[float, float, float]:
    sy = float(np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
    if sy > 1e-6:
        rx = float(np.arctan2(R[2, 1], R[2, 2]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        rx = float(np.arctan2(-R[1, 2], R[1, 1]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = 0.0
    return (round(float(np.rad2deg(rx)), 1), round(float(np.rad2deg(ry)), 1), round(float(np.rad2deg(rz)), 1))


def compute_reproj_error_px(
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> float:
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
    err = np.linalg.norm(proj.reshape(-1, 2) - img_pts.reshape(-1, 2), axis=1)
    return float(np.mean(err))


def sample_depth_median_mm(depth_m: Optional[np.ndarray], u: float, v: float, r: int = 3) -> Optional[float]:
    if depth_m is None or depth_m.size == 0:
        return None
    h, w = depth_m.shape
    ui = int(np.clip(round(u), 0, w - 1))
    vi = int(np.clip(round(v), 0, h - 1))
    patch = depth_m[max(0, vi - r) : min(h, vi + r + 1), max(0, ui - r) : min(w, ui + r + 1)]
    valid = patch[np.isfinite(patch) & (patch >= 0.05) & (patch <= 2.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid) * 1000.0)


class FiducialPnPPlugin:
    """
    同时支持 ChArUco / ArUco (DICT_4X4_50) / AprilTag (36h11) 的 6-DoF PnP 位姿检测插件。
    遵循与 launch_studio.py 兼容的 `process_frame(rgb, depth_m, intr, robot_state)` 规范。
    """

    name = "02b_fiducial_tags_pnp"

    def __init__(
        self,
        mode: str = "auto",
        squares_x: int = 5,
        squares_y: int = 7,
        square_mm: float = 30.0,
        marker_mm: float = 22.0,
        single_tag_mm: float = 50.0,
    ) -> None:
        self.mode = mode.lower()
        self.squares_x = int(squares_x)
        self.squares_y = int(squares_y)
        self.square_m = float(square_mm) / 1000.0
        self.marker_m = float(marker_mm) / 1000.0
        self.single_tag_m = float(single_tag_mm) / 1000.0

        self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self._april_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)

        self._charuco_board = cv2.aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_m,
            self.marker_m,
            self._aruco_dict,
        )
        self._charuco_det = cv2.aruco.CharucoDetector(self._charuco_board)
        self._aruco_det = cv2.aruco.ArucoDetector(self._aruco_dict, cv2.aruco.DetectorParameters())
        self._april_det = cv2.aruco.ArucoDetector(self._april_dict, cv2.aruco.DetectorParameters())

    def _build_K_dist(self, intr: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
        K = np.array(
            [
                [float(intr["fx"]), 0.0, float(intr["cx"])],
                [0.0, float(intr["fy"]), float(intr["cy"])],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        coeffs = intr.get("coeffs", [0.0, 0.0, 0.0, 0.0, 0.0])
        dist = np.asarray(coeffs, dtype=np.float64).ravel()
        return K, dist

    def _solve_single_tag(
        self,
        corners_4x2: np.ndarray,
        K: np.ndarray,
        dist: np.ndarray,
    ) -> Tuple[bool, Optional[np.ndarray], Optional[np.ndarray], float]:
        half = self.single_tag_m * 0.5
        # OpenCV ArUco 角点顺序：左上 -> 右上 -> 右下 -> 左下
        obj_pts = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float64,
        )
        img_pts = corners_4x2.reshape(4, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return False, None, None, 999.0
        reproj = compute_reproj_error_px(obj_pts, img_pts, rvec, tvec, K, dist)
        return True, rvec, tvec, reproj

    def process_frame(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr: Dict[str, Any],
        robot_state: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, str, Dict[str, Any]]:
        vis = rgb.copy()
        h, w = vis.shape[:2]
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        K, dist = self._build_K_dist(intr)

        T_cam_target: Optional[np.ndarray] = None
        source_label = ""
        reproj_px = 0.0
        n_features = 0
        center_uv: Optional[Tuple[float, float]] = None

        # === 1. 优先尝试 ChArUco 标定板（亚像素棋盘格内角点，精度最高）===
        if self.mode in ("auto", "charuco"):
            ch_corners, ch_ids, _, _ = self._charuco_det.detectBoard(gray)
            if ch_ids is not None and len(ch_ids) >= 6:
                obj_pts, img_pts = self._charuco_board.matchImagePoints(ch_corners, ch_ids)
                if obj_pts is not None and len(obj_pts) >= 6:
                    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
                    if ok:
                        R, _ = cv2.Rodrigues(rvec)
                        T_cam_target = make_T(R, tvec)
                        reproj_px = compute_reproj_error_px(obj_pts, img_pts, rvec, tvec, K, dist)
                        n_features = int(len(ch_ids))
                        source_label = f"ChArUco({n_features} corners)"
                        center_uv = tuple(np.mean(img_pts.reshape(-1, 2), axis=0).tolist())
                        # 兼容 OpenCV 4.x 与 5.1.0（5.1 detectBoard 返回 (N,2) 与 (N,)，reshape 后再绘或手动绘点）
                        for pt, cid in zip(ch_corners.reshape(-1, 2), ch_ids.reshape(-1)):
                            px, py = int(round(float(pt[0]))), int(round(float(pt[1])))
                            cv2.circle(vis, (px, py), 4, (0, 255, 180), -1)
                            cv2.putText(
                                vis,
                                str(int(cid)),
                                (px + 4, py - 4),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.35,
                                (0, 255, 180),
                                1,
                                cv2.LINE_AA,
                            )
                        cv2.drawFrameAxes(vis, K, dist, rvec, tvec, self.square_m * 2.0)

        # === 2. 检测单个 ArUco (DICT_4X4_50) ===
        if T_cam_target is None and self.mode in ("auto", "aruco"):
            corners, ids, _ = self._aruco_det.detectMarkers(gray)
            if ids is not None and len(ids) >= 1:
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                ok, rvec, tvec, reproj_px = self._solve_single_tag(corners[0], K, dist)
                if ok and rvec is not None and tvec is not None:
                    R, _ = cv2.Rodrigues(rvec)
                    T_cam_target = make_T(R, tvec)
                    n_features = 4
                    source_label = f"ArUco#{int(ids[0][0])}"
                    center_uv = tuple(np.mean(corners[0].reshape(4, 2), axis=0).tolist())
                    cv2.drawFrameAxes(vis, K, dist, rvec, tvec, self.single_tag_m * 0.7)

        # === 3. 检测单个 AprilTag (36h11) ===
        if T_cam_target is None and self.mode in ("auto", "apriltag"):
            corners, ids, _ = self._april_det.detectMarkers(gray)
            if ids is not None and len(ids) >= 1:
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                ok, rvec, tvec, reproj_px = self._solve_single_tag(corners[0], K, dist)
                if ok and rvec is not None and tvec is not None:
                    R, _ = cv2.Rodrigues(rvec)
                    T_cam_target = make_T(R, tvec)
                    n_features = 4
                    source_label = f"AprilTag36h11#{int(ids[0][0])}"
                    center_uv = tuple(np.mean(corners[0].reshape(4, 2), axis=0).tolist())
                    cv2.drawFrameAxes(vis, K, dist, rvec, tvec, self.single_tag_m * 0.7)

        metrics: Dict[str, Any] = {
            "detected": T_cam_target is not None,
            "source": source_label,
            "n_features": n_features,
            "reproj_px": round(reproj_px, 3),
            "T_cam_target": T_cam_target,
        }

        if T_cam_target is not None:
            pos_mm = T_cam_target[:3, 3] * 1000.0
            rpy = rot_to_rpy_deg(T_cam_target[:3, :3])
            depth_check_str = ""
            if center_uv is not None and depth_m is not None:
                z_depth_mm = sample_depth_median_mm(depth_m, center_uv[0], center_uv[1])
                if z_depth_mm is not None:
                    # 取棋盘中心点（非原点）的 PnP 距离与深度图对比
                    if "ChArUco" in source_label:
                        board_center = np.array(
                            [self.squares_x * self.square_m * 0.5, self.squares_y * self.square_m * 0.5, 0.0, 1.0]
                        )
                        z_pnp_mm = float((T_cam_target @ board_center)[2] * 1000.0)
                    else:
                        z_pnp_mm = float(pos_mm[2])
                    delta_z = z_pnp_mm - z_depth_mm
                    metrics["z_pnp_mm"] = round(z_pnp_mm, 1)
                    metrics["z_depth_mm"] = round(z_depth_mm, 1)
                    metrics["scale_diff_mm"] = round(delta_z, 1)
                    warn = " [CHECK PRINT SCALE!]" if abs(delta_z) > 12.0 else " [Scale OK]"
                    depth_check_str = f" | Z_pnp={z_pnp_mm:.1f} vs Z_d405={z_depth_mm:.1f}mm (dZ={delta_z:+.1f}mm){warn}"

            status = (
                f"{source_label} | t=({pos_mm[0]:+.1f},{pos_mm[1]:+.1f},{pos_mm[2]:.1f})mm "
                f"RPY={rpy}deg | reproj={reproj_px:.2f}px{depth_check_str}"
            )
            metrics["pos_mm"] = [round(float(v), 2) for v in pos_mm]
            metrics["rpy_deg"] = list(rpy)
        else:
            status = f"未检测到标签 (mode={self.mode}) — 请将 ChArUco/ArUco/AprilTag 置于镜头前 15~45cm"

        cv2.rectangle(vis, (0, h - 30), (w, h), (18, 22, 28), -1)
        cv2.putText(vis, status[:110], (8, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 245, 255), 1, cv2.LINE_AA)
        return vis, status, metrics


def create_plugin(**kwargs: Any) -> FiducialPnPPlugin:
    return FiducialPnPPlugin(**kwargs)


def run_offline_self_test() -> None:
    """用已知 6-DoF 真值位姿透视投影一张虚拟 ChArUco 板，验证 solvePnP 精确还原位姿。"""
    w, h = 640, 480
    intr = {"width": w, "height": h, "fx": 500.0, "fy": 500.0, "cx": 320.0, "cy": 240.0, "coeffs": [0.0] * 5}
    K = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    plugin = create_plugin(mode="charuco", square_mm=30.0, marker_mm=22.0)
    board_px = plugin._charuco_board.generateImage((600, 840), marginSize=0, borderBits=1)

    # 设定标定板在相机坐标系中的真实位姿（距镜头 380 mm，并带明显俯仰和滚转倾斜）
    rvec_gt = np.deg2rad([20.0, -15.0, 12.0]).reshape(3, 1)
    tvec_gt = np.array([[-0.075], [-0.105], [0.380]], dtype=np.float64)
    R_gt, _ = cv2.Rodrigues(rvec_gt)
    T_gt = make_T(R_gt, tvec_gt)

    # 投影标定板四个外角点，用 Homography 渲染虚拟相机画面
    bw, bh = 5 * 0.030, 7 * 0.030
    corners_3d = np.array([[0, 0, 0], [bw, 0, 0], [bw, bh, 0], [0, bh, 0]], dtype=np.float64)
    dst_pts, _ = cv2.projectPoints(corners_3d, rvec_gt, tvec_gt, K, np.zeros(5))
    src_pts = np.array([[0, 0], [600, 0], [600, 840], [0, 840]], dtype=np.float32)
    H, _ = cv2.findHomography(src_pts, dst_pts.reshape(4, 2).astype(np.float32))
    warped = cv2.warpPerspective(board_px, H, (w, h), borderValue=210)
    rgb = cv2.cvtColor(warped, cv2.COLOR_GRAY2RGB)

    _, status, metrics = plugin.process_frame(rgb, None, intr)
    print("[Offline PnP Self-Test]", status)
    assert metrics["detected"], "Offline ChArUco detection failed!"
    T_est = metrics["T_cam_target"]
    pos_err_mm = float(np.linalg.norm(T_est[:3, 3] - T_gt[:3, 3]) * 1000.0)
    R_err = T_gt[:3, :3].T @ T_est[:3, :3]
    ang_err_deg = float(np.rad2deg(np.arccos(np.clip(0.5 * (np.trace(R_err) - 1.0), -1.0, 1.0))))
    print(f"✓ 离线 PnP 精度验证通过！位置误差 = {pos_err_mm:.3f} mm，姿态误差 = {ang_err_deg:.3f}°")
    assert pos_err_mm < 1.0 and ang_err_deg < 0.5


def run_live_d405(args: argparse.Namespace) -> None:
    import pyrealsense2 as rs

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

    print("正在连接 RealSense D405（确保 RealSense.Viewer.exe 和 launch_studio.py 已关闭）...")
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
    rs_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    intr = {
        "width": int(rs_intr.width),
        "height": int(rs_intr.height),
        "fx": float(rs_intr.fx),
        "fy": float(rs_intr.fy),
        "cx": float(rs_intr.ppx),
        "cy": float(rs_intr.ppy),
        "coeffs": [float(c) for c in rs_intr.coeffs],
    }

    plugin = create_plugin(
        mode=args.mode,
        square_mm=args.square_mm,
        marker_mm=args.marker_mm,
        single_tag_mm=args.tag_mm,
    )
    win = "Lesson 02b: Fiducial Tag + 6-DoF PnP (Press 'q' to quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    try:
        while True:
            frames = pipeline.wait_for_frames(timeout_ms=3000)
            aligned = align.process(frames)
            c_frame = aligned.get_color_frame()
            d_frame = aligned.get_depth_frame()
            if not c_frame or not d_frame:
                continue

            rgb = np.asanyarray(c_frame.get_data())
            depth_m = np.asanyarray(d_frame.get_data()).astype(np.float32) * depth_scale
            vis, _, _ = plugin.process_frame(rgb, depth_m, intr)
            cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                break
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


def main() -> None:
    parser = argparse.ArgumentParser(description="第 2 课 (B)：ChArUco / ArUco / AprilTag 识别与 PnP 位姿估计")
    parser.add_argument("--offline", action="store_true", help="离线仿真验证 PnP 精度（无需连接 D405）")
    parser.add_argument("--mode", choices=("auto", "charuco", "aruco", "apriltag"), default="auto")
    parser.add_argument("--square-mm", type=float, default=30.0, help="ChArUco 方格实测边长 (mm)")
    parser.add_argument("--marker-mm", type=float, default=22.0, help="ChArUco 内部 ArUco 实测边长 (mm)")
    parser.add_argument("--tag-mm", type=float, default=50.0, help="单个 ArUco/AprilTag 实测外框边长 (mm)")
    args = parser.parse_args()

    if args.offline:
        run_offline_self_test()
    else:
        run_live_d405(args)


if __name__ == "__main__":
    main()
