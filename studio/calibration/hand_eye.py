"""
hand_eye.py — 渐进式腕部 D405 眼在手上 (Eye-in-Hand) 标定 + 快速深度桌面高度拟合

支持两级渐进标定：
    1. 快速开用级（无需标定板）：
       - 按实测 3D 支架偏移 (pos_in_link6_m + rpy_deg_in_link6) 生成 T_link6_cam_cv；
       - 用腕部 D405 深度图一键 RANSAC 拟合真机桌面高度 table_z_offset_m 与桌面倾角。
    2. 毫米级精标定（ChArUco / ArUco 标定板）：
       - 内置一键生成 A4 可打印 ChArUco 标定板 PNG (`charuco_a4_5x7.png`)；
       - 移动机械臂在 6~12 个不同俯仰/偏航姿态下拍摄静止标定板；
       - 调用 `cv2.calibrateHandEye(..., CALIB_HAND_EYE_PARK)` 精确解算 `T_link6_cam_cv`，
         计算多姿态标定板位置一致性 RMSE (mm)，一键写回 `workbench_sim2real.yaml`！
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from studio.calibration.workspace_manager import ransac_fit_plane, transform_points
from studio.drivers.realsense_d405 import CameraIntrinsics, unproject_roi_to_points_cam_cv


CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")

# OpenCV 相机系 (+X右, +Y下, +Z前) 与 MuJoCo 相机系 (+X右, +Y上, -Z前) 互转矩阵
CV_TO_MUJOCO_CAM = np.diag([1.0, -1.0, -1.0])


def rpy_deg_to_rot(rpy_deg: Sequence[float]) -> np.ndarray:
    rx, ry, rz = np.deg2rad([float(rpy_deg[0]), float(rpy_deg[1]), float(rpy_deg[2])])
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=np.float64)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=np.float64)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=np.float64)
    return Rz @ Ry @ Rx


def rot_to_rpy_deg(R: np.ndarray) -> List[float]:
    sy = float(np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
    if sy > 1e-6:
        rx = float(np.arctan2(R[2, 1], R[2, 2]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        rx = float(np.arctan2(-R[1, 2], R[1, 1]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = 0.0
    return [round(float(np.rad2deg(rx)), 2), round(float(np.rad2deg(ry)), 2), round(float(np.rad2deg(rz)), 2)]


def make_T(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=np.float64).ravel()[:3]
    return T


def load_wrist_extrinsic_cv(calib_yaml: Path = CALIB_YAML_PATH) -> np.ndarray:
    """读取 T_link6_cam_cv (4x4, OpenCV 光学系: +X右, +Y下, +Z前)。"""
    default_T = np.array(
        [
            [0.0, 0.96, 0.28, -0.055],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -0.28, 0.96, 0.075],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    if calib_yaml.exists():
        try:
            cfg = yaml.safe_load(calib_yaml.read_text(encoding="utf-8")) or {}
            wc = cfg.get("wrist_camera", {})
            raw_T = wc.get("T_link6_cam_cv")
            if raw_T is not None:
                arr = np.asarray(raw_T, dtype=np.float64)
                if arr.shape == (4, 4) and np.all(np.isfinite(arr)):
                    return arr
        except Exception:
            pass
    return default_T


def save_wrist_extrinsic_cv(
    T_link6_cam_cv: np.ndarray,
    method: str = "manual_bracket",
    calibrated: bool = False,
    rmse_mm: float = 0.0,
    calib_yaml: Path = CALIB_YAML_PATH,
) -> None:
    """将腕部 D405 外参 T_link6_cam_cv 写回 workbench_sim2real.yaml。"""
    cfg: Dict[str, Any] = {}
    if calib_yaml.exists():
        try:
            loaded = yaml.safe_load(calib_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                cfg = loaded
        except Exception:
            pass
    wc = cfg.setdefault("wrist_camera", {})
    wc["model"] = "Intel RealSense D405"
    wc["mount_link"] = "link6"
    wc["calibrated"] = bool(calibrated)
    wc["calibration_method"] = str(method)
    wc["calibration_rmse_mm"] = round(float(rmse_mm), 3)
    wc["pos_in_link6_m"] = [round(float(x), 5) for x in T_link6_cam_cv[:3, 3]]
    wc["T_link6_cam_cv"] = [[round(float(v), 6) for v in row] for row in T_link6_cam_cv]
    calib_yaml.parent.mkdir(parents=True, exist_ok=True)
    calib_yaml.write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")


def save_table_z_offset(table_z_m: float, calib_yaml: Path = CALIB_YAML_PATH) -> None:
    cfg: Dict[str, Any] = {}
    if calib_yaml.exists():
        try:
            loaded = yaml.safe_load(calib_yaml.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                cfg = loaded
        except Exception:
            pass
    wb = cfg.setdefault("workbench", {})
    wb["table_z_offset_m"] = round(float(table_z_m), 4)
    calib_yaml.parent.mkdir(parents=True, exist_ok=True)
    calib_yaml.write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")


def fit_table_height_from_depth(
    depth_m: np.ndarray,
    intr: CameraIntrinsics,
    T_base_link6: np.ndarray,
    T_link6_cam_cv: np.ndarray,
    save_yaml: bool = False,
) -> Tuple[bool, float, float, str]:
    """
    利用腕部 D405 中心 70% 区域深度图做 RANSAC 桌面拟合。
    返回 (ok, table_z_m, tilt_deg, summary_msg)。
    """
    h, w = depth_m.shape
    pts_cam = unproject_roi_to_points_cam_cv(
        w * 0.15, h * 0.15, w * 0.85, h * 0.85, depth_m, intr, stride=4
    )
    if len(pts_cam) < 80:
        return False, 0.0, 0.0, f"有效桌面深度点不足 ({len(pts_cam)} 点)，请让腕部相机俯视桌面（距桌面 15~50 cm）"

    T_base_cam = T_base_link6 @ T_link6_cam_cv
    pts_base = transform_points(T_base_cam, pts_cam)
    normal, _, inliers, z_med = ransac_fit_plane(pts_base, dist_thresh_m=0.008)
    tilt_deg = float(np.rad2deg(np.arccos(np.clip(normal[2], -1.0, 1.0))))
    n_in = int(np.sum(inliers))
    if n_in < 40:
        return False, z_med, tilt_deg, f"桌面平面内点比例偏低 ({n_in}/{len(pts_base)})，请清理视野中大块杂物后重试"

    if save_yaml:
        save_table_z_offset(z_med)

    msg = f"✓ 深度拟合桌面高度 Z = {z_med:+.4f} m ({z_med*1000:+.1f} mm) | 桌面倾角 {tilt_deg:.2f}° | 内点 {n_in}/{len(pts_base)}"
    return True, z_med, tilt_deg, msg


HAND_EYE_SAMPLES_JSON = Path(r"C:\Robotic\hardware\calibration\hand_eye_samples.json")

# 官方 synriard Alicia_M_v1_2 URDF 精确验证：tool0 在 link6 的 +Z = +0.150 m 处
T_LINK6_TOOL0 = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.150],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def generate_charuco_board_png(
    out_path: Path = Path(r"C:\Robotic\hardware\calibration\charuco_a4_5x7_30mm.png"),
    squares_x: int = 5,
    squares_y: int = 7,
    square_len_m: float = 0.030,
    marker_len_m: float = 0.022,
    also_save_pdf: bool = True,
) -> Path:
    """
    生成 300 DPI 精确 1:1 A4 可打印 ChArUco (5×7, DICT_4X4_50, 30.0mm 方格 / 22.0mm 标签) 标定板 PNG + PDF，
    底部附带精确 100.0 mm 实体校验标尺（与 my_examples/generate_calib_boards.py 100% 对齐）。
    """
    dpi = 300
    mm_to_px = lambda mm: int(round(mm * dpi / 25.4))
    w_px, h_px = mm_to_px(210.0), mm_to_px(297.0)
    canvas = np.full((h_px, w_px), 255, dtype=np.uint8)

    sq_mm = square_len_m * 1000.0
    mk_mm = marker_len_m * 1000.0
    bw_px, bh_px = mm_to_px(squares_x * sq_mm), mm_to_px(squares_y * sq_mm)

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard((squares_x, squares_y), square_len_m, marker_len_m, aruco_dict)
    board_img = board.generateImage((bw_px, bh_px), marginSize=0, borderBits=1)

    x0 = max(0, (w_px - bw_px) // 2)
    y0 = mm_to_px(28.0)
    if y0 + bh_px <= h_px and x0 + bw_px <= w_px:
        canvas[y0 : y0 + bh_px, x0 : x0 + bw_px] = board_img
    else:
        canvas = board.generateImage((1500, 2100), marginSize=80, borderBits=1)
        h_px, w_px = canvas.shape

    title = "Alicia-M + RealSense D405 Hand-Eye Calibration Board (ChArUco)"
    spec = f"Grid: {squares_x}x{squares_y} | Dict: DICT_4X4_50 | Square: {sq_mm:.1f}mm | Marker: {mk_mm:.1f}mm"
    for idx, text in enumerate((title, spec)):
        sc = 1.15 if idx == 0 else 0.92
        th = 3 if idx == 0 else 2
        (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, sc, th)
        cv2.putText(canvas, text, (max(10, (w_px - tw) // 2), mm_to_px(13.0 + idx * 8.5)), cv2.FONT_HERSHEY_SIMPLEX, sc, 0, th, cv2.LINE_AA)

    # 底部精确 100.0 mm 校验标尺
    ruler_px = mm_to_px(100.0)
    rx0 = (w_px - ruler_px) // 2
    rx1 = rx0 + ruler_px
    ry = mm_to_px(266.0)
    if ry + 50 < h_px:
        cv2.line(canvas, (rx0, ry), (rx1, ry), 0, 4)
        for step_mm in range(0, 101, 10):
            tx = rx0 + mm_to_px(step_mm)
            th_tick = mm_to_px(4.0) if step_mm % 50 == 0 else mm_to_px(2.5)
            cv2.line(canvas, (tx, ry - th_tick), (tx, ry + th_tick), 0, 3)
            if step_mm in (0, 50, 100):
                cv2.putText(canvas, f"{step_mm}mm", (tx - 38, ry + th_tick + 40), cv2.FONT_HERSHEY_SIMPLEX, 0.95, 0, 2, cv2.LINE_AA)
        rlbl = "SCALE CHECK BAR: MUST MEASURE 100.0 mm (PRINT AT 100% ACTUAL SIZE)"
        (tw, _), _ = cv2.getTextSize(rlbl, cv2.FONT_HERSHEY_SIMPLEX, 0.85, 2)
        cv2.putText(canvas, rlbl, (max(10, (w_px - tw) // 2), ry - mm_to_px(7.0)), cv2.FONT_HERSHEY_SIMPLEX, 0.85, 0, 2, cv2.LINE_AA)

    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        from PIL import Image

        pil_img = Image.fromarray(canvas, mode="L").convert("RGB")
        pil_img.save(out_path, dpi=(dpi, dpi))
        if also_save_pdf:
            pil_img.save(out_path.with_suffix(".pdf"), "PDF", resolution=float(dpi))
    except Exception:
        ok, buf = cv2.imencode(".png", canvas)
        if not ok:
            raise RuntimeError("ChArUco PNG 编码失败")
        out_path.write_bytes(buf.tobytes())
    return out_path


@dataclass
class HandEyeSample:
    T_base_link6: np.ndarray
    T_cam_board: np.ndarray
    joints_deg: List[float]
    n_corners: int


class HandEyeCalibrator:
    """ChArUco / ArUco 多姿态眼在手上 (Eye-in-Hand) 标定器。"""

    def __init__(
        self,
        squares_x: int = 5,
        squares_y: int = 7,
        square_len_m: float = 0.030,
        marker_len_m: float = 0.022,
        single_marker_len_m: float = 0.050,
    ) -> None:
        self.squares_x = int(squares_x)
        self.squares_y = int(squares_y)
        self.square_len_m = float(square_len_m)
        self.marker_len_m = float(marker_len_m)
        self.single_marker_len_m = float(single_marker_len_m)

        self._dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self._board = cv2.aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_len_m,
            self.marker_len_m,
            self._dict,
        )
        self._charuco_det = cv2.aruco.CharucoDetector(self._board)
        self._aruco_det = cv2.aruco.ArucoDetector(self._dict, cv2.aruco.DetectorParameters())
        self.samples: List[HandEyeSample] = []
        self.last_comparison: List[Dict[str, Any]] = []

    def clear(self) -> None:
        self.samples.clear()
        self.last_comparison.clear()

    def detect_board_pose(
        self,
        rgb: np.ndarray,
        intr: CameraIntrinsics,
    ) -> Tuple[bool, Optional[np.ndarray], np.ndarray, str]:
        """
        检测图像中的 ChArUco 标定板（若无完整 ChArUco 则回退检测单个 DICT_4X4_50 ArUco 标牌）。
        兼容 OpenCV 4.x / 5.1.0 并使用 D405 真实出厂畸变系数 `intr.coeffs`。
        """
        vis = rgb.copy()
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        K = intr.to_matrix()
        dist = np.asarray(getattr(intr, "coeffs", (0.0, 0.0, 0.0, 0.0, 0.0)), dtype=np.float64).ravel()
        if dist.size < 4:
            dist = np.zeros(5, dtype=np.float64)

        # 1. 优先尝试 ChArUco 棋盘格角点（精度最高）
        ch_corners, ch_ids, m_corners, m_ids = self._charuco_det.detectBoard(gray)
        if ch_ids is not None and len(ch_ids) >= 6:
            obj_pts, img_pts = self._board.matchImagePoints(ch_corners, ch_ids)
            if obj_pts is not None and len(obj_pts) >= 6:
                ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
                if ok:
                    R, _ = cv2.Rodrigues(rvec)
                    T_cb = make_T(R, tvec.ravel())
                    # OpenCV 4.x / 5.1.0 通用安全角点绘制（规避 5.1.0 drawDetectedCornersCharuco .total() 崩溃）
                    pts2d = np.asarray(ch_corners, dtype=np.float32).reshape(-1, 2)
                    ids1d = np.asarray(ch_ids, dtype=np.int32).reshape(-1)
                    for pt, cid in zip(pts2d, ids1d):
                        u, v = int(round(float(pt[0]))), int(round(float(pt[1])))
                        cv2.circle(vis, (u, v), 4, (0, 255, 180), -1, cv2.LINE_AA)
                        cv2.putText(vis, str(int(cid)), (u + 4, v - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 240, 120), 1, cv2.LINE_AA)
                    cv2.drawFrameAxes(vis, K, dist, rvec, tvec, 0.05)
                    return True, T_cb, vis, f"ChArUco 检测到 {len(ids1d)} 角点 (距离 {float(tvec.ravel()[2]):.3f} m)"

        # 2. 回退：单个 ArUco 标牌位姿估计
        corners, ids, _ = self._aruco_det.detectMarkers(gray)
        if ids is not None and len(ids) >= 1:
            half = self.single_marker_len_m * 0.5
            obj_m = np.array(
                [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
                dtype=np.float64,
            )
            img_m = corners[0].reshape(4, 2).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(obj_m, img_m, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                R, _ = cv2.Rodrigues(rvec)
                T_cb = make_T(R, tvec.ravel())
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                cv2.drawFrameAxes(vis, K, dist, rvec, tvec, 0.04)
                return True, T_cb, vis, f"单 ArUco #{int(ids[0][0])} 检测成功 (距离 {float(tvec.ravel()[2]):.3f} m)"

        return False, None, vis, "未检测到 ChArUco / ArUco 标定板，请确保标定板清晰位于腕部画面中"

    def add_sample(
        self,
        T_base_link6: np.ndarray,
        T_cam_board: np.ndarray,
        joints_deg: Sequence[float],
        n_corners: int = 8,
    ) -> Tuple[bool, str]:
        # 检查是否与已有姿态过于接近（避免重复姿态导致病态求解）
        for s in self.samples:
            R_rel = s.T_base_link6[:3, :3].T @ T_base_link6[:3, :3]
            ang = float(np.rad2deg(np.arccos(np.clip(0.5 * (np.trace(R_rel) - 1.0), -1.0, 1.0))))
            dist_mm = float(np.linalg.norm(s.T_base_link6[:3, 3] - T_base_link6[:3, 3]) * 1000.0)
            if ang < 4.0 and dist_mm < 12.0:
                return False, f"姿态与已有样本过于接近 (Δ角度={ang:.1f}°, Δ位移={dist_mm:.1f}mm)，请明显转动手腕俯仰/偏航后再采样"
        self.samples.append(
            HandEyeSample(
                T_base_link6=np.asarray(T_base_link6, dtype=np.float64).copy(),
                T_cam_board=np.asarray(T_cam_board, dtype=np.float64).copy(),
                joints_deg=[float(a) for a in joints_deg[:6]],
                n_corners=int(n_corners),
            )
        )
        return True, f"✓ 已采集第 {len(self.samples)} 组手眼样本（建议采集 6~10 组不同俯仰/偏航姿态）"

    def save_samples_json(self, out_path: Path = HAND_EYE_SAMPLES_JSON) -> Path:
        """将采集的原始手眼配对样本备份为 JSON（与 my_examples/02c_hand_eye_calibration.py --from-json 兼容）。"""
        import json

        out_path = Path(out_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        payload = [
            {
                "T_base_link6": s.T_base_link6.tolist(),
                "T_cam_board": s.T_cam_board.tolist(),
                "joints_deg": [float(a) for a in s.joints_deg],
                "source": "ChArUco" if s.n_corners >= 6 else "ArUco",
                "reproj_px": 0.0,
            }
            for s in self.samples
        ]
        out_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
        return out_path

    def solve(self, save_yaml: bool = True) -> Tuple[bool, Optional[np.ndarray], float, str]:
        """同时对比 4 种 OpenCV 经典手眼算法 (PARK/TSAI/HORAUD/DANIILIDIS)，择优保存并备份原始 JSON 样本。"""
        if len(self.samples) < 4:
            return False, None, 0.0, f"至少需要 4 组不同旋转姿态的样本（当前仅 {len(self.samples)} 组，建议 6~10 组）"

        R_g2b = [s.T_base_link6[:3, :3] for s in self.samples]
        t_g2b = [s.T_base_link6[:3, 3].reshape(3, 1) for s in self.samples]
        R_t2c = [s.T_cam_board[:3, :3] for s in self.samples]
        t_t2c = [s.T_cam_board[:3, 3].reshape(3, 1) for s in self.samples]

        methods = [
            ("PARK", cv2.CALIB_HAND_EYE_PARK),
            ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
            ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
            ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
        ]
        comp: List[Dict[str, Any]] = []
        for mname, mflag in methods:
            try:
                R_c2g, t_c2g = cv2.calibrateHandEye(
                    R_gripper2base=R_g2b,
                    t_gripper2base=t_g2b,
                    R_target2cam=R_t2c,
                    t_target2cam=t_t2c,
                    method=mflag,
                )
                T_cand = make_T(R_c2g, t_c2g.ravel())
                pts = np.asarray([(s.T_base_link6 @ T_cand @ s.T_cam_board)[:3, 3] for s in self.samples], dtype=np.float64)
                mean_p = np.mean(pts, axis=0)
                dists_mm = np.linalg.norm(pts - mean_p, axis=1) * 1000.0
                rmse = float(np.sqrt(np.mean(dists_mm ** 2)))
                max_d = float(np.max(dists_mm))
                comp.append(
                    {
                        "method": mname,
                        "T_link6_cam_cv": T_cand,
                        "rmse_mm": round(rmse, 3),
                        "max_mm": round(max_d, 3),
                        "pos_mm": [round(float(x * 1000.0), 1) for x in T_cand[:3, 3]],
                        "rpy_deg": rot_to_rpy_deg(T_cand[:3, :3]),
                    }
                )
            except Exception:
                continue

        if not comp:
            return False, None, 0.0, "4 种手眼标定算法均解算失败，请增加手腕旋转多样性后重试"

        comp.sort(key=lambda x: x["rmse_mm"])
        self.last_comparison = comp
        best = comp[0]
        T_link6_cam = best["T_link6_cam_cv"]
        rmse_mm = float(best["rmse_mm"])

        if save_yaml:
            save_wrist_extrinsic_cv(
                T_link6_cam,
                method=f"charuco_{best['method'].lower()}",
                calibrated=True,
                rmse_mm=rmse_mm,
            )
            try:
                self.save_samples_json()
            except Exception:
                pass

        cmp_str = " | ".join(f"{c['method']}:{c['rmse_mm']:.2f}mm" for c in comp)
        pos_mm = best["pos_mm"]
        rpy = best["rpy_deg"]
        msg = (
            f"✓ 手眼标定成功 ({len(self.samples)} 组, 最优 {best['method']}) | "
            f"RMSE = {rmse_mm:.2f} mm (Max {best['max_mm']:.2f} mm) | "
            f"位置=({pos_mm[0]:+.1f}, {pos_mm[1]:+.1f}, {pos_mm[2]:+.1f}) mm, RPY={rpy}°\n"
            f"4 算法对比: {cmp_str}"
        )
        return True, T_link6_cam, rmse_mm, msg
