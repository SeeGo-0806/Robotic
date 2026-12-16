"""
capture_core/coordinate_chain.py — M2 离线 RGB-D + 位姿回放坐标链与防错门控

核心工程保证（落实 M1.3 冻结语义与 M1 评审 §5.2）：
    1. 在加载任何运动/仿真模块前，强制通过 M1 `require_profile_ready_for_capture(profile, require_depth=True)`，
       并固定用 `compute_profile_file_sha256(profile_path)` 绑定实际 YAML 快照字节；
    2. 严禁对以米为单位的 `depth_m` 二次乘原始 `raw_depth_scale_m_per_unit`，并在入口拒绝 `uint16`/整型深度图；
    3. 像素反投影严格使用 `cv2.undistortPoints` + 保留原始畸变系数（与 M1 §4 D405 反投影回归一致）；
    4. 缺深度、分辨率失配、时间错配 (`|t_cam - t_robot| > max_skew_ms`)、有效率过低时全部 fail-closed 拒止。
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

AUTO_REAL2SIM_ROOT = Path(__file__).resolve().parents[2]
PHASE1_DIR = AUTO_REAL2SIM_ROOT / "01_camera_calibration"
ROBOTIC_ROOT = AUTO_REAL2SIM_ROOT.parents[1]
for _p in (str(ROBOTIC_ROOT), str(PHASE1_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from calibration.profile_io import (
    CameraProfile,
    compute_profile_file_sha256,
    invert_transform,
    load_camera_profile,
    require_profile_ready_for_capture,
    validate_se3_matrix,
)
from cameras.base import CameraIntrinsics


@dataclass
class ReplayFrameInput:
    """单帧离线回放或采集输入（RGB-D + 机械臂法兰位姿 + 双时间戳）。"""

    frame_id: str
    depth_m: Optional[np.ndarray]          # (H, W) float32/float64 米制对齐深度，严禁 uint16
    T_base_link6: np.ndarray               # 4x4 SE(3) 法兰在 base_link 下位姿
    camera_timestamp_s: float
    robot_timestamp_s: float
    time_base: str = "unix_epoch_s"
    exposure_us: Optional[int] = None
    rgb_path: str = ""
    depth_m_path: str = ""
    rgb: Optional[np.ndarray] = None


@dataclass
class ReplayCoordinateResult:
    """离线回放坐标链校验与 3D 基座系点云聚合结果。"""

    ok: bool
    points_base_m: np.ndarray                       # (N, 3) float64, base_link 坐标系
    frame_diagnostics: List[Dict[str, Any]] = field(default_factory=list)
    failure_reasons: List[str] = field(default_factory=list)
    camera_profile_file_sha256: str = ""


def load_and_gate_camera_profile(
    profile_path: str | Path,
    *,
    require_depth: bool = True,
    max_rmse_mm: float = 10.0,
) -> Tuple[CameraProfile, str]:
    """
    M2 唯一合法入口：在加载任何运动/仿真模块前，强制校验契约 1 并计算原始快照字节 SHA-256。
    不合格配置直接抛 ValueError 退出！
    """
    p = Path(profile_path)
    profile = load_camera_profile(p)
    require_profile_ready_for_capture(profile, require_depth=require_depth, max_rmse_mm=max_rmse_mm)
    file_sha256 = compute_profile_file_sha256(p)
    return profile, file_sha256


def compute_T_base_cam_cv(profile: CameraProfile, T_base_link6: np.ndarray) -> np.ndarray:
    """计算 OpenCV 光学系相机在基座系下的位姿 `T_base_cam_cv`。"""
    if profile.extrinsics is None:
        raise ValueError("camera_profile 缺少 extrinsics")
    T_bg = validate_se3_matrix(T_base_link6, name="T_base_link6")
    T_pc = validate_se3_matrix(profile.extrinsics.T_parent_cam_cv, name="T_parent_cam_cv")
    if profile.extrinsics.mount_mode == "eye_in_hand":
        return T_bg @ T_pc
    return T_pc.copy()


def transform_points_3d(T: np.ndarray, pts_3d: np.ndarray) -> np.ndarray:
    """将 (N, 3) 3D 点集经 4x4 刚体变换 T 映射到目标系。"""
    if pts_3d.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    return (np.asarray(pts_3d, dtype=np.float64) @ T[:3, :3].T) + T[:3, 3]


def deproject_depth_m_to_cam_cv(
    depth_m: np.ndarray,
    intrinsics: CameraIntrinsics,
    valid_range_m: Sequence[float] = (0.05, 2.50),
    *,
    stride: int = 2,
    roi_frac: Tuple[float, float, float, float] = (0.0, 0.0, 1.0, 1.0),
) -> np.ndarray:
    """
    将已对齐、米制的 `depth_m` (float32/float64) 反投影到 OpenCV 相机光学系 (+X右,+Y下,+Z前)。
    严格使用 `cv2.undistortPoints` 保留原始畸变系数，绝不对 `depth_m` 二次乘 raw_depth_scale！
    """
    if not isinstance(depth_m, np.ndarray) or depth_m.ndim != 2:
        raise ValueError("depth_m 必须为 2D ndarray")
    if not np.issubdtype(depth_m.dtype, np.floating):
        raise ValueError(f"depth_m 必须为浮点米制深度 (float32/float64)，禁止传入原始整型 {depth_m.dtype}")

    h, w = int(depth_m.shape[0]), int(depth_m.shape[1])
    if w != intrinsics.width or h != intrinsics.height:
        raise ValueError(f"depth_m 分辨率 ({w}x{h}) 与内参 ({intrinsics.width}x{intrinsics.height}) 不一致")

    dmin, dmax = float(valid_range_m[0]), float(valid_range_m[1])
    step = max(1, int(stride))
    x0 = int(np.clip(round(w * roi_frac[0]), 0, w - 1))
    y0 = int(np.clip(round(h * roi_frac[1]), 0, h - 1))
    x1 = int(np.clip(round(w * roi_frac[2]), x0 + 1, w))
    y1 = int(np.clip(round(h * roi_frac[3]), y0 + 1, h))

    sub = depth_m[y0:y1:step, x0:x1:step]
    vs, us = np.mgrid[y0:y1:step, x0:x1:step]
    mask = np.isfinite(sub) & (sub >= dmin) & (sub <= dmax)
    if not np.any(mask):
        return np.empty((0, 3), dtype=np.float64)

    z = sub[mask].astype(np.float64)
    uv = np.column_stack([us[mask].astype(np.float64), vs[mask].astype(np.float64)]).reshape(-1, 1, 2)
    K = intrinsics.to_matrix()
    dist = intrinsics.to_dist_coeffs()
    norm_xy = cv2.undistortPoints(uv, K, dist).reshape(-1, 2)

    x = norm_xy[:, 0] * z
    y = norm_xy[:, 1] * z
    return np.column_stack([x, y, z])


def validate_replay_frame(
    frame: ReplayFrameInput,
    profile: CameraProfile,
    *,
    max_timestamp_skew_ms: float = 50.0,
    min_valid_depth_ratio: float = 0.15,
) -> Tuple[bool, List[str], Dict[str, Any]]:
    """逐帧强校验：缺深度、整型未缩放深度、分辨率失配、时间错配、非法位姿与有效率过低均拒止。"""
    errors: List[str] = []
    diag: Dict[str, Any] = {
        "frame_id": frame.frame_id,
        "time_base": frame.time_base,
        "exposure_us": frame.exposure_us,
    }

    if not math.isfinite(frame.camera_timestamp_s) or not math.isfinite(frame.robot_timestamp_s):
        errors.append("时间戳包含 NaN/Inf")
    else:
        skew_ms = abs(float(frame.camera_timestamp_s) - float(frame.robot_timestamp_s)) * 1000.0
        diag["timestamp_skew_ms"] = round(skew_ms, 3)
        if skew_ms > max_timestamp_skew_ms:
            errors.append(f"相机与机械臂时间错配 ({skew_ms:.2f} ms > {max_timestamp_skew_ms:.1f} ms)")

    try:
        validate_se3_matrix(frame.T_base_link6, name=f"frame[{frame.frame_id}].T_base_link6")
    except Exception as exc:
        errors.append(f"法兰位姿无效: {exc}")

    if frame.depth_m is None:
        errors.append("缺少深度图 depth_m (None)")
        return False, errors, diag

    if not isinstance(frame.depth_m, np.ndarray) or frame.depth_m.ndim != 2:
        errors.append("depth_m 不是二维数组")
        return False, errors, diag

    if not np.issubdtype(frame.depth_m.dtype, np.floating):
        errors.append(f"depth_m dtype={frame.depth_m.dtype} 非浮点米制（禁止传入原始 uint16 避免缩放错误）")
        return False, errors, diag

    h, w = int(frame.depth_m.shape[0]), int(frame.depth_m.shape[1])
    if w != profile.intrinsics.width or h != profile.intrinsics.height:
        errors.append(f"depth_m 分辨率 ({w}x{h}) 与内参 ({profile.intrinsics.width}x{profile.intrinsics.height}) 不一致")
        return False, errors, diag

    vr = (profile.depth or {}).get("valid_range_m") or [0.05, 2.50]
    dmin, dmax = float(vr[0]), float(vr[1])
    valid_mask = np.isfinite(frame.depth_m) & (frame.depth_m >= dmin) & (frame.depth_m <= dmax)
    valid_ratio = float(np.mean(valid_mask))
    diag["depth_valid_ratio"] = round(valid_ratio, 4)
    if valid_ratio < min_valid_depth_ratio:
        errors.append(f"深度有效率过低 ({valid_ratio:.1%} < {min_valid_depth_ratio:.1%})")

    return len(errors) == 0, errors, diag


def replay_rgbd_frames_to_base_points(
    frames: Sequence[ReplayFrameInput],
    profile: CameraProfile,
    *,
    profile_file_sha256: str = "",
    max_timestamp_skew_ms: float = 50.0,
    min_valid_depth_ratio: float = 0.15,
    stride: int = 3,
    roi_frac: Tuple[float, float, float, float] = (0.05, 0.05, 0.95, 0.95),
) -> ReplayCoordinateResult:
    """将一组离线回放 RGB-D 帧通过完整坐标链映射到 `base_link` 点云；存在任意致命错误时 fail-closed 拒止。"""
    if not frames:
        return ReplayCoordinateResult(
            ok=False,
            points_base_m=np.empty((0, 3), dtype=np.float64),
            failure_reasons=["离线回放输入帧列表为空"],
            camera_profile_file_sha256=profile_file_sha256,
        )

    vr = (profile.depth or {}).get("valid_range_m") or [0.05, 2.50]
    all_pts: List[np.ndarray] = []
    diags: List[Dict[str, Any]] = []
    failures: List[str] = []

    for frame in frames:
        ok, errs, diag = validate_replay_frame(
            frame,
            profile,
            max_timestamp_skew_ms=max_timestamp_skew_ms,
            min_valid_depth_ratio=min_valid_depth_ratio,
        )
        diag["ok"] = ok
        diag["errors"] = errs
        if not ok:
            failures.extend(f"[{frame.frame_id}] {e}" for e in errs)
            diags.append(diag)
            continue

        assert frame.depth_m is not None
        pts_cam = deproject_depth_m_to_cam_cv(
            frame.depth_m,
            profile.intrinsics,
            valid_range_m=vr,
            stride=stride,
            roi_frac=roi_frac,
        )
        T_base_cam = compute_T_base_cam_cv(profile, frame.T_base_link6)
        pts_base = transform_points_3d(T_base_cam, pts_cam)
        diag["points_base_count"] = int(len(pts_base))
        diag["T_base_cam_cv"] = [[round(float(v), 6) for v in row] for row in T_base_cam]
        diags.append(diag)
        if len(pts_base) > 0:
            all_pts.append(pts_base)

    if failures or not all_pts:
        if not all_pts and not failures:
            failures.append("回放反投影后未得到任何有效三维点")
        return ReplayCoordinateResult(
            ok=False,
            points_base_m=np.empty((0, 3), dtype=np.float64),
            frame_diagnostics=diags,
            failure_reasons=failures,
            camera_profile_file_sha256=profile_file_sha256,
        )

    merged = np.vstack(all_pts)
    return ReplayCoordinateResult(
        ok=True,
        points_base_m=merged,
        frame_diagnostics=diags,
        failure_reasons=[],
        camera_profile_file_sha256=profile_file_sha256,
    )


def generate_synthetic_tabletop_replay_frame(
    profile: CameraProfile,
    T_base_link6: np.ndarray,
    *,
    table_z_m: float = 0.0,
    table_tilt_x_deg: float = 0.0,
    object_center_xy: Optional[Tuple[float, float]] = (0.30, 0.0),
    object_size_xyz: Tuple[float, float, float] = (0.05, 0.05, 0.06),
    frame_id: str = "synth_replay_00",
    timestamp_s: float = 1765860000.0,
    robot_skew_ms: float = 2.0,
    noise_sigma_m: float = 0.0005,
    seed: int = 42,
) -> ReplayFrameInput:
    """
    用精确光线求交合成一张带真实畸变模型的桌面 (+可选中心待抓方块) 浮点米制深度图，
    专用于 M2 离线坐标链与 RANSAC 桌面拟合回归验证（支持模拟任意倾斜桌面与噪声）。
    """
    intr = profile.intrinsics
    w, h = intr.width, intr.height
    K = intr.to_matrix()
    dist = intr.to_dist_coeffs()

    # 预先用 OpenCV undistortPoints 求每个像素在相机系下的归一化射线方向
    vs, us = np.mgrid[0:h, 0:w]
    uv = np.stack([us.astype(np.float64), vs.astype(np.float64)], axis=-1).reshape(-1, 1, 2)
    norm_xy = cv2.undistortPoints(uv, K, dist).reshape(h, w, 2)
    rays_cam = np.concatenate([norm_xy, np.ones((h, w, 1), dtype=np.float64)], axis=-1)

    T_base_cam = compute_T_base_cam_cv(profile, T_base_link6)
    R_bc = T_base_cam[:3, :3]
    cam_pos = T_base_cam[:3, 3]

    # 基座系下射线方向 (H, W, 3)
    rays_base = np.einsum("ij,hwj->hwi", R_bc, rays_cam)

    # 构造带可选倾角的桌面平面：n · (p - p0) = 0，过点 (0.30, 0, table_z_m)
    tilt_rad = math.radians(float(table_tilt_x_deg))
    plane_n = np.array([math.sin(tilt_rad), 0.0, math.cos(tilt_rad)], dtype=np.float64)
    plane_p0 = np.array([0.30, 0.0, float(table_z_m)], dtype=np.float64)

    denom = np.einsum("hwi,i->hw", rays_base, plane_n)
    num = float(np.dot(plane_p0 - cam_pos, plane_n))
    depth_m = np.zeros((h, w), dtype=np.float32)

    valid_hit = denom < -1e-6
    t_hit = np.zeros((h, w), dtype=np.float64)
    t_hit[valid_hit] = num / denom[valid_hit]
    hit_ok = valid_hit & (t_hit > 0.06) & (t_hit < 2.2)
    depth_m[hit_ok] = t_hit[hit_ok].astype(np.float32)

    # 可选：在桌面上方放置一个小方块顶面（模拟待抓物体干扰，检验 RANSAC 抗离群能力）
    if object_center_xy is not None:
        ox, oy = float(object_center_xy[0]), float(object_center_xy[1])
        sx, sy, sz = (float(object_size_xyz[0]), float(object_size_xyz[1]), float(object_size_xyz[2]))
        z_top = float(table_z_m) + sz
        top_denom = rays_base[:, :, 2]
        top_valid = top_denom < -1e-6
        t_top = np.zeros((h, w), dtype=np.float64)
        t_top[top_valid] = (z_top - cam_pos[2]) / top_denom[top_valid]
        px = cam_pos[0] + t_top * rays_base[:, :, 0]
        py = cam_pos[1] + t_top * rays_base[:, :, 1]
        in_box = (
            top_valid
            & (t_top > 0.06)
            & (t_top < 2.2)
            & (np.abs(px - ox) <= sx * 0.5)
            & (np.abs(py - oy) <= sy * 0.5)
        )
        closer = in_box & ((depth_m <= 0.0) | (t_top < depth_m))
        depth_m[closer] = t_top[closer].astype(np.float32)

    if noise_sigma_m > 0.0:
        rng = np.random.default_rng(seed)
        nz = depth_m > 0.0
        depth_m[nz] += rng.normal(0.0, noise_sigma_m, size=int(np.sum(nz))).astype(np.float32)

    return ReplayFrameInput(
        frame_id=frame_id,
        depth_m=depth_m,
        T_base_link6=np.asarray(T_base_link6, dtype=np.float64),
        camera_timestamp_s=float(timestamp_s),
        robot_timestamp_s=float(timestamp_s) + float(robot_skew_ms) / 1000.0,
        time_base="unix_epoch_s",
        exposure_us=8500,
    )
