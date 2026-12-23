"""
workspace_manager.py — 腕部 D405 相机驱动的多工作区间自动发现、RANSAC 平面拟合与动态安全围栏管理

核心能力：
    1. 画面交互式拖拽框选 (create_zone_from_roi)：
       - 把腕部 D405 对齐深度图中矩形 ROI 内像素反投影到 base_link 3D 坐标；
       - 使用 RANSAC 鲁棒平面拟合精算该工作区独立台面高度 z_table_m（支持高低不同的托盘/治具）；
       - 用 5%~95% 分位数自动剔除边缘飞点，生成干净的 3D 包围盒并持久化到 workbench_sim2real.yaml。
    2. 腕部相机自动巡检与 ArUco/托盘自动发现 (detect_aruco_zones_in_frame & merge_discovered_zones)：
       - 识别视野内的 ArUco 标牌（自动按标牌中心 + 周边深度平面生成命名工作区）；
       - 也可按预置多视角巡检姿态自动扫视桌面、合并去重所有发现的工作区。
    3. 一键切换激活工作区 -> 自动联动更新 SafetyGuard 3D 安全围栏与防撞底线。
"""

from __future__ import annotations

import datetime
import math
import os
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from studio.drivers.realsense_d405 import CameraIntrinsics, unproject_roi_to_points_cam_cv


CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")

# 多视角安全俯视巡检姿态（高空安全净空，依次覆盖 正前 / 左前 / 右前 / 远端）
DEFAULT_SCAN_POSES_DEG: List[Tuple[str, List[float]]] = [
    ("正中俯视", [0.0, -72.0, -68.0, 0.0, -40.0, 0.0]),
    ("左区俯视", [28.0, -72.0, -68.0, 0.0, -40.0, 0.0]),
    ("右区俯视", [-28.0, -72.0, -68.0, 0.0, -40.0, 0.0]),
]


@dataclass
class WorkspaceZone:
    zone_id: str
    label: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_table_m: float = 0.0
    z_clearance_m: float = 0.015
    source: str = "manual_box"     # "default" | "manual_box" | "aruco" | "plane_scan"
    aruco_id: Optional[int] = None
    scan_joints_deg: List[float] = field(default_factory=lambda: [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])

    @property
    def center_xyz(self) -> List[float]:
        return [
            round(0.5 * (self.x_min + self.x_max), 4),
            round(0.5 * (self.y_min + self.y_max), 4),
            round(self.z_table_m, 4),
        ]

    @property
    def size_xy_cm(self) -> Tuple[float, float]:
        return ((self.x_max - self.x_min) * 100.0, (self.y_max - self.y_min) * 100.0)

    def to_yaml_dict(self) -> Dict[str, Any]:
        return {
            "label": self.label,
            "x_min": round(float(self.x_min), 4),
            "x_max": round(float(self.x_max), 4),
            "y_min": round(float(self.y_min), 4),
            "y_max": round(float(self.y_max), 4),
            "z_table_m": round(float(self.z_table_m), 4),
            "z_clearance_m": round(float(self.z_clearance_m), 4),
            "source": self.source,
            "aruco_id": self.aruco_id,
            "scan_joints_deg": [round(float(a), 1) for a in self.scan_joints_deg],
        }


def ransac_fit_plane(
    points_3d: np.ndarray,
    dist_thresh_m: float = 0.008,
    max_iters: int = 120,
    seed: int = 42,
) -> Tuple[np.ndarray, float, np.ndarray, float]:
    """
    RANSAC 3D 平面拟合：n·p + d = 0（保证法向量 n 朝上 nz >= 0）。
    返回 (normal_unit, d, inlier_mask, plane_z_median)。
    """
    pts = np.asarray(points_3d, dtype=np.float64)
    n_pts = len(pts)
    if n_pts < 6:
        z_med = float(np.median(pts[:, 2])) if n_pts > 0 else 0.0
        return np.array([0.0, 0.0, 1.0]), -z_med, np.ones(n_pts, dtype=bool), z_med

    rng = np.random.default_rng(seed)
    best_mask = np.ones(n_pts, dtype=bool)
    best_count = -1
    best_n = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    best_d = -float(np.median(pts[:, 2]))

    for _ in range(max_iters):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = pts[idx[0]], pts[idx[1]], pts[idx[2]]
        n = np.cross(p1 - p0, p2 - p0)
        norm = float(np.linalg.norm(n))
        if norm < 1e-7:
            continue
        n = n / norm
        if n[2] < 0:
            n = -n
        # 工作台面法向量应大致朝上（倾角 < 35°）
        if n[2] < 0.82:
            continue
        d = -float(np.dot(n, p0))
        dists = np.abs(pts @ n + d)
        mask = dists <= dist_thresh_m
        cnt = int(np.sum(mask))
        if cnt > best_count:
            best_count = cnt
            best_mask = mask
            best_n = n
            best_d = d

    # 用所有内点做一次 SVD 精拟合
    inliers = pts[best_mask]
    if len(inliers) >= 6:
        mean_p = np.mean(inliers, axis=0)
        _, _, vt = np.linalg.svd(inliers - mean_p, full_matrices=False)
        n_ref = vt[-1]
        if n_ref[2] < 0:
            n_ref = -n_ref
        if n_ref[2] >= 0.82:
            best_n = n_ref / max(1e-9, float(np.linalg.norm(n_ref)))
            best_d = -float(np.dot(best_n, mean_p))
            best_mask = np.abs(pts @ best_n + best_d) <= dist_thresh_m
            inliers = pts[best_mask] if np.any(best_mask) else inliers

    z_med = float(np.median(inliers[:, 2])) if len(inliers) > 0 else float(np.median(pts[:, 2]))
    return best_n, best_d, best_mask, z_med


def transform_points(T_4x4: np.ndarray, pts_3d: np.ndarray) -> np.ndarray:
    """将 (N, 3) 点云按 4×4 齐次矩阵变换。"""
    if pts_3d.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    R = T_4x4[:3, :3]
    t = T_4x4[:3, 3]
    return pts_3d @ R.T + t


class WorkspaceManager:
    """多工作区注册、腕部相机自动发现、切换与 YAML 持久化管理器。"""

    def __init__(self, calib_yaml: Path = CALIB_YAML_PATH) -> None:
        self.calib_yaml = Path(calib_yaml)
        self.zones: Dict[str, WorkspaceZone] = {}
        self.active_zone_id: str = "default_mat"
        self.load()

    def load(self) -> None:
        self.zones.clear()
        if self.calib_yaml.exists():
            try:
                cfg = yaml.safe_load(self.calib_yaml.read_text(encoding="utf-8")) or {}
                raw_ws = cfg.get("workspaces", {})
                if isinstance(raw_ws, dict):
                    for zid, item in raw_ws.items():
                        if not isinstance(item, dict):
                            continue
                        self.zones[str(zid)] = WorkspaceZone(
                            zone_id=str(zid),
                            label=str(item.get("label", zid)),
                            x_min=float(item.get("x_min", 0.12)),
                            x_max=float(item.get("x_max", 0.48)),
                            y_min=float(item.get("y_min", -0.24)),
                            y_max=float(item.get("y_max", 0.24)),
                            z_table_m=float(item.get("z_table_m", 0.0)),
                            z_clearance_m=float(item.get("z_clearance_m", 0.015)),
                            source=str(item.get("source", "default")),
                            aruco_id=item.get("aruco_id"),
                            scan_joints_deg=[
                                float(a) for a in item.get("scan_joints_deg", [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])
                            ][:6],
                        )
                self.active_zone_id = str(cfg.get("active_workspace", "default_mat"))
            except Exception:
                pass

        if not self.zones:
            self.zones["default_mat"] = WorkspaceZone(
                zone_id="default_mat",
                label="默认主作业垫 (Default)",
                x_min=0.12,
                x_max=0.48,
                y_min=-0.24,
                y_max=0.24,
                z_table_m=0.0,
                z_clearance_m=0.015,
                source="default",
            )
        if self.active_zone_id not in self.zones:
            self.active_zone_id = next(iter(self.zones.keys()))

    @staticmethod
    def _clone_zone(zone: WorkspaceZone) -> WorkspaceZone:
        if not isinstance(zone, WorkspaceZone):
            return zone
        return WorkspaceZone(
            zone_id=zone.zone_id,
            label=zone.label,
            x_min=zone.x_min,
            x_max=zone.x_max,
            y_min=zone.y_min,
            y_max=zone.y_max,
            z_table_m=zone.z_table_m,
            z_clearance_m=zone.z_clearance_m,
            source=zone.source,
            aruco_id=zone.aruco_id,
            scan_joints_deg=(
                list(zone.scan_joints_deg)
                if isinstance(zone.scan_joints_deg, (list, tuple))
                else zone.scan_joints_deg
            ),
        )

    def snapshot_state(self) -> Tuple[Dict[str, WorkspaceZone], str]:
        return (
            {zid: self._clone_zone(z) for zid, z in self.zones.items()},
            str(self.active_zone_id),
        )

    def restore_state(self, snapshot: Tuple[Dict[str, WorkspaceZone], str]) -> None:
        zones_snap, active_snap = snapshot
        self.zones = {zid: self._clone_zone(z) for zid, z in zones_snap.items()}
        self.active_zone_id = str(active_snap)

    def save(self, global_table_z_m: Optional[float] = None) -> None:
        cfg: Dict[str, Any] = {}
        if self.calib_yaml.exists():
            loaded = yaml.safe_load(self.calib_yaml.read_text(encoding="utf-8"))
            if loaded is None:
                cfg = {}
            elif isinstance(loaded, dict):
                cfg = loaded
            else:
                raise ValueError(f"Invalid workspace config mapping in {self.calib_yaml}")
        cfg["active_workspace"] = self.active_zone_id
        cfg["workspaces"] = {zid: z.to_yaml_dict() for zid, z in self.zones.items()}
        if global_table_z_m is not None:
            if isinstance(global_table_z_m, (bool, np.bool_)):
                raise ValueError("global_table_z_m must be a finite number")
            tz_val = float(global_table_z_m)
            if not math.isfinite(tz_val):
                raise ValueError("global_table_z_m must be a finite number")
            wb = cfg.setdefault("workbench", {})
            if wb is None:
                wb = {}
                cfg["workbench"] = wb
            elif not isinstance(wb, dict):
                raise ValueError(f"Invalid workbench config mapping in {self.calib_yaml}")
            existing_tz = wb.get("table_z_offset_m")
            if existing_tz is not None:
                if isinstance(existing_tz, (bool, np.bool_)):
                    raise ValueError(f"Invalid workbench.table_z_offset_m in {self.calib_yaml}")
                existing_val = float(existing_tz)
                if not math.isfinite(existing_val):
                    raise ValueError(f"Invalid workbench.table_z_offset_m in {self.calib_yaml}")
                tz_val = max(existing_val, tz_val)
            wb["table_z_offset_m"] = tz_val
        payload = yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False)
        self.calib_yaml.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = self.calib_yaml.with_name(
            f".{self.calib_yaml.name}.{os.getpid()}.{uuid.uuid4().hex}.tmp"
        )
        try:
            tmp_path.write_text(payload, encoding="utf-8")
            os.replace(tmp_path, self.calib_yaml)
        except Exception:
            try:
                tmp_path.unlink(missing_ok=True)
            except OSError:
                pass
            raise

    def get_active(self) -> WorkspaceZone:
        if self.active_zone_id in self.zones:
            return self.zones[self.active_zone_id]
        return next(iter(self.zones.values()))

    def set_active(self, zone_id: str, save_yaml: bool = True) -> Optional[WorkspaceZone]:
        if zone_id not in self.zones:
            return None
        snap = self.snapshot_state() if save_yaml else None
        self.active_zone_id = zone_id
        if save_yaml:
            try:
                self.save()
            except Exception:
                if snap is not None:
                    self.restore_state(snap)
                raise
        return self.zones[zone_id]

    def add_or_update(
        self,
        zone: WorkspaceZone,
        activate: bool = True,
        save_yaml: bool = True,
        global_table_z_m: Optional[float] = None,
    ) -> WorkspaceZone:
        snap = self.snapshot_state() if save_yaml else None
        cloned = self._clone_zone(zone)
        self.zones[cloned.zone_id] = cloned
        if activate:
            self.active_zone_id = cloned.zone_id
        if save_yaml:
            try:
                if global_table_z_m is not None:
                    self.save(global_table_z_m=global_table_z_m)
                else:
                    self.save()
            except Exception:
                if snap is not None:
                    self.restore_state(snap)
                raise
        return self.zones[cloned.zone_id]

    def add_or_update_many(
        self,
        zones: Sequence[WorkspaceZone],
        active_zone_id: Optional[str] = None,
        save_yaml: bool = True,
    ) -> Optional[WorkspaceZone]:
        if not zones:
            return None
        snap = self.snapshot_state()
        try:
            for zone in zones:
                cloned = self._clone_zone(zone)
                self.zones[cloned.zone_id] = cloned
            if active_zone_id is not None:
                if active_zone_id not in self.zones:
                    raise KeyError(f"Unknown active_zone_id: {active_zone_id}")
                self.active_zone_id = active_zone_id
            if save_yaml:
                self.save()
        except Exception:
            self.restore_state(snap)
            raise
        return self.zones.get(self.active_zone_id)

    def can_delete(self, zone_id: str) -> bool:
        return zone_id in self.zones and len(self.zones) > 1

    def preview_delete_next_active(self, zone_id: str) -> Optional[WorkspaceZone]:
        if not self.can_delete(zone_id):
            return None
        if self.active_zone_id != zone_id:
            return self._clone_zone(self.get_active())
        for zid, zone in self.zones.items():
            if zid != zone_id:
                return self._clone_zone(zone)
        return None

    def delete(
        self,
        zone_id: str,
        save_yaml: bool = True,
        next_active_id: Optional[str] = None,
    ) -> bool:
        if not self.can_delete(zone_id):
            return False
        snap = self.snapshot_state() if save_yaml else None
        try:
            del self.zones[zone_id]
            if self.active_zone_id == zone_id:
                if next_active_id is not None and next_active_id in self.zones:
                    self.active_zone_id = next_active_id
                else:
                    self.active_zone_id = next(iter(self.zones.keys()))
            if save_yaml:
                self.save()
        except Exception:
            if snap is not None:
                self.restore_state(snap)
            raise
        return True

    def create_zone_from_roi(
        self,
        u0: float,
        v0: float,
        u1: float,
        v1: float,
        depth_m: np.ndarray,
        intr: CameraIntrinsics,
        T_base_cam_cv: np.ndarray,
        label: Optional[str] = None,
        scan_joints_deg: Optional[Sequence[float]] = None,
        min_size_m: float = 0.06,
    ) -> Tuple[Optional[WorkspaceZone], str]:
        """
        从腕部 D405 画面拖拽的矩形框 + 对齐深度图，自动反投影并 RANSAC 拟合 3D 工作区。
        """
        pts_cam = unproject_roi_to_points_cam_cv(u0, v0, u1, v1, depth_m, intr, stride=2)
        if len(pts_cam) < 25:
            return None, f"选区内有效深度点不足 ({len(pts_cam)} 点)，请确保框选在桌面/托盘区域内！"

        pts_base = transform_points(T_base_cam_cv, pts_cam)
        normal, _, inlier_mask, z_table = ransac_fit_plane(pts_base, dist_thresh_m=0.010)
        inliers = pts_base[inlier_mask]
        if len(inliers) < 15:
            inliers = pts_base

        x_lo, x_hi = float(np.percentile(inliers[:, 0], 5)), float(np.percentile(inliers[:, 0], 95))
        y_lo, y_hi = float(np.percentile(inliers[:, 1], 5)), float(np.percentile(inliers[:, 1], 95))

        # 保证最小可用宽度，避免误点过小
        if x_hi - x_lo < min_size_m:
            cx = 0.5 * (x_lo + x_hi)
            x_lo, x_hi = cx - 0.5 * min_size_m, cx + 0.5 * min_size_m
        if y_hi - y_lo < min_size_m:
            cy = 0.5 * (y_lo + y_hi)
            y_lo, y_hi = cy - 0.5 * min_size_m, cy + 0.5 * min_size_m

        # 裁剪到机械臂物理安全可达区间
        x_lo = float(np.clip(x_lo, -0.40, 0.52))
        x_hi = float(np.clip(x_hi, -0.35, 0.54))
        y_lo = float(np.clip(y_lo, -0.45, 0.42))
        y_hi = float(np.clip(y_hi, -0.42, 0.45))

        ts = datetime.datetime.now().strftime("%H%M%S")
        idx = len(self.zones) + 1
        zone_id = f"zone_{idx}_{ts}"
        zone_label = label or f"视觉框选区 #{idx} (Z={z_table*1000:+.0f}mm)"

        zone = WorkspaceZone(
            zone_id=zone_id,
            label=zone_label,
            x_min=x_lo,
            x_max=x_hi,
            y_min=y_lo,
            y_max=y_hi,
            z_table_m=z_table,
            z_clearance_m=0.015,
            source="manual_box",
            scan_joints_deg=[float(a) for a in (scan_joints_deg or [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])][:6],
        )
        tilt_deg = float(np.rad2deg(np.arccos(np.clip(normal[2], -1.0, 1.0))))
        msg = (
            f"✓ 已创建工作区 [{zone.label}]：X=[{x_lo:+.3f},{x_hi:+.3f}]m, "
            f"Y=[{y_lo:+.3f},{y_hi:+.3f}]m, 台面 Z={z_table:+.4f}m (倾角 {tilt_deg:.1f}°, 内点 {len(inliers)})"
        )
        return zone, msg

    def detect_aruco_zones_in_frame(
        self,
        rgb: np.ndarray,
        depth_m: np.ndarray,
        intr: CameraIntrinsics,
        T_base_cam_cv: np.ndarray,
        default_half_extent_m: float = 0.09,
        scan_joints_deg: Optional[Sequence[float]] = None,
    ) -> Tuple[List[WorkspaceZone], List[Dict[str, Any]]]:
        """
        在单帧腕部 D405 RGB-D 画面中自动检测 ArUco 标牌 (DICT_4X4_50)，
        并将每个标牌及其周边深度区域转换为命名 3D 工作区。
        返回 (发现的 WorkspaceZone 列表, 画面叠加绘制信息列表)。
        """
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)
        corners, ids, _ = detector.detectMarkers(gray)

        discovered: List[WorkspaceZone] = []
        overlays: List[Dict[str, Any]] = []
        if ids is None or len(ids) == 0:
            return discovered, overlays

        h, w = depth_m.shape
        for c_arr, mid_arr in zip(corners, ids):
            mid = int(mid_arr[0])
            pts2d = c_arr.reshape(4, 2)
            u_min, v_min = float(np.min(pts2d[:, 0])), float(np.min(pts2d[:, 1]))
            u_max, v_max = float(np.max(pts2d[:, 0])), float(np.max(pts2d[:, 1]))
            # 适当外扩像素框采样周边台面深度
            pad_u = max(12.0, 0.6 * (u_max - u_min))
            pad_v = max(12.0, 0.6 * (v_max - v_min))
            pts_cam = unproject_roi_to_points_cam_cv(
                max(0.0, u_min - pad_u),
                max(0.0, v_min - pad_v),
                min(w - 1.0, u_max + pad_u),
                min(h - 1.0, v_max + pad_v),
                depth_m,
                intr,
                stride=2,
            )
            if len(pts_cam) < 12:
                continue
            pts_base = transform_points(T_base_cam_cv, pts_cam)
            _, _, inliers_m, z_table = ransac_fit_plane(pts_base, dist_thresh_m=0.010)
            inliers = pts_base[inliers_m] if np.any(inliers_m) else pts_base
            cx = float(np.median(inliers[:, 0]))
            cy = float(np.median(inliers[:, 1]))

            z_id = f"aruco_zone_{mid}"
            zone = WorkspaceZone(
                zone_id=z_id,
                label=f"ArUco 工位 #{mid} (Z={z_table*1000:+.0f}mm)",
                x_min=float(np.clip(cx - default_half_extent_m, -0.40, 0.52)),
                x_max=float(np.clip(cx + default_half_extent_m, -0.35, 0.54)),
                y_min=float(np.clip(cy - default_half_extent_m, -0.45, 0.42)),
                y_max=float(np.clip(cy + default_half_extent_m, -0.42, 0.45)),
                z_table_m=z_table,
                z_clearance_m=0.015,
                source="aruco",
                aruco_id=mid,
                scan_joints_deg=[float(a) for a in (scan_joints_deg or [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])][:6],
            )
            discovered.append(zone)
            overlays.append(
                {
                    "id": mid,
                    "corners": pts2d.tolist(),
                    "center_base": [cx, cy, z_table],
                }
            )
        return discovered, overlays

    def detect_planar_tray_zones_in_frame(
        self,
        depth_m: np.ndarray,
        intr: CameraIntrinsics,
        T_base_cam_cv: np.ndarray,
        base_table_z_m: float = 0.0,
        scan_joints_deg: Optional[Sequence[float]] = None,
    ) -> List[WorkspaceZone]:
        """
        无标牌模式：基于深度点云自动发现当前腕部 D405 视野中的有效桌面工作区（以及高于主桌面 1.2~12 cm 的托盘/工位台面）。
        """
        h, w = depth_m.shape
        margin_x, margin_y = int(w * 0.08), int(h * 0.08)
        pts_cam = unproject_roi_to_points_cam_cv(
            margin_x, margin_y, w - margin_x, h - margin_y, depth_m, intr, stride=4
        )
        if len(pts_cam) < 80:
            return []
        pts_base = transform_points(T_base_cam_cv, pts_cam)
        # 仅保留机械臂前方安全可达范围内的点
        valid = (
            (pts_base[:, 0] >= 0.08)
            & (pts_base[:, 0] <= 0.52)
            & (pts_base[:, 1] >= -0.42)
            & (pts_base[:, 1] <= 0.42)
            & (pts_base[:, 2] >= base_table_z_m - 0.08)
            & (pts_base[:, 2] <= base_table_z_m + 0.25)
        )
        pts_base = pts_base[valid]
        if len(pts_base) < 50:
            return []

        zones: List[WorkspaceZone] = []
        _, _, mask_main, z_main = ransac_fit_plane(pts_base, dist_thresh_m=0.010)
        main_pts = pts_base[mask_main]
        if len(main_pts) >= 40:
            x_lo, x_hi = float(np.percentile(main_pts[:, 0], 8)), float(np.percentile(main_pts[:, 0], 92))
            y_lo, y_hi = float(np.percentile(main_pts[:, 1], 8)), float(np.percentile(main_pts[:, 1], 92))
            if (x_hi - x_lo) >= 0.08 and (y_hi - y_lo) >= 0.08:
                cx_cm = int(round(0.5 * (x_lo + x_hi) * 100))
                cy_cm = int(round(0.5 * (y_lo + y_hi) * 100))
                zones.append(
                    WorkspaceZone(
                        zone_id=f"scan_plane_{cx_cm}_{cy_cm}",
                        label=f"巡检发现台面 ({cx_cm:+d},{cy_cm:+d}cm, Z={z_main*1000:+.0f}mm)",
                        x_min=x_lo,
                        x_max=x_hi,
                        y_min=y_lo,
                        y_max=y_hi,
                        z_table_m=z_main,
                        z_clearance_m=0.015,
                        source="plane_scan",
                        scan_joints_deg=[float(a) for a in (scan_joints_deg or [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])][:6],
                    )
                )

        # 检测高于主平面 1.5~12 cm 的抬高托盘/子工位平面
        elevated = pts_base[(~mask_main) & (pts_base[:, 2] >= z_main + 0.015) & (pts_base[:, 2] <= z_main + 0.14)]
        if len(elevated) >= 45:
            _, _, mask_tray, z_tray = ransac_fit_plane(elevated, dist_thresh_m=0.008)
            tray_pts = elevated[mask_tray]
            if len(tray_pts) >= 35:
                x_lo, x_hi = float(np.percentile(tray_pts[:, 0], 10)), float(np.percentile(tray_pts[:, 0], 90))
                y_lo, y_hi = float(np.percentile(tray_pts[:, 1], 10)), float(np.percentile(tray_pts[:, 1], 90))
                if (x_hi - x_lo) >= 0.06 and (y_hi - y_lo) >= 0.06:
                    zones.append(
                        WorkspaceZone(
                            zone_id=f"scan_tray_{int(round(z_tray*1000))}mm",
                            label=f"巡检抬高托盘区 (Z={z_tray*1000:+.0f}mm)",
                            x_min=x_lo,
                            x_max=x_hi,
                            y_min=y_lo,
                            y_max=y_hi,
                            z_table_m=z_tray,
                            z_clearance_m=0.015,
                            source="plane_scan",
                            scan_joints_deg=[float(a) for a in (scan_joints_deg or [0.0, -75.0, -65.0, 0.0, -40.0, 0.0])][:6],
                        )
                    )
        return zones

    def project_zone_to_image(
        self,
        zone: WorkspaceZone,
        intr: CameraIntrinsics,
        T_base_cam_cv: np.ndarray,
    ) -> Optional[np.ndarray]:
        """将工作区 4 个角点从 base_link 投影回 D405 相机像素坐标 (4, 2)，用于画面高亮框叠加。"""
        corners_base = np.array(
            [
                [zone.x_min, zone.y_min, zone.z_table_m],
                [zone.x_max, zone.y_min, zone.z_table_m],
                [zone.x_max, zone.y_max, zone.z_table_m],
                [zone.x_min, zone.y_max, zone.z_table_m],
            ],
            dtype=np.float64,
        )
        T_cam_base = np.linalg.inv(T_base_cam_cv)
        pts_cam = transform_points(T_cam_base, corners_base)
        if np.any(pts_cam[:, 2] <= 0.03):
            return None
        us = intr.fx * (pts_cam[:, 0] / pts_cam[:, 2]) + intr.cx
        vs = intr.fy * (pts_cam[:, 1] / pts_cam[:, 2]) + intr.cy
        return np.column_stack([us, vs])
