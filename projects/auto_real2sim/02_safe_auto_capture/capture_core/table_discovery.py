"""
capture_core/table_discovery.py — 确定性 RANSAC 桌面平面拟合与安全工作边界发现（M2.1 升级版）

M2.1 加固（落实 M2 复审 §3）：
    1. 与 `workspace_fence` 求交后严格校验交集非空且尺寸 >= `min_safe_span_m`（默认 0.04 m），
       完全位于围栏外的桌面返回 `ok=False` 并阻断规划；
    2. 完整导出倾斜桌面平面方程（`plane_point_m`、`plane_normal`、`plane_d`）以及覆盖安全工作区
       四角的最高点保守高度 `table_z_max_in_bounds_m`，避免 5° 倾斜桌面高边被水平中位面低估；
    3. 提供 `check_target_inside_safe_bounds()`，强制要求巡拍目标位于安全交集内。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class TableDiscoveryConfig:
    min_valid_points: int = 200
    ransac_dist_thresh_m: float = 0.006
    ransac_iters: int = 250
    min_plane_inlier_ratio: float = 0.35
    max_table_tilt_deg: float = 6.0
    table_z_bounds_m: Tuple[float, float] = (-0.08, 0.12)
    min_safe_span_m: float = 0.04
    seed: int = 42


@dataclass
class TableDiscoveryResult:
    ok: bool
    z_table_m: Optional[float] = None
    plane_point_m: Optional[Tuple[float, float, float]] = None
    plane_normal: Optional[Tuple[float, float, float]] = None
    plane_d: Optional[float] = None
    table_z_min_in_bounds_m: Optional[float] = None
    table_z_max_in_bounds_m: Optional[float] = None
    tilt_deg: Optional[float] = None
    inlier_count: int = 0
    total_points: int = 0
    inlier_ratio: float = 0.0
    observed_bounds_xy: Optional[Dict[str, float]] = None
    safe_work_bounds_xy: Optional[Dict[str, float]] = None
    failure_reason: str = ""
    source: str = "depth_ransac"

    def plane_z_at_xy(self, x: float, y: float) -> float:
        """按完整平面方程 n_x x + n_y y + n_z z + d = 0 计算任意 (x, y) 处的桌面高度 Z。"""
        if self.plane_normal is None or self.plane_d is None:
            if self.z_table_m is None:
                raise ValueError("桌面平面方程未初始化")
            return float(self.z_table_m)
        nx, ny, nz = self.plane_normal
        if abs(nz) < 1e-6:
            raise ValueError("桌面法向 Z 分量过小，无法求 Z(x, y)")
        return float(-(nx * float(x) + ny * float(y) + float(self.plane_d)) / nz)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "ok": bool(self.ok),
            "source": self.source,
            "z_table_m": round(float(self.z_table_m), 5) if self.z_table_m is not None else None,
            "plane_point_m": [round(float(v), 5) for v in self.plane_point_m] if self.plane_point_m else None,
            "plane_normal": [round(float(v), 6) for v in self.plane_normal] if self.plane_normal else None,
            "plane_d": round(float(self.plane_d), 6) if self.plane_d is not None else None,
            "table_z_min_in_bounds_m": (
                round(float(self.table_z_min_in_bounds_m), 5) if self.table_z_min_in_bounds_m is not None else None
            ),
            "table_z_max_in_bounds_m": (
                round(float(self.table_z_max_in_bounds_m), 5) if self.table_z_max_in_bounds_m is not None else None
            ),
            "tilt_deg": round(float(self.tilt_deg), 3) if self.tilt_deg is not None else None,
            "inlier_count": int(self.inlier_count),
            "total_points": int(self.total_points),
            "inlier_ratio": round(float(self.inlier_ratio), 4),
            "observed_bounds_xy": self.observed_bounds_xy,
            "safe_work_bounds_xy": self.safe_work_bounds_xy,
            "failure_reason": self.failure_reason,
        }


def check_target_inside_safe_bounds(
    target_xy_m: Tuple[float, float],
    table_res: TableDiscoveryResult,
    *,
    margin_m: float = 0.0,
) -> Tuple[bool, str]:
    """核验目标中心 (x, y) 严格位于非空 `safe_work_bounds_xy` 内。"""
    if not table_res.ok or not isinstance(table_res.safe_work_bounds_xy, dict):
        return False, "桌面发现未通过或缺少有效 safe_work_bounds_xy"
    b = table_res.safe_work_bounds_xy
    tx, ty = float(target_xy_m[0]), float(target_xy_m[1])
    x0, x1 = float(b["x_min_m"]) + margin_m, float(b["x_max_m"]) - margin_m
    y0, y1 = float(b["y_min_m"]) + margin_m, float(b["y_max_m"]) - margin_m
    if x0 > x1 or y0 > y1:
        return False, f"安全工作区尺寸不足以容纳边距 {margin_m:.3f}m: {b}"
    if not (x0 <= tx <= x1 and y0 <= ty <= y1):
        return (
            False,
            f"目标中心 ({tx:+.3f}, {ty:+.3f}) 越出安全桌面边界 X[{x0:+.3f},{x1:+.3f}] Y[{y0:+.3f},{y1:+.3f}]",
        )
    return True, ""


def discover_table_plane(
    pts_base_m: np.ndarray,
    cfg: TableDiscoveryConfig = TableDiscoveryConfig(),
    *,
    workspace_fence: Optional[Dict[str, Any]] = None,
) -> TableDiscoveryResult:
    """基于固定种子的确定性 RANSAC + SVD 精修桌面平面拟合（含倾斜平面方程与围栏交集校验）。"""
    pts = np.asarray(pts_base_m, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        return TableDiscoveryResult(ok=False, failure_reason=f"点云形状无效: {pts.shape}")

    finite_mask = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite_mask]
    n_pts = int(len(pts))
    if n_pts < cfg.min_valid_points:
        return TableDiscoveryResult(
            ok=False,
            total_points=n_pts,
            failure_reason=f"有效桌面候选点数不足 ({n_pts} < {cfg.min_valid_points})",
        )

    rng = np.random.default_rng(cfg.seed)
    best_inliers: Optional[np.ndarray] = None
    best_count = 0

    for _ in range(max(20, int(cfg.ransac_iters))):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = pts[idx[0]], pts[idx[1]], pts[idx[2]]
        normal = np.cross(p1 - p0, p2 - p0)
        norm_len = float(np.linalg.norm(normal))
        if norm_len < 1e-8:
            continue
        normal /= norm_len
        if normal[2] < 0.0:
            normal = -normal
        d = -float(np.dot(normal, p0))
        dists = np.abs(pts @ normal + d)
        inliers = dists <= cfg.ransac_dist_thresh_m
        cnt = int(np.sum(inliers))
        if cnt > best_count:
            best_count = cnt
            best_inliers = inliers

    if best_inliers is None or best_count < max(30, cfg.min_valid_points // 4):
        return TableDiscoveryResult(
            ok=False,
            total_points=n_pts,
            inlier_count=best_count,
            inlier_ratio=best_count / max(1, n_pts),
            failure_reason=f"RANSAC 未找到可靠平面（最佳内点数 {best_count}/{n_pts}）",
        )

    inlier_pts = pts[best_inliers]
    centroid = np.mean(inlier_pts, axis=0)
    centered = inlier_pts - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1, :]
    if normal[2] < 0.0:
        normal = -normal
    normal = normal / max(1e-12, float(np.linalg.norm(normal)))

    d_refined = -float(np.dot(normal, centroid))
    final_inliers = np.abs(pts @ normal + d_refined) <= cfg.ransac_dist_thresh_m
    final_count = int(np.sum(final_inliers))
    inlier_ratio = final_count / max(1, n_pts)
    inlier_pts = pts[final_inliers]

    tilt_deg = float(np.rad2deg(np.arccos(np.clip(normal[2], -1.0, 1.0))))
    z_table_m = float(np.median(inlier_pts[:, 2]))

    obs_bounds = {
        "x_min_m": round(float(np.percentile(inlier_pts[:, 0], 5.0)), 4),
        "x_max_m": round(float(np.percentile(inlier_pts[:, 0], 95.0)), 4),
        "y_min_m": round(float(np.percentile(inlier_pts[:, 1], 5.0)), 4),
        "y_max_m": round(float(np.percentile(inlier_pts[:, 1], 95.0)), 4),
    }

    safe_bounds = dict(obs_bounds)
    if isinstance(workspace_fence, dict):
        safe_bounds = {
            "x_min_m": round(max(obs_bounds["x_min_m"], float(workspace_fence["x_min_m"])), 4),
            "x_max_m": round(min(obs_bounds["x_max_m"], float(workspace_fence["x_max_m"])), 4),
            "y_min_m": round(max(obs_bounds["y_min_m"], float(workspace_fence["y_min_m"])), 4),
            "y_max_m": round(min(obs_bounds["y_max_m"], float(workspace_fence["y_max_m"])), 4),
        }

    # 计算覆盖有效区域的最高/最低桌面 Z（应对倾斜桌面高边！）
    corners_xy = [
        (safe_bounds["x_min_m"], safe_bounds["y_min_m"]),
        (safe_bounds["x_min_m"], safe_bounds["y_max_m"]),
        (safe_bounds["x_max_m"], safe_bounds["y_min_m"]),
        (safe_bounds["x_max_m"], safe_bounds["y_max_m"]),
    ]
    z_corners = [
        float(-(normal[0] * cx + normal[1] * cy + d_refined) / max(1e-6, float(normal[2])))
        for cx, cy in corners_xy
    ]
    z_min_bounds = min(z_corners)
    z_max_bounds = max(z_corners)

    base_kwargs = dict(
        z_table_m=z_table_m,
        plane_point_m=(float(centroid[0]), float(centroid[1]), float(centroid[2])),
        plane_normal=(float(normal[0]), float(normal[1]), float(normal[2])),
        plane_d=d_refined,
        table_z_min_in_bounds_m=z_min_bounds,
        table_z_max_in_bounds_m=z_max_bounds,
        tilt_deg=tilt_deg,
        inlier_count=final_count,
        total_points=n_pts,
        inlier_ratio=inlier_ratio,
        observed_bounds_xy=obs_bounds,
        safe_work_bounds_xy=safe_bounds,
    )

    # 1. 非空安全交集检验（绝不允许 x_min >= x_max 或 y_min >= y_max 通过！）
    dx_safe = safe_bounds["x_max_m"] - safe_bounds["x_min_m"]
    dy_safe = safe_bounds["y_max_m"] - safe_bounds["y_min_m"]
    if dx_safe < cfg.min_safe_span_m or dy_safe < cfg.min_safe_span_m:
        return TableDiscoveryResult(
            ok=False,
            **base_kwargs,
            failure_reason=(
                f"观测桌面与工作空间围栏交集为空或过小："
                f"safe_work_bounds_xy={safe_bounds} (dx={dx_safe:.4f}m, dy={dy_safe:.4f}m < {cfg.min_safe_span_m:.3f}m)"
            ),
        )

    # 2. 内点比例检验
    if inlier_ratio < cfg.min_plane_inlier_ratio:
        return TableDiscoveryResult(
            ok=False,
            **base_kwargs,
            failure_reason=f"桌面平面内点比例不足 ({inlier_ratio:.1%} < {cfg.min_plane_inlier_ratio:.1%})",
        )

    # 3. 倾角检验
    if tilt_deg > cfg.max_table_tilt_deg:
        return TableDiscoveryResult(
            ok=False,
            **base_kwargs,
            failure_reason=f"拟合平面倾角异常 ({tilt_deg:.2f}° > {cfg.max_table_tilt_deg:.1f}°)，疑似未对准水平桌面",
        )

    # 4. 高度物理合理区间检验（同时核查中位与高边）
    z_lo, z_hi = float(cfg.table_z_bounds_m[0]), float(cfg.table_z_bounds_m[1])
    if not (z_lo <= z_table_m <= z_hi) or z_max_bounds > z_hi + 0.03:
        return TableDiscoveryResult(
            ok=False,
            **base_kwargs,
            failure_reason=(
                f"拟合桌面高度 Z_med={z_table_m:+.4f} m / Z_max={z_max_bounds:+.4f} m "
                f"超出物理合理区间 [{z_lo:+.3f}, {z_hi:+.3f}] m"
            ),
        )

    return TableDiscoveryResult(ok=True, **base_kwargs, failure_reason="")
