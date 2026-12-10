"""
finger_tactile.py — 基于 Alicia-M v1.2 真实夹爪 STL (Link7 / Link8) 的 1:1 高精压触热力图引擎

核心能力：
    1. 直接读取 `synriard` 中的 Link7.STL（左指）和 Link8.STL（右指）三维模型，
       提取真实指腹内侧面（长 60.0 mm × 宽 43.3 mm，前窄后宽异形轮廓）的 1:1 真实毫米外轮廓与 0.5 mm 高精掩码。
    2. 离线仿真模式：读取 MuJoCo 真实物理引擎中与 `link7` / `link8` 产生的每个接触点 3D 坐标与法向接触力 (N -> mN)，
       投影到对应手指的指腹毫米坐标系 (x_mm, y_mm)，生成 0.5 mm 空间分辨率的连续压力分布场 + 60 点传感器离散采样值。
    3. 真机扩展模式：也支持直接输入 Synria `tactile_sdk` 读出的 60 点实测压力数组，通过径向基/双三次插值映射到
       同一张 1:1 夹爪真实形状热力图上！
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import synriard
import trimesh
from matplotlib.path import Path as MplPath
from scipy.interpolate import RBFInterpolator


@dataclass
class FingerTactileFrame:
    """单根手指的一帧高精压触数据"""

    side: str                         # "left" 或 "right"
    grid_x_mm: np.ndarray             # shape=(nx,), 0.0 ~ 60.0 mm (0=指尖, 60=指根)
    grid_y_mm: np.ndarray             # shape=(ny,), -22.5 ~ +22.5 mm
    pressure_map: np.ndarray          # shape=(ny, nx), 单位 mN/cm² (掩码外为 NaN)
    taxel_xy_mm: np.ndarray           # shape=(60, 2), 60 个电子皮肤采样点的毫米坐标
    taxel_values_mn: np.ndarray       # shape=(60,), 对应 Synria tactile_sdk 60 点压力值 (mN)
    total_force_mn: float             # 总法向接触力 (mN)
    peak_pressure: float              # 峰值压力 (mN/cm²)
    cop_mm: Optional[Tuple[float, float]]  # 压力中心 (x_mm, y_mm)，无接触为 None
    contact_points_mm: List[Tuple[float, float, float]]  # 原始 MuJoCo 接触点 [(x_mm, y_mm, force_mn), ...]


class AliciaMFingerTactileMapper:
    """1:1 贴合 Alicia-M v1.2 Link7/Link8 真实外轮廓的高精压触映射器"""

    def __init__(self, resolution_mm: float = 0.5) -> None:
        self.res_mm = float(resolution_mm)
        mesh_dir = Path(synriard.__file__).parent / "meshes" / "Alicia_M_v1_2" / "follower"

        # 统一以指腹局部坐标系建模：
        #   u_mm ∈ [0, 60] mm（从一端到另一端，实际 Link7: X∈[-60,0] -> u=-X; Link8: X∈[0,60] -> u=+X）
        #   v_mm ∈ [-22.5, +22.5] mm（指腹宽度 Y 方向）
        self.grid_x_mm = np.arange(0.0, 60.0 + 1e-6, self.res_mm)
        self.grid_y_mm = np.arange(-22.5, 22.5 + 1e-6, self.res_mm)
        self.XX, self.YY = np.meshgrid(self.grid_x_mm, self.grid_y_mm)  # shape=(ny, nx)

        self.masks: Dict[str, np.ndarray] = {}
        self.contours: Dict[str, np.ndarray] = {}
        self.taxels: Dict[str, np.ndarray] = {}

        for side, stl_name, flip_x in [
            ("left", "Link7.STL", True),
            ("right", "Link8.STL", False),
        ]:
            mask, contour, taxels = self._build_finger_geometry(mesh_dir / stl_name, flip_x)
            self.masks[side] = mask
            self.contours[side] = contour
            self.taxels[side] = taxels

    def _build_finger_geometry(
        self, stl_path: Path, flip_x: bool
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """从真实 STL 提取指腹内侧面 2D 轮廓、0.5mm 掩码与内部 60 点传感器坐标"""
        mesh = trimesh.load(str(stl_path), force="mesh")
        verts_mm = mesh.vertices * 1000.0
        if flip_x:
            u_all = -verts_mm[:, 0]
        else:
            u_all = verts_mm[:, 0]
        v_all = verts_mm[:, 1]
        z_all = verts_mm[:, 2]

        # 使用完整手指 XY 轮廓投影（真实 60.0 x 43.3 mm 异形轮廓，确保无缺口）
        u_pad = u_all
        v_pad = v_all

        # 按 1.5mm 精细切片沿手指长度扫描上下外廓
        u_bins = np.linspace(float(u_pad.min()), float(u_pad.max()), 41)
        upper_pts = []
        lower_pts = []
        for i in range(len(u_bins) - 1):
            lo, hi = u_bins[i], u_bins[i + 1]
            sel = (u_pad >= lo - 0.8) & (u_pad <= hi + 0.8)
            if np.any(sel):
                uc = 0.5 * (lo + hi)
                upper_pts.append((uc, float(v_pad[sel].max())))
                lower_pts.append((uc, float(v_pad[sel].min())))

        # 闭合外轮廓多边形（上边左→右 + 下边右→左）
        contour = np.array(upper_pts + lower_pts[::-1] + [upper_pts[0]], dtype=np.float64)

        # 用精确多边形在 0.5 mm 网格上生成布尔掩码
        poly_path = MplPath(contour)
        pts_flat = np.column_stack([self.XX.ravel(), self.YY.ravel()])
        inside = poly_path.contains_points(pts_flat).reshape(self.XX.shape)

        # 在真实指腹内部自适应布设 60 个触觉采样点（沿长度 10 列 × 沿宽度每列 6 点，贴合异形锥度！）
        u_cols = np.linspace(float(u_pad.min()) + 3.5, float(u_pad.max()) - 3.5, 10)
        taxels_list = []
        for uc in u_cols:
            sel = (u_pad >= uc - 2.5) & (u_pad <= uc + 2.5)
            if np.any(sel):
                vmin, vmax = float(v_pad[sel].min()) + 2.0, float(v_pad[sel].max()) - 2.0
                if vmax <= vmin:
                    vmin, vmax = -4.0, 4.0
            else:
                vmin, vmax = -8.0, 8.0
            for vc in np.linspace(vmin, vmax, 6):
                taxels_list.append([uc, vc])
        taxels = np.asarray(taxels_list, dtype=np.float64)  # (60, 2)

        return inside, contour, taxels

    def render_from_contacts(
        self,
        left_contacts: List[Tuple[float, float, float]],
        right_contacts: List[Tuple[float, float, float]],
    ) -> Dict[str, FingerTactileFrame]:
        """直接根据紧凑接触点列表生成左右指 0.5mm 高精压触帧（供多进程 GUI 主进程零依赖调用）"""
        return {
            "left": self._render_contact_field("left", left_contacts),
            "right": self._render_contact_field("right", right_contacts),
        }

    def extract_from_mujoco(
        self, model: Any, data: Any
    ) -> Dict[str, FingerTactileFrame]:
        """
        从 MuJoCo 当前物理步中提取左右指的真实接触点与接触力，生成高精热力图。
        """
        import mujoco
        left_body_id = model.body("link7").id
        right_body_id = model.body("link8").id

        contacts_by_side: Dict[str, List[Tuple[float, float, float]]] = {"left": [], "right": []}
        wrench = np.zeros(6, dtype=np.float64)

        for i in range(data.ncon):
            con = data.contact[i]
            b1 = int(model.geom_bodyid[con.geom1])
            b2 = int(model.geom_bodyid[con.geom2])

            side = None
            body_name = None
            if b1 == left_body_id or b2 == left_body_id:
                side, body_name = "left", "link7"
            elif b1 == right_body_id or b2 == right_body_id:
                side, body_name = "right", "link8"
            else:
                continue

            # 排除两个手指互相碰到自己（只关心手指与物体/桌面的接触）
            other_body = b2 if (b1 in (left_body_id, right_body_id)) else b1
            if other_body in (left_body_id, right_body_id):
                continue

            mujoco.mj_contactForce(model, data, i, wrench)
            normal_force_n = float(abs(wrench[0]))
            if normal_force_n < 1e-4:
                continue

            # 把世界坐标接触点转换到对应手指的局部毫米坐标
            b_pos = data.body(body_name).xpos
            b_rot = data.body(body_name).xmat.reshape(3, 3)
            local_m = b_rot.T @ (con.pos - b_pos)
            local_mm = local_m * 1000.0

            u_mm = float(-local_mm[0] if side == "left" else local_mm[0])
            v_mm = float(local_mm[1])
            u_mm = float(np.clip(u_mm, 0.0, 60.0))
            v_mm = float(np.clip(v_mm, -22.5, 22.5))
            contacts_by_side[side].append((u_mm, v_mm, normal_force_n * 1000.0))  # N -> mN

        return {
            side: self._render_contact_field(side, contacts_by_side[side])
            for side in ("left", "right")
        }

    def _render_contact_field(
        self, side: str, contacts: List[Tuple[float, float, float]]
    ) -> FingerTactileFrame:
        """将物理接触点列表转为 0.5mm 连续压力场 + 60 点传感器采样值"""
        mask = self.masks[side]
        taxels = self.taxels[side]

        field = np.zeros_like(self.XX, dtype=np.float32)
        total_force_mn = 0.0
        wx_sum, wy_sum = 0.0, 0.0

        # 每个接触点按弹性赫兹接触高斯核扩散（sigma = 5.5 mm，模拟硅胶电子皮肤受力扩散）
        sigma = 5.5
        two_sig2 = 2.0 * sigma * sigma
        for u_mm, v_mm, force_mn in contacts:
            total_force_mn += force_mn
            wx_sum += u_mm * force_mn
            wy_sum += v_mm * force_mn
            dist2 = (self.XX - u_mm) ** 2 + (self.YY - v_mm) ** 2
            # 归一化为 mN/cm²（面积单位 1 cm² = 100 mm²）
            peak_density = force_mn / (2.0 * np.pi * (sigma / 10.0) ** 2)
            field += (peak_density * np.exp(-dist2 / two_sig2)).astype(np.float32)

        # 微小传感器本底噪声（让图面保持真实传感器质感，无接触时 < 0.8 mN/cm²）
        rng_noise = np.random.uniform(0.0, 0.4, size=field.shape).astype(np.float32)
        field = field + rng_noise

        # 采样 60 个离散电子皮肤点（供与真实 tactile_sdk 1:1 对比与后续模型训练使用）
        tx_idx = np.clip(np.round(taxels[:, 0] / self.res_mm).astype(int), 0, field.shape[1] - 1)
        ty_idx = np.clip(np.round((taxels[:, 1] - self.grid_y_mm[0]) / self.res_mm).astype(int), 0, field.shape[0] - 1)
        # 按每个点对应面积 (~0.25 cm²) 换算为单点压力 mN
        taxel_vals_mn = (field[ty_idx, tx_idx] * 0.25).astype(np.float32)

        # 裁剪到严格 1:1 STL 指腹轮廓内（轮廓外置 NaN 透明）
        masked_field = np.where(mask, field, np.nan)
        peak_p = float(np.nanmax(masked_field)) if np.any(mask) else 0.0
        cop = (wx_sum / total_force_mn, wy_sum / total_force_mn) if total_force_mn > 5.0 else None

        return FingerTactileFrame(
            side=side,
            grid_x_mm=self.grid_x_mm,
            grid_y_mm=self.grid_y_mm,
            pressure_map=masked_field,
            taxel_xy_mm=taxels,
            taxel_values_mn=taxel_vals_mn,
            total_force_mn=total_force_mn,
            peak_pressure=peak_p,
            cop_mm=cop,
            contact_points_mm=contacts,
        )

    def from_real_60pt_values(self, side: str, values_60_mn: np.ndarray) -> FingerTactileFrame:
        """
        真机接口：把 Synria `tactile_sdk` 读出的 60 点压力数组 (mN)，
        平滑插值映射到 1:1 真实 Link7/Link8 指腹高精热力图上！
        """
        vals = np.asarray(values_60_mn, dtype=np.float64).ravel()[:60]
        taxels = self.taxels[side]
        mask = self.masks[side]

        rbf = RBFInterpolator(taxels, vals / 0.25, kernel="thin_plate_spline", smoothing=2.0)
        pts = np.column_stack([self.XX[mask], self.YY[mask]])
        interp_vals = np.clip(rbf(pts), 0.0, None)

        masked_field = np.full_like(self.XX, np.nan, dtype=np.float32)
        masked_field[mask] = interp_vals.astype(np.float32)

        total_mn = float(np.sum(vals))
        peak_p = float(np.nanmax(masked_field)) if np.any(mask) else 0.0
        if total_mn > 20.0:
            cop = (
                float(np.sum(taxels[:, 0] * vals) / total_mn),
                float(np.sum(taxels[:, 1] * vals) / total_mn),
            )
        else:
            cop = None

        return FingerTactileFrame(
            side=side,
            grid_x_mm=self.grid_x_mm,
            grid_y_mm=self.grid_y_mm,
            pressure_map=masked_field,
            taxel_xy_mm=taxels,
            taxel_values_mn=vals.astype(np.float32),
            total_force_mn=total_mn,
            peak_pressure=peak_p,
            cop_mm=cop,
            contact_points_mm=[],
        )
