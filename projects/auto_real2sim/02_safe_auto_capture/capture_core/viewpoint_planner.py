"""
capture_core/viewpoint_planner.py — 两用途自动巡拍候选视角生成器

支持两种巡拍模式（均严格遵循 OpenCV 相机光学系 +X右, +Y下, +Z前）：
    - Mode B (`orbit_3d`)   : 围绕目标中心生成 16~24 个半球环绕俯视角，保持目标位于 D405
                              15~35 cm 最佳深度甜点区，并同步导出期望法兰位姿 `T_base_link6_desired`；
    - Mode A (`recognition`): 生成高空层 (`32~38 cm`, `height_tag='high'`) + 近距层
                              (`15~19 cm`, `height_tag='low'`) 的多倾角/多偏航训练采图视角。

注意：本模块仅生成候选几何视角，绝不直接下发真机；全部视角必须送入 `mujoco_dry_run.py`
逐一经过 `safety_limits.yaml` + MuJoCo 全臂 IK 与视角间过渡碰撞预演！
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from calibration.profile_io import CameraProfile, invert_transform, make_transform, validate_se3_matrix


@dataclass
class CandidateViewpoint:
    """单个候选巡拍视角。"""

    view_id: str
    mode: str                                 # "orbit_3d" | "recognition"
    height_tag: str                           # "orbit_ring1" | "orbit_ring2" | "high" | "low"
    session_id: str
    target_xyz_m: Tuple[float, float, float]
    cam_pos_base_m: Tuple[float, float, float]
    distance_to_target_m: float
    elevation_deg: float
    azimuth_deg: float
    T_base_cam_cv: np.ndarray                 # 4x4 SE(3) OpenCV 光学系
    T_base_link6_desired: np.ndarray          # 4x4 SE(3) 期望机械臂法兰位姿

    def to_metadata_dict(self) -> Dict[str, Any]:
        return {
            "view_id": self.view_id,
            "mode": self.mode,
            "height_tag": self.height_tag,
            "session_id": self.session_id,
            "target_xyz_m": [round(float(v), 5) for v in self.target_xyz_m],
            "cam_pos_base_m": [round(float(v), 5) for v in self.cam_pos_base_m],
            "distance_to_target_m": round(float(self.distance_to_target_m), 4),
            "elevation_deg": round(float(self.elevation_deg), 2),
            "azimuth_deg": round(float(self.azimuth_deg), 2),
            "T_base_cam_cv": [[round(float(v), 6) for v in row] for row in self.T_base_cam_cv],
            "T_base_link6_desired": [[round(float(v), 6) for v in row] for row in self.T_base_link6_desired],
        }


def build_look_at_cv(
    cam_pos_base: Sequence[float],
    target_base: Sequence[float],
    *,
    roll_deg: float = 0.0,
) -> np.ndarray:
    """
    构造 OpenCV 光学系 (+X右, +Y下, +Z指向目标) 的 4x4 刚体位姿矩阵 `T_base_cam_cv`。
    俯视接近垂直向下时自动切换参考上方向为 +X_base，消除奇异并贴合 Alicia-M 腕部自然姿态。
    """
    p_cam = np.asarray(cam_pos_base, dtype=np.float64).ravel()[:3]
    p_tgt = np.asarray(target_base, dtype=np.float64).ravel()[:3]
    vec = p_tgt - p_cam
    dist = float(np.linalg.norm(vec))
    if dist < 1e-4:
        raise ValueError("相机位置与目标点重合，无法构造 look-at 朝向")
    z_axis = vec / dist

    up_ref = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(z_axis, up_ref))) > 0.96:
        # 近似正俯视：令画面上方指向 +X_base（远离基座），右侧指向 -Y_base
        up_ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)

    x_axis = np.cross(z_axis, up_ref)
    x_norm = float(np.linalg.norm(x_axis))
    if x_norm < 1e-6:
        up_ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        x_axis = np.cross(z_axis, up_ref)
        x_norm = float(np.linalg.norm(x_axis))
    x_axis = x_axis / x_norm
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / max(1e-12, float(np.linalg.norm(y_axis)))

    R = np.column_stack([x_axis, y_axis, z_axis])
    if abs(roll_deg) > 1e-6:
        c, s = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        R = R @ Rz

    T = make_transform(R, p_cam)
    validate_se3_matrix(T, name="T_base_cam_cv")
    return T


def _cam_pose_to_desired_link6(profile: CameraProfile, T_base_cam_cv: np.ndarray) -> np.ndarray:
    if profile.extrinsics is None:
        raise ValueError("camera_profile 缺少 extrinsics")
    if profile.extrinsics.mount_mode != "eye_in_hand":
        raise ValueError("自动巡拍轨迹规划仅适用于 eye_in_hand 腕部相机构型")
    T_link6_cam = validate_se3_matrix(profile.extrinsics.T_parent_cam_cv, name="T_link6_cam_cv")
    return T_base_cam_cv @ invert_transform(T_link6_cam)


def generate_orbit_3d_viewpoints(
    profile: CameraProfile,
    *,
    target_xy_m: Tuple[float, float],
    z_table_m: float,
    target_height_offset_m: float = 0.030,
    rings: Optional[Sequence[Dict[str, Any]]] = None,
    session_id: str = "S01_orbit3d",
) -> List[CandidateViewpoint]:
    """
    Mode B（3D 实体建模环拍模式）：默认生成 18 个半球环绕视角（16~24 视角可配），
    保持目标位于 D405 15~35 cm 最佳深度甜点区。
    """
    ring_specs = list(
        rings
        or [
            {"name": "orbit_ring1", "elevation_deg": 48.0, "radius_m": 0.24, "count": 10, "az_min_deg": -155.0, "az_max_deg": 155.0},
            {"name": "orbit_ring2", "elevation_deg": 68.0, "radius_m": 0.23, "count": 8, "az_min_deg": -140.0, "az_max_deg": 140.0},
        ]
    )

    tx, ty = float(target_xy_m[0]), float(target_xy_m[1])
    tz = float(z_table_m) + float(target_height_offset_m)
    target_xyz = (tx, ty, tz)

    out: List[CandidateViewpoint] = []
    idx = 0
    for r_spec in ring_specs:
        r_name = str(r_spec.get("name", "orbit"))
        elev_deg = float(r_spec["elevation_deg"])
        radius_m = float(r_spec["radius_m"])
        count = max(1, int(r_spec["count"]))
        az_min = float(r_spec.get("az_min_deg", -150.0))
        az_max = float(r_spec.get("az_max_deg", 150.0))

        az_vals = np.linspace(az_min, az_max, count) if count > 1 else np.array([(az_min + az_max) * 0.5])
        elev_rad = math.radians(elev_deg)
        horiz_r = radius_m * math.cos(elev_rad)
        dz = radius_m * math.sin(elev_rad)

        for az_deg in az_vals:
            az_rad = math.radians(float(az_deg))
            # az=0 表示相机位于目标朝向基座一侧（-X 侧），便于机械臂自然覆盖桌面
            cx = tx - horiz_r * math.cos(az_rad)
            cy = ty + horiz_r * math.sin(az_rad)
            cz = tz + dz
            T_bc = build_look_at_cv((cx, cy, cz), target_xyz)
            T_bl6 = _cam_pose_to_desired_link6(profile, T_bc)
            out.append(
                CandidateViewpoint(
                    view_id=f"orbit_{idx:02d}",
                    mode="orbit_3d",
                    height_tag=r_name,
                    session_id=session_id,
                    target_xyz_m=target_xyz,
                    cam_pos_base_m=(float(cx), float(cy), float(cz)),
                    distance_to_target_m=radius_m,
                    elevation_deg=elev_deg,
                    azimuth_deg=float(az_deg),
                    T_base_cam_cv=T_bc,
                    T_base_link6_desired=T_bl6,
                )
            )
            idx += 1
    return out


def generate_recognition_viewpoints(
    profile: CameraProfile,
    *,
    target_xy_m: Tuple[float, float],
    z_table_m: float,
    target_height_offset_m: float = 0.025,
    high_z_above_table_m: Sequence[float] = (0.33, 0.37),
    low_z_above_table_m: Sequence[float] = (0.21, 0.24),
    session_id: str = "S01_recog",
) -> List[CandidateViewpoint]:
    """
    Mode A（物体识别训练集模式）：高空层 (32~40 cm) + 近距层 (15~19 cm) 多倾角/偏航视角（默认 16 个）。
    """
    tx, ty = float(target_xy_m[0]), float(target_xy_m[1])
    tz = float(z_table_m) + float(target_height_offset_m)
    target_xyz = (tx, ty, tz)

    layer_defs = [
        ("high", list(high_z_above_table_m), 0.075, (-70.0, -25.0, 25.0, 70.0)),
        ("low", list(low_z_above_table_m), 0.055, (-65.0, -20.0, 20.0, 65.0)),
    ]

    out: List[CandidateViewpoint] = []
    idx = 0
    for tag, z_list, horiz_offset, az_list in layer_defs:
        for z_rel in z_list:
            cz = float(z_table_m) + float(z_rel)
            for az_deg in az_list:
                az_rad = math.radians(float(az_deg))
                cx = tx - horiz_offset * math.cos(az_rad)
                cy = ty + horiz_offset * math.sin(az_rad)
                dist = float(np.linalg.norm(np.array([cx - tx, cy - ty, cz - tz])))
                elev_deg = math.degrees(math.atan2(max(1e-4, cz - tz), max(1e-4, horiz_offset)))
                T_bc = build_look_at_cv((cx, cy, cz), target_xyz)
                T_bl6 = _cam_pose_to_desired_link6(profile, T_bc)
                out.append(
                    CandidateViewpoint(
                        view_id=f"recog_{tag}_{idx:02d}",
                        mode="recognition",
                        height_tag=tag,
                        session_id=session_id,
                        target_xyz_m=target_xyz,
                        cam_pos_base_m=(float(cx), float(cy), float(cz)),
                        distance_to_target_m=dist,
                        elevation_deg=elev_deg,
                        azimuth_deg=float(az_deg),
                        T_base_cam_cv=T_bc,
                        T_base_link6_desired=T_bl6,
                    )
                )
                idx += 1
    return out
