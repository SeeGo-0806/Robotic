"""
calibration/profile_io.py — 契约 1 (`camera_profile.yaml` v1.1) 强校验模型、M2 准入与防串机写回

M1.3 冻结收口加固（落实 M1.2 复审阻断项 A / B 与写回质量检查）：
    1. 与来源一致的证据硬约束（重读准入与写回统一生效）：
       - `hand_eye_solver`         : 必须携带合法 64 位十六进制 `samples_sha256`；
       - `legacy_samples_attested` : 必须携带合法 `samples_sha256` + 非空 `attestation_ref` +
                                     合法 64 位 `attestation_sha256`，且 `binding_status=='bound_via_manual_attestation'`；
       - `workbench_sim2real.yaml` : 必须携带合法 64 位 `samples_sha256`（可溯源至原标定样本）；
       - 无证据的历史 v1.1 文件仍可 `load_camera_profile` 归档查看，但绝不自动升级、禁准入、禁写回；
    2. 全部标定误差指标强制有限且 **非负 (`>= 0.0`)**；
    3. `sync_profile_to_workbench()` 默认启用显式质量上限 `max_rmse_mm=10.0`（独立于是否要求深度），
       超限结果仅保留在归档目录，禁止写入共享工作台；
    4. `import_extrinsic_from_workbench()` 必须同时提供当前 `expected_serial`、`expected_mount_id` 与
       `expected_mount_revision`，缺少当前安装依据时禁止宣称 `bound`（返回 `missing_current_mount_info`）。
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import tempfile
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from cameras.base import (
    CameraIntrinsics,
    DeviceInfo,
    require_finite_float,
    require_strict_bool,
    require_strict_int,
)

SCHEMA_VERSION = "1.1"
SUPPORTED_SCHEMA_VERSIONS = frozenset({"1.0", "1.1"})
VALID_MOUNT_MODES = ("eye_in_hand", "eye_to_hand")
EXPECTED_PARENT_FRAME_BY_MODE = {
    "eye_in_hand": "link6",
    "eye_to_hand": "base_link",
}
EXPECTED_OPTICAL_CONVENTION = "opencv_x_right_y_down_z_forward"
VALID_BOUND_STATUSES = frozenset({"bound", "bound_via_manual_attestation"})
SDK_SERIAL_REQUIRED_ADAPTERS = frozenset({"realsense", "orbbec", "zed"})
DEFAULT_CAPTURE_MAX_RMSE_MM = 10.0
DEFAULT_SYNC_MAX_RMSE_MM = 10.0

_SHA256_HEX_RE = re.compile(r"^[0-9a-f]{64}$", re.IGNORECASE)

# 按标定来源声明必需的非空质量指标
REQUIRED_QUALITY_FIELDS_BY_SOURCE: Dict[str, Tuple[str, ...]] = {
    "hand_eye_solver": ("rmse_mm", "corner_rmse_mm"),
    "legacy_samples_attested": ("rmse_mm", "corner_rmse_mm"),
    "workbench_sim2real.yaml": ("rmse_mm",),
}

# 写回 workbench 时会被整组清理再写入的标定指标与溯源字段（防止换机后残留旧值）
_WORKBENCH_CALIB_METRIC_KEYS = (
    "calibration_method",
    "calibration_source",
    "calibration_rmse_mm",
    "calibration_corner_rmse_mm",
    "calibration_loo_corner_rmse_mm",
    "num_samples",
    "samples_sha256",
    "samples_envelope_sha256",
    "attestation_ref",
    "attestation_sha256",
)

# OpenCV 光学系 (+X右, +Y下, +Z前) -> MuJoCo 相机系 (+X右, +Y上, -Z前)
CV_TO_MUJOCO_CAM_4X4 = np.diag([1.0, -1.0, -1.0, 1.0]).astype(np.float64)


def is_valid_sha256_hex(value: Any) -> bool:
    """检查是否为合法的 64 位十六进制 SHA-256 摘要。"""
    return isinstance(value, str) and bool(_SHA256_HEX_RE.match(value.strip()))


def require_non_negative_float(value: Any, field_name: str) -> float:
    """严格校验有限非负实数（拒绝 bool、字符串、NaN、Inf 与负数）。"""
    fval = require_finite_float(value, field_name)
    if fval < 0.0:
        raise ValueError(f"{field_name} 必须为非负数 (>= 0)，当前为 {fval}")
    return fval


def make_transform(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    """构造 4x4 float64 刚体齐次变换矩阵。"""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(t, dtype=np.float64).ravel()[:3]
    return T


def invert_transform(T: np.ndarray) -> np.ndarray:
    """数值稳定求 4x4 刚体齐次矩阵逆：T^{-1} = [R^T, -R^T t; 0, 1]。"""
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    R = T[:3, :3]
    t = T[:3, 3]
    inv = np.eye(4, dtype=np.float64)
    inv[:3, :3] = R.T
    inv[:3, 3] = -(R.T @ t)
    return inv


def cv_to_mujoco_cam_transform(T_parent_cam_cv: np.ndarray) -> np.ndarray:
    """将唯一权威的 OpenCV 光学系外参 `T_parent_cam_cv` 在加载端转为 MuJoCo 相机系外参。"""
    validate_se3_matrix(T_parent_cam_cv, name="T_parent_cam_cv")
    return np.asarray(T_parent_cam_cv, dtype=np.float64) @ CV_TO_MUJOCO_CAM_4X4


def rot_to_rpy_deg(R: np.ndarray) -> List[float]:
    """将 3x3 旋转矩阵转为 XYZ 固定角 (Roll, Pitch, Yaw) 角度（与 studio/calibration/hand_eye.py 一致）。"""
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    sy = float(np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
    if sy > 1e-6:
        rx = float(np.arctan2(R[2, 1], R[2, 2]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        rx = float(np.arctan2(-R[1, 2], R[1, 1]))
        ry = float(np.arctan2(-R[2, 0], sy))
        rz = 0.0
    return [round(float(np.rad2deg(rx)), 3), round(float(np.rad2deg(ry)), 3), round(float(np.rad2deg(rz)), 3)]


def validate_se3_matrix(T: Any, name: str = "T") -> np.ndarray:
    """严格校验 4x4 SE(3) 刚体变换矩阵合法性（禁止 bool、字符串、NaN/Inf、非正交）。"""
    if isinstance(T, (list, tuple)):
        if len(T) != 4:
            raise ValueError(f"{name} 必须为 4x4 矩阵，当前行数 {len(T)}")
        rows = []
        for r_idx, row in enumerate(T):
            if not isinstance(row, (list, tuple)) or len(row) != 4:
                raise ValueError(f"{name}[{r_idx}] 必须为长度为 4 的数值行")
            rows.append([require_finite_float(v, f"{name}[{r_idx}][{c_idx}]") for c_idx, v in enumerate(row)])
        arr = np.asarray(rows, dtype=np.float64)
    elif isinstance(T, np.ndarray):
        if T.dtype == np.bool_ or not np.issubdtype(T.dtype, np.number):
            raise ValueError(f"{name} 必须为数值矩阵，当前 dtype={T.dtype}")
        arr = np.asarray(T, dtype=np.float64)
    else:
        raise ValueError(f"{name} 必须为 4x4 列表或 ndarray，当前为 {type(T).__name__}")

    if arr.shape != (4, 4):
        raise ValueError(f"{name} 形状必须为 (4, 4)，当前为 {arr.shape}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} 包含 NaN 或 Inf")
    if not np.allclose(arr[3, :], [0.0, 0.0, 0.0, 1.0], atol=1e-4):
        raise ValueError(f"{name} 末行必须为 [0, 0, 0, 1]，当前为 {arr[3, :].tolist()}")
    R = arr[:3, :3]
    ortho_err = float(np.linalg.norm(R.T @ R - np.eye(3), ord="fro"))
    det = float(np.linalg.det(R))
    if ortho_err > 1e-2 or abs(det - 1.0) > 1e-2:
        raise ValueError(f"{name} 旋转子矩阵不满足 SO(3)（正交误差={ortho_err:.4f}, det={det:.4f}）")
    return arr


def compute_intrinsics_sha256(intrinsics: CameraIntrinsics) -> str:
    """计算内参规范化指纹（供 V2 样本封包与人工核验文件做独立一致性核验）。"""
    canonical = json.dumps(intrinsics.to_dict(), sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def compute_profile_file_sha256(path: str | Path) -> str:
    """计算 camera_profile.yaml 原始快照文件字节的 SHA-256（capture_manifest 固定使用此摘要）。"""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"找不到 profile 快照文件: {p}")
    return hashlib.sha256(p.read_bytes()).hexdigest()


def compute_profile_semantic_sha256(profile: "CameraProfile") -> str:
    """计算 CameraProfile 规范化排序 JSON 的语义 SHA-256（与 YAML 排版空白无关）。"""
    if not isinstance(profile, CameraProfile):
        raise TypeError("compute_profile_semantic_sha256 仅接受 CameraProfile 对象；文件摘要请用 compute_profile_file_sha256")
    canonical = json.dumps(profile.to_dict(), sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


@dataclass
class ExtrinsicCalibration:
    """手眼外参标定结果（支持 Eye-in-Hand 与 Eye-to-Hand 双构型，唯一权威矩阵 T_parent_cam_cv）。"""

    mount_mode: str
    parent_frame: str
    T_parent_cam_cv: np.ndarray
    calibrated: bool = False
    method: str = "uncalibrated"
    source: str = "unknown"
    rmse_mm: Optional[float] = None
    corner_rmse_mm: Optional[float] = None
    corner_max_error_mm: Optional[float] = None
    loo_corner_rmse_mm: Optional[float] = None
    loo_worst_pose_index: Optional[int] = None
    loo_worst_pose_rmse_mm: Optional[float] = None
    loo_solve_failures: int = 0
    max_error_mm: Optional[float] = None
    rot_std_deg: Optional[float] = None
    num_samples: int = 0
    child_frame: str = "camera_color_optical_frame"
    optical_convention: str = EXPECTED_OPTICAL_CONVENTION
    camera_serial_bound: str = ""
    mount_id: str = ""
    mount_revision: str = ""
    samples_sha256: str = ""
    samples_envelope_sha256: str = ""
    attestation_ref: str = ""
    attestation_sha256: str = ""
    algorithm_comparison: List[Dict[str, Any]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.T_parent_cam_cv = validate_se3_matrix(self.T_parent_cam_cv, name="extrinsics.T_parent_cam_cv")
        self.validate()

    def validate(self) -> None:
        if not isinstance(self.mount_mode, str) or self.mount_mode not in VALID_MOUNT_MODES:
            raise ValueError(f"extrinsics.mount_mode 必须为 {VALID_MOUNT_MODES} 之一，当前为 {self.mount_mode!r}")

        expected_parent = EXPECTED_PARENT_FRAME_BY_MODE[self.mount_mode]
        if not isinstance(self.parent_frame, str) or self.parent_frame != expected_parent:
            raise ValueError(
                f"构型 '{self.mount_mode}' 要求 parent_frame='{expected_parent}'，禁止冲突值 {self.parent_frame!r}"
            )

        require_strict_bool(self.calibrated, "extrinsics.calibrated")
        require_strict_int(self.num_samples, "extrinsics.num_samples", min_value=0)
        require_strict_int(self.loo_solve_failures, "extrinsics.loo_solve_failures", min_value=0)

        # 所有误差指标强制非负 (>= 0) 且有限！
        for fname in (
            "rmse_mm",
            "corner_rmse_mm",
            "corner_max_error_mm",
            "loo_corner_rmse_mm",
            "loo_worst_pose_rmse_mm",
            "max_error_mm",
            "rot_std_deg",
        ):
            val = getattr(self, fname)
            if val is not None:
                require_non_negative_float(val, f"extrinsics.{fname}")

        if self.loo_worst_pose_index is not None:
            require_strict_int(self.loo_worst_pose_index, "extrinsics.loo_worst_pose_index", min_value=0)

        validate_se3_matrix(self.T_parent_cam_cv, name="extrinsics.T_parent_cam_cv")

    def to_dict(self) -> Dict[str, Any]:
        self.validate()
        T = np.asarray(self.T_parent_cam_cv, dtype=np.float64)
        out: Dict[str, Any] = {
            "mount_mode": self.mount_mode,
            "parent_frame": self.parent_frame,
            "child_frame": self.child_frame,
            "optical_convention": self.optical_convention,
            "calibrated": bool(self.calibrated),
            "source": str(self.source),
            "method": str(self.method),
            "camera_serial_bound": str(self.camera_serial_bound),
            "mount_id": str(self.mount_id),
            "mount_revision": str(self.mount_revision),
            "samples_sha256": str(self.samples_sha256),
            "samples_envelope_sha256": str(self.samples_envelope_sha256),
            "attestation_ref": str(self.attestation_ref),
            "attestation_sha256": str(self.attestation_sha256),
            "num_samples": int(self.num_samples),
            "rmse_mm": round(float(self.rmse_mm), 4) if self.rmse_mm is not None else None,
            "corner_rmse_mm": round(float(self.corner_rmse_mm), 4) if self.corner_rmse_mm is not None else None,
            "corner_max_error_mm": (
                round(float(self.corner_max_error_mm), 4) if self.corner_max_error_mm is not None else None
            ),
            "loo_corner_rmse_mm": (
                round(float(self.loo_corner_rmse_mm), 4) if self.loo_corner_rmse_mm is not None else None
            ),
            "loo_worst_pose_index": (
                int(self.loo_worst_pose_index) if self.loo_worst_pose_index is not None else None
            ),
            "loo_worst_pose_rmse_mm": (
                round(float(self.loo_worst_pose_rmse_mm), 4) if self.loo_worst_pose_rmse_mm is not None else None
            ),
            "loo_solve_failures": int(self.loo_solve_failures),
            "max_error_mm": round(float(self.max_error_mm), 4) if self.max_error_mm is not None else None,
            "rot_std_deg": round(float(self.rot_std_deg), 4) if self.rot_std_deg is not None else None,
            "pos_in_parent_m": [round(float(v), 6) for v in T[:3, 3]],
            "rpy_deg_in_parent": rot_to_rpy_deg(T[:3, :3]),
            "T_parent_cam_cv": [[round(float(v), 6) for v in row] for row in T],
        }
        if self.algorithm_comparison:
            out["algorithm_comparison"] = self.algorithm_comparison
        return out

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "ExtrinsicCalibration":
        if not isinstance(data, dict):
            raise ValueError(f"extrinsics 必须为 dict，当前为 {type(data).__name__}")
        if "mount_mode" not in data or not isinstance(data["mount_mode"], str):
            raise ValueError("extrinsics 缺少合法字符串字段 mount_mode")

        mount_mode = data["mount_mode"]
        if mount_mode not in VALID_MOUNT_MODES:
            raise ValueError(f"extrinsics.mount_mode 必须为 {VALID_MOUNT_MODES} 之一，当前为 {mount_mode!r}")

        expected_parent = EXPECTED_PARENT_FRAME_BY_MODE[mount_mode]
        raw_parent = data.get("parent_frame", expected_parent)
        if not isinstance(raw_parent, str) or raw_parent != expected_parent:
            raise ValueError(
                f"构型 '{mount_mode}' 与 parent_frame={raw_parent!r} 冲突（必须为 '{expected_parent}'）"
            )

        forbidden_key = "T_base_cam_cv" if mount_mode == "eye_in_hand" else "T_link6_cam_cv"
        legacy_key = "T_link6_cam_cv" if mount_mode == "eye_in_hand" else "T_base_cam_cv"
        if forbidden_key in data and data[forbidden_key] is not None:
            raise ValueError(f"构型 '{mount_mode}' 禁止包含冲突矩阵键 '{forbidden_key}'")

        raw_parent_T = data.get("T_parent_cam_cv")
        raw_legacy_T = data.get(legacy_key)
        if raw_parent_T is None and raw_legacy_T is None:
            raise ValueError(f"extrinsics 缺少 T_parent_cam_cv（或历史兼容键 {legacy_key}）")

        T_main = validate_se3_matrix(
            raw_parent_T if raw_parent_T is not None else raw_legacy_T,
            name="extrinsics.T_parent_cam_cv",
        )
        if raw_parent_T is not None and raw_legacy_T is not None:
            T_legacy = validate_se3_matrix(raw_legacy_T, name=f"extrinsics.{legacy_key}")
            if not np.allclose(T_main, T_legacy, atol=1e-5):
                raise ValueError(f"extrinsics.T_parent_cam_cv 与历史键 {legacy_key} 数值不一致，拒绝加载！")

        calibrated = require_strict_bool(data.get("calibrated", False), "extrinsics.calibrated")

        def _opt_non_neg(key: str) -> Optional[float]:
            v = data.get(key)
            return None if v is None else require_non_negative_float(v, f"extrinsics.{key}")

        loo_idx = data.get("loo_worst_pose_index")
        loo_idx_val = None if loo_idx is None else require_strict_int(loo_idx, "extrinsics.loo_worst_pose_index", min_value=0)

        return cls(
            mount_mode=mount_mode,
            parent_frame=raw_parent,
            child_frame=str(data.get("child_frame", "camera_color_optical_frame")),
            optical_convention=str(data.get("optical_convention", EXPECTED_OPTICAL_CONVENTION)),
            T_parent_cam_cv=T_main,
            calibrated=calibrated,
            source=str(data.get("source", "unknown")),
            method=str(data.get("method", "unknown")),
            camera_serial_bound=str(data.get("camera_serial_bound", "") or ""),
            mount_id=str(data.get("mount_id", "") or ""),
            mount_revision=str(data.get("mount_revision", "") or ""),
            samples_sha256=str(data.get("samples_sha256", "") or ""),
            samples_envelope_sha256=str(data.get("samples_envelope_sha256", "") or ""),
            attestation_ref=str(data.get("attestation_ref", "") or ""),
            attestation_sha256=str(data.get("attestation_sha256", "") or ""),
            rmse_mm=_opt_non_neg("rmse_mm"),
            corner_rmse_mm=_opt_non_neg("corner_rmse_mm"),
            corner_max_error_mm=_opt_non_neg("corner_max_error_mm"),
            loo_corner_rmse_mm=_opt_non_neg("loo_corner_rmse_mm"),
            loo_worst_pose_index=loo_idx_val,
            loo_worst_pose_rmse_mm=_opt_non_neg("loo_worst_pose_rmse_mm"),
            loo_solve_failures=require_strict_int(data.get("loo_solve_failures", 0), "extrinsics.loo_solve_failures", min_value=0),
            max_error_mm=_opt_non_neg("max_error_mm"),
            rot_std_deg=_opt_non_neg("rot_std_deg"),
            num_samples=require_strict_int(data.get("num_samples", 0), "extrinsics.num_samples", min_value=0),
            algorithm_comparison=list(data.get("algorithm_comparison", [])),
        )


def migrate_legacy_profile_dict(data: Dict[str, Any]) -> Dict[str, Any]:
    """显式迁移缺失 `schema_version` 的历史配置文件至 1.0。"""
    if not isinstance(data, dict):
        raise ValueError("历史配置必须为 dict")
    migrated = dict(data)
    if "schema_version" not in migrated or migrated["schema_version"] is None:
        migrated["schema_version"] = "1.0"
        notes = str(migrated.get("notes", "") or "")
        tag = "[migrated:missing_schema_version->1.0]"
        migrated["notes"] = f"{notes} {tag}".strip()
    return migrated


def build_default_stream_section(
    camera: Dict[str, Any],
    intrinsics: CameraIntrinsics,
) -> Dict[str, Any]:
    """仅用于新建配置时生成显式 `stream` 节（反序列化绝不自动调用）。"""
    res = camera.get("default_resolution", [intrinsics.width, intrinsics.height])
    return {
        "width": int(res[0]) if isinstance(res, (list, tuple)) and len(res) == 2 else int(intrinsics.width),
        "height": int(res[1]) if isinstance(res, (list, tuple)) and len(res) == 2 else int(intrinsics.height),
        "fps": int(camera.get("default_fps", 30)),
        "color_format": "RGB8",
        "optical_convention": EXPECTED_OPTICAL_CONVENTION,
    }


def build_default_depth_section(
    camera: Dict[str, Any],
    *,
    valid_range_m: Tuple[float, float] = (0.05, 2.50),
    valid_range_source: str = "default_camera_calib.yaml",
) -> Dict[str, Any]:
    """仅用于新建配置时生成显式 `depth` 节（反序列化绝不自动调用）。"""
    has_d = bool(camera.get("has_depth", False))
    extra = camera.get("extra", {}) if isinstance(camera.get("extra"), dict) else {}
    raw_scale = extra.get("depth_scale_m_per_unit")
    return {
        "available": has_d,
        "unit": "meters" if has_d else "none",
        "already_scaled_to_meters": True if has_d else False,
        "raw_depth_scale_m_per_unit": float(raw_scale) if raw_scale is not None else None,
        "aligned_to": "color" if has_d else None,
        "valid_range_m": [float(valid_range_m[0]), float(valid_range_m[1])] if has_d else None,
        "valid_range_source": valid_range_source if has_d else "none",
    }


def build_default_mount_section(
    extrinsics: Optional[ExtrinsicCalibration] = None,
    *,
    binding_status: Optional[str] = None,
    unbound_reason: str = "",
) -> Dict[str, Any]:
    """仅用于新建配置时生成显式 `mount` 节（反序列化绝不自动调用）。"""
    if binding_status is None:
        if (
            extrinsics is not None
            and extrinsics.calibrated
            and extrinsics.camera_serial_bound
            and extrinsics.mount_id
            and extrinsics.mount_revision
            and is_valid_sha256_hex(extrinsics.samples_sha256)
        ):
            binding_status = (
                "bound_via_manual_attestation" if extrinsics.source == "legacy_samples_attested" else "bound"
            )
        else:
            binding_status = "unbound"
    return {
        "mount_id": extrinsics.mount_id if extrinsics else "",
        "mount_mode": extrinsics.mount_mode if extrinsics else "",
        "mount_revision": extrinsics.mount_revision if extrinsics else "",
        "camera_serial_bound": extrinsics.camera_serial_bound if extrinsics else "",
        "binding_status": binding_status,
        "unbound_reason": unbound_reason,
    }


@dataclass
class CameraProfile:
    """
    契约 1：`camera_profile.yaml` (v1.1) 完整结构。
    反序列化 (`from_dict`) 绝不替缺失的 `mount / stream / depth` 补造默认值！
    """

    camera: Dict[str, Any]
    intrinsics: CameraIntrinsics
    extrinsics: Optional[ExtrinsicCalibration] = None
    mount: Optional[Dict[str, Any]] = None
    stream: Optional[Dict[str, Any]] = None
    depth: Optional[Dict[str, Any]] = None
    health_metrics: Dict[str, Any] = field(default_factory=dict)
    schema_version: str = SCHEMA_VERSION
    created_at: str = field(default_factory=lambda: datetime.now().isoformat(timespec="seconds"))
    notes: str = ""

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        if not isinstance(self.schema_version, str) or self.schema_version not in SUPPORTED_SCHEMA_VERSIONS:
            raise ValueError(
                f"不支持的 schema_version: {self.schema_version!r}，受支持版本: {sorted(SUPPORTED_SCHEMA_VERSIONS)}"
            )
        if not isinstance(self.camera, dict) or not self.camera.get("adapter_type"):
            raise ValueError("camera.adapter_type 不能为空")
        if "has_depth" in self.camera:
            require_strict_bool(self.camera["has_depth"], "camera.has_depth")

        self.intrinsics.validate()

        if self.extrinsics is not None:
            self.extrinsics.validate()

        if self.mount is not None and not isinstance(self.mount, dict):
            raise ValueError(f"mount 必须为 dict 或 None，当前为 {type(self.mount).__name__}")

        if self.stream is not None:
            if not isinstance(self.stream, dict):
                raise ValueError(f"stream 必须为 dict 或 None，当前为 {type(self.stream).__name__}")
            if "width" in self.stream and self.stream["width"] is not None:
                require_strict_int(self.stream["width"], "stream.width", min_value=1)
            if "height" in self.stream and self.stream["height"] is not None:
                require_strict_int(self.stream["height"], "stream.height", min_value=1)
            if "fps" in self.stream and self.stream["fps"] is not None:
                require_finite_float(self.stream["fps"], "stream.fps", strictly_positive=True)

        if self.depth is not None:
            if not isinstance(self.depth, dict):
                raise ValueError(f"depth 必须为 dict 或 None，当前为 {type(self.depth).__name__}")
            if "available" in self.depth and self.depth["available"] is not None:
                require_strict_bool(self.depth["available"], "depth.available")
            if "already_scaled_to_meters" in self.depth and self.depth["already_scaled_to_meters"] is not None:
                require_strict_bool(self.depth["already_scaled_to_meters"], "depth.already_scaled_to_meters")
            vr = self.depth.get("valid_range_m")
            if vr is not None:
                if not isinstance(vr, (list, tuple)) or len(vr) != 2:
                    raise ValueError("depth.valid_range_m 必须为 [min_m, max_m]")
                dmin = require_finite_float(vr[0], "depth.valid_range_m[0]", strictly_positive=True)
                dmax = require_finite_float(vr[1], "depth.valid_range_m[1]", strictly_positive=True)
                if dmin >= dmax:
                    raise ValueError(f"depth.valid_range_m 必须满足 min < max，当前为 [{dmin}, {dmax}]")

        if not isinstance(self.health_metrics, dict):
            raise ValueError(f"health_metrics 必须为 dict，当前为 {type(self.health_metrics).__name__}")

    def to_dict(self) -> Dict[str, Any]:
        self.validate()
        return {
            "schema_version": SCHEMA_VERSION,
            "created_at": self.created_at,
            "camera": dict(self.camera),
            "mount": dict(self.mount) if self.mount is not None else None,
            "stream": dict(self.stream) if self.stream is not None else None,
            "depth": dict(self.depth) if self.depth is not None else None,
            "intrinsics": self.intrinsics.to_dict(),
            "extrinsics": self.extrinsics.to_dict() if self.extrinsics is not None else None,
            "health_metrics": dict(self.health_metrics),
            "notes": self.notes,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CameraProfile":
        if not isinstance(data, dict):
            raise ValueError(f"CameraProfile 顶层必须为 dict，当前为 {type(data).__name__}")

        if "schema_version" not in data or data["schema_version"] is None:
            raise ValueError(
                "camera_profile.yaml 缺少 schema_version 字段；历史旧文件请先显式调用 migrate_legacy_profile_dict()"
            )
        sv = data["schema_version"]
        if not isinstance(sv, str) or sv not in SUPPORTED_SCHEMA_VERSIONS:
            raise ValueError(
                f"未知或不受支持的 schema_version={sv!r}（仅支持 {sorted(SUPPORTED_SCHEMA_VERSIONS)}）"
            )

        if "intrinsics" not in data:
            raise ValueError("camera_profile.yaml 缺少 intrinsics 字段")
        intr = CameraIntrinsics.from_dict(data["intrinsics"])

        raw_ext = data.get("extrinsics")
        if raw_ext is not None and not isinstance(raw_ext, dict):
            raise ValueError(f"extrinsics 必须为 dict 或 None，当前为 {type(raw_ext).__name__}")
        ext = ExtrinsicCalibration.from_dict(raw_ext) if isinstance(raw_ext, dict) else None

        camera = data.get("camera")
        if not isinstance(camera, dict):
            raise ValueError("camera_profile.yaml 缺少合法 camera 字段")

        def _parse_opt_dict(key: str) -> Optional[Dict[str, Any]]:
            val = data.get(key)
            if val is None:
                return None
            if not isinstance(val, dict):
                raise ValueError(f"{key} 必须为 dict 或 null，禁止传入 {type(val).__name__}({val!r})")
            return dict(val)

        raw_health = data.get("health_metrics", {})
        if raw_health is None:
            raw_health = {}
        if not isinstance(raw_health, dict):
            raise ValueError(f"health_metrics 必须为 dict，当前为 {type(raw_health).__name__}")

        prof = cls(
            schema_version=sv,
            created_at=str(data.get("created_at", "")),
            camera=dict(camera),
            mount=_parse_opt_dict("mount"),
            stream=_parse_opt_dict("stream"),
            depth=_parse_opt_dict("depth"),
            intrinsics=intr,
            extrinsics=ext,
            health_metrics=dict(raw_health),
            notes=str(data.get("notes", "")),
        )
        prof.validate()
        return prof

    @classmethod
    def create(
        cls,
        *,
        camera: Dict[str, Any],
        intrinsics: CameraIntrinsics,
        extrinsics: Optional[ExtrinsicCalibration] = None,
        mount: Optional[Dict[str, Any]] = None,
        stream: Optional[Dict[str, Any]] = None,
        depth: Optional[Dict[str, Any]] = None,
        health_metrics: Optional[Dict[str, Any]] = None,
        notes: str = "",
    ) -> "CameraProfile":
        return cls(
            camera=dict(camera),
            intrinsics=intrinsics,
            extrinsics=extrinsics,
            mount=dict(mount) if mount is not None else build_default_mount_section(extrinsics),
            stream=dict(stream) if stream is not None else build_default_stream_section(camera, intrinsics),
            depth=dict(depth) if depth is not None else build_default_depth_section(camera),
            health_metrics=dict(health_metrics or {}),
            notes=notes,
        )

    @classmethod
    def from_device_and_intrinsics(
        cls,
        device_info: DeviceInfo,
        intrinsics: CameraIntrinsics,
        *,
        extrinsics: Optional[ExtrinsicCalibration] = None,
        mount: Optional[Dict[str, Any]] = None,
        stream: Optional[Dict[str, Any]] = None,
        depth: Optional[Dict[str, Any]] = None,
        health_metrics: Optional[Dict[str, Any]] = None,
        notes: str = "",
    ) -> "CameraProfile":
        return cls.create(
            camera=device_info.to_dict(),
            intrinsics=intrinsics,
            extrinsics=extrinsics,
            mount=mount,
            stream=stream,
            depth=depth,
            health_metrics=health_metrics,
            notes=notes,
        )


def _check_extrinsic_identity_and_quality(
    profile: CameraProfile,
    *,
    max_rmse_mm: Optional[float] = DEFAULT_CAPTURE_MAX_RMSE_MM,
) -> List[str]:
    """
    独立检查外参来源、与来源一致的证据摘要、完整身份绑定（camera / extrinsics / mount 三方互验）、
    以及误差非负性与质量上限。供 `validate_profile_for_capture` 与 `sync_profile_to_workbench` 共同复用。
    """
    reasons: List[str] = []
    ext = profile.extrinsics
    if ext is None or not ext.calibrated:
        reasons.append("extrinsics 缺失或未标定（calibrated != True）")
        return reasons

    if ext.optical_convention != EXPECTED_OPTICAL_CONVENTION:
        reasons.append(f"extrinsics.optical_convention 必须为 {EXPECTED_OPTICAL_CONVENTION}")

    # 1. 误差指标非负校验（防御内存原地修改为负数）
    for fname in (
        "rmse_mm",
        "corner_rmse_mm",
        "corner_max_error_mm",
        "loo_corner_rmse_mm",
        "loo_worst_pose_rmse_mm",
        "max_error_mm",
        "rot_std_deg",
    ):
        val = getattr(ext, fname, None)
        if val is not None:
            try:
                require_non_negative_float(val, f"extrinsics.{fname}")
            except ValueError as exc:
                reasons.append(str(exc))

    # 2. 标定来源、必需质量字段与与来源一致的溯源证据校验（阻断项 A）
    req_q = REQUIRED_QUALITY_FIELDS_BY_SOURCE.get(ext.source)
    if req_q is None:
        reasons.append(
            f"extrinsics.source={ext.source!r} 不在已声明的可验证来源白名单 "
            f"{sorted(REQUIRED_QUALITY_FIELDS_BY_SOURCE)} 中"
        )
    else:
        for qfield in req_q:
            if getattr(ext, qfield, None) is None:
                reasons.append(f"标定来源 '{ext.source}' 要求必需质量字段 extrinsics.{qfield} 非空")
        if ext.source in ("hand_eye_solver", "legacy_samples_attested") and ext.num_samples < 4:
            reasons.append(f"标定来源 '{ext.source}' 要求 extrinsics.num_samples >= 4，当前为 {ext.num_samples}")

        # 证据要求：所有可验证来源均必须携带合法 64 位 samples_sha256
        if not is_valid_sha256_hex(ext.samples_sha256):
            reasons.append(
                f"标定来源 '{ext.source}' 缺少合法 64 位十六进制 extrinsics.samples_sha256 证据"
                "（历史无证据 v1.1 文件仅允许归档，禁止准入或写回）"
            )
        if ext.source == "legacy_samples_attested":
            att_ref = str(ext.attestation_ref or "").strip()
            att_sha = str(ext.attestation_sha256 or "").strip().lower()
            if not att_ref:
                reasons.append("标定来源 'legacy_samples_attested' 缺少 extrinsics.attestation_ref 核验记录引用")
            if not is_valid_sha256_hex(att_sha):
                reasons.append("标定来源 'legacy_samples_attested' 缺少合法 64 位 extrinsics.attestation_sha256 核验文件摘要")
            if att_ref and is_valid_sha256_hex(att_sha):
                att_path = Path(att_ref)
                if not att_path.is_file():
                    reasons.append(f"人工核验记录文件不存在或已被移走，禁止准入或写回: {att_path}")
                else:
                    try:
                        att_bytes = att_path.read_bytes()
                        actual_att_sha = hashlib.sha256(att_bytes).hexdigest().lower()
                        if actual_att_sha != att_sha:
                            reasons.append(
                                f"人工核验记录文件已被修改（当前字节摘要 {actual_att_sha[:16]}... "
                                f"!= 归档 attestation_sha256 {att_sha[:16]}...），禁止准入或写回"
                            )
                        else:
                            att_doc = yaml.safe_load(att_bytes.decode("utf-8"))
                            if not isinstance(att_doc, dict):
                                reasons.append(f"人工核验记录文件内容格式无效: {att_path}")
                            else:
                                if str(att_doc.get("samples_file_sha256", "")).strip().lower() != str(ext.samples_sha256).strip().lower():
                                    reasons.append("人工核验记录的 samples_file_sha256 与外参 samples_sha256 不一致")
                                if str(att_doc.get("camera_serial", "")).strip() != str(ext.camera_serial_bound).strip():
                                    reasons.append("人工核验记录的 camera_serial 与外参绑定序列号不一致")
                                if str(att_doc.get("mount_id", "")).strip() != str(ext.mount_id).strip():
                                    reasons.append("人工核验记录的 mount_id 与外参安装位不一致")
                                if str(att_doc.get("mount_revision", "")).strip() != str(ext.mount_revision).strip():
                                    reasons.append("人工核验记录的 mount_revision 与外参安装版本不一致")
                    except Exception as exc:
                        reasons.append(f"读取或校验人工核验记录失败 ({att_path}): {exc}")

    if max_rmse_mm is not None:
        if ext.rmse_mm is not None and isinstance(ext.rmse_mm, (int, float)) and ext.rmse_mm > max_rmse_mm:
            reasons.append(f"外参原点闭环 RMSE={ext.rmse_mm:.2f}mm 超过质量上限 {max_rmse_mm:.1f}mm")
        if ext.corner_rmse_mm is not None and isinstance(ext.corner_rmse_mm, (int, float)) and ext.corner_rmse_mm > max_rmse_mm * 1.5:
            reasons.append(f"外参四角联合 RMSE={ext.corner_rmse_mm:.2f}mm 超过质量上限 {max_rmse_mm*1.5:.1f}mm")

    # 3. 相机身份与安装信息完整性
    adapter_type = str(profile.camera.get("adapter_type", "") or "").strip().lower()
    cam_serial = str(profile.camera.get("serial", "") or "").strip()
    ext_serial = str(ext.camera_serial_bound or "").strip()
    ext_mount_id = str(ext.mount_id or "").strip()
    ext_mount_rev = str(ext.mount_revision or "").strip()

    if adapter_type in SDK_SERIAL_REQUIRED_ADAPTERS and not cam_serial:
        reasons.append(f"adapter_type='{adapter_type}' 缺少 camera.serial 硬件身份")
    if not ext_serial:
        reasons.append("extrinsics.camera_serial_bound 不能为空（禁止无身份绑定外参）")
    if cam_serial and ext_serial and cam_serial != ext_serial:
        reasons.append(f"extrinsics.camera_serial_bound='{ext_serial}' 与 camera.serial='{cam_serial}' 冲突")
    if not ext_mount_id:
        reasons.append("extrinsics.mount_id 不能为空（缺少安装位标识）")
    if not ext_mount_rev:
        reasons.append("extrinsics.mount_revision 不能为空（缺少安装版本标识）")

    # 4. mount 记录完整性与一致性核验
    if profile.mount is None:
        reasons.append("mount 节缺失（为 null），无法核验绑定状态与安装版本")
    else:
        b_status = str(profile.mount.get("binding_status", "") or "").strip()
        if b_status not in VALID_BOUND_STATUSES:
            reasons.append(
                f"mount.binding_status={b_status!r} 非有效已绑定状态（需为 {sorted(VALID_BOUND_STATUSES)}）"
            )
        if ext.source == "legacy_samples_attested" and b_status != "bound_via_manual_attestation":
            reasons.append("来源 'legacy_samples_attested' 要求 mount.binding_status=='bound_via_manual_attestation'")

        m_id = str(profile.mount.get("mount_id", "") or "").strip()
        m_rev = str(profile.mount.get("mount_revision", "") or "").strip()
        m_mode = str(profile.mount.get("mount_mode", "") or "").strip()
        m_serial = str(profile.mount.get("camera_serial_bound", "") or "").strip()

        if m_id != ext_mount_id:
            reasons.append(f"mount.mount_id={m_id!r} 与 extrinsics.mount_id={ext_mount_id!r} 冲突")
        if m_rev != ext_mount_rev:
            reasons.append(f"mount.mount_revision={m_rev!r} 与 extrinsics.mount_revision={ext_mount_rev!r} 冲突")
        if m_mode != ext.mount_mode:
            reasons.append(f"mount.mount_mode={m_mode!r} 与 extrinsics.mount_mode={ext.mount_mode!r} 冲突")
        if m_serial != ext_serial:
            reasons.append(
                f"mount.camera_serial_bound={m_serial!r} 与 extrinsics.camera_serial_bound={ext_serial!r} 冲突"
            )

    return reasons


def validate_profile_for_capture(
    profile: CameraProfile,
    *,
    require_depth: bool = True,
    max_rmse_mm: Optional[float] = DEFAULT_CAPTURE_MAX_RMSE_MM,
) -> Tuple[bool, List[str]]:
    """
    M2 巡拍与运动模块准入检查（严于归档校验！由任务显式指定 `require_depth`）。
    返回: (ready, failure_reasons)
    """
    reasons: List[str] = []
    try:
        profile.validate()
    except Exception as exc:
        reasons.append(f"基础契约校验失败: {exc}")
        return False, reasons

    intr = profile.intrinsics
    if not intr.calibrated:
        reasons.append("intrinsics.calibrated 必须为 True（禁止用未标定/占位内参进入巡拍）")
    if intr.source in ("nominal_uncalibrated", "offline_placeholder"):
        reasons.append(f"intrinsics.source='{intr.source}' 为占位来源，禁止用于巡拍")
    try:
        intr.to_dist_coeffs()
    except Exception as exc:
        reasons.append(f"畸变模型不支持标准针孔反投影: {exc}")

    if profile.stream is None:
        reasons.append("stream 节缺失（为 null），无法核验实际流分辨率与帧率")
    else:
        sw = profile.stream.get("width")
        sh = profile.stream.get("height")
        sfps = profile.stream.get("fps")
        if sw != intr.width or sh != intr.height:
            reasons.append(f"实际流分辨率 ({sw}x{sh}) 与内参分辨率 ({intr.width}x{intr.height}) 不一致")
        if sfps is None or isinstance(sfps, bool) or not isinstance(sfps, (int, float)) or sfps <= 0:
            reasons.append(f"stream.fps 必须为正数，当前为 {sfps!r}")
        if profile.stream.get("optical_convention") != EXPECTED_OPTICAL_CONVENTION:
            reasons.append(f"stream.optical_convention 必须为 {EXPECTED_OPTICAL_CONVENTION}")

    reasons.extend(_check_extrinsic_identity_and_quality(profile, max_rmse_mm=max_rmse_mm))

    if profile.depth is None:
        reasons.append("depth 节缺失（为 null），必须显式声明深度通道语义")
    elif require_depth:
        d = profile.depth
        if not bool(profile.camera.get("has_depth", False)) or d.get("available") is not True:
            reasons.append("RGB-D 任务固定要求深度，但当前配置 camera.has_depth 或 depth.available 非 True")
        if d.get("unit") != "meters":
            reasons.append(f"depth.unit 必须为 'meters'，当前为 {d.get('unit')!r}")
        if d.get("already_scaled_to_meters") is not True:
            reasons.append("depth.already_scaled_to_meters 必须为 True（防止对 depth_m 二次乘深度比例）")
        if d.get("aligned_to") != "color":
            reasons.append(f"depth.aligned_to 必须为 'color'，当前为 {d.get('aligned_to')!r}")
        vr = d.get("valid_range_m")
        if not isinstance(vr, (list, tuple)) or len(vr) != 2 or vr[0] <= 0 or vr[0] >= vr[1]:
            reasons.append(f"depth.valid_range_m 无效: {vr!r}")

    return len(reasons) == 0, reasons


def require_profile_ready_for_capture(
    profile: CameraProfile,
    *,
    require_depth: bool = True,
    max_rmse_mm: Optional[float] = DEFAULT_CAPTURE_MAX_RMSE_MM,
) -> None:
    ok, reasons = validate_profile_for_capture(profile, require_depth=require_depth, max_rmse_mm=max_rmse_mm)
    if not ok:
        joined = "\n  - ".join(reasons)
        raise ValueError(f"camera_profile 未通过 M2 巡拍准入检查，已阻断加载运动模块：\n  - {joined}")


def save_camera_profile(profile: CameraProfile, out_path: str | Path) -> Path:
    payload = profile.to_dict()
    path = Path(out_path)
    _atomic_write_text(path, yaml.safe_dump(payload, allow_unicode=True, sort_keys=False))
    return path


def load_camera_profile(path: str | Path, *, allow_legacy_migration: bool = False) -> CameraProfile:
    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"找不到 camera_profile.yaml: {p}")
    raw = yaml.safe_load(p.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"camera_profile.yaml 格式无效: {p}")
    if allow_legacy_migration and ("schema_version" not in raw or raw["schema_version"] is None):
        raw = migrate_legacy_profile_dict(raw)
    return CameraProfile.from_dict(raw)


def import_extrinsic_from_workbench(
    workbench_yaml: str | Path,
    *,
    expected_serial: str = "",
    expected_mount_id: str = "",
    expected_mount_revision: str = "",
) -> Tuple[Optional[ExtrinsicCalibration], str, str]:
    """
    严格按设备与当前安装信息（serial_number + mount_id + mount_revision）从 workbench_sim2real.yaml 导入腕部外参。
    防错铁律（阻断项 B）：
      - 缺少当前 `expected_mount_id` 或 `expected_mount_revision` 时，禁止仅凭序列号宣称 `bound`！
        返回 `(None, "missing_current_mount_info", reason)`；
      - 仅当当前三元组全部提供且与工作台记录严格一致时，才返回 `(ext, "bound", ...)`。
    """
    p = Path(workbench_yaml)
    if not p.exists():
        return None, "workbench_not_found", f"未找到 {p}"

    raw = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    wc = raw.get("wrist_camera")
    if not isinstance(wc, dict) or wc.get("T_link6_cam_cv") is None:
        return None, "missing_wrist_camera", "workbench_sim2real.yaml 缺少 wrist_camera.T_link6_cam_cv"

    rec_serial = str(wc.get("serial_number", "") or "").strip()
    rec_mount_id = str(wc.get("mount_id", "") or "").strip()
    rec_mount_rev = str(wc.get("mount_revision", "") or "").strip()

    if not rec_serial or not rec_mount_id or not rec_mount_rev:
        return (
            None,
            "unbound_legacy_record",
            "workbench_sim2real.yaml 的 wrist_camera 缺少完整的 serial_number / mount_id / mount_revision 绑定，"
            "按防错规则仅做硬件体检、不自动继承外参",
        )

    exp_serial = str(expected_serial or "").strip()
    exp_mount_id = str(expected_mount_id or "").strip()
    exp_mount_rev = str(expected_mount_revision or "").strip()

    if not exp_serial:
        return None, "missing_camera_serial", "当前在线相机缺少序列号，禁止匹配腕部外参"
    if rec_serial != exp_serial:
        return (
            None,
            "serial_mismatch",
            f"序列号不匹配：记录绑定 '{rec_serial}' != 当前相机 '{exp_serial}'（防同型号换机误复用）",
        )
    if not exp_mount_id or not exp_mount_rev:
        return (
            None,
            "missing_current_mount_info",
            f"当前安装位 (mount_id={exp_mount_id!r}) 或安装版本 (mount_revision={exp_mount_rev!r}) 未知，"
            f"禁止仅凭序列号 '{exp_serial}' 宣称外参已核验绑定（工作台记录为 {rec_mount_id}/{rec_mount_rev}，仅供参考）",
        )
    if rec_mount_id != exp_mount_id:
        return (
            None,
            "mount_id_mismatch",
            f"安装位不匹配：记录 '{rec_mount_id}' != 当前 '{exp_mount_id}'",
        )
    if rec_mount_rev != exp_mount_rev:
        return (
            None,
            "mount_revision_mismatch",
            f"安装版本不匹配：记录 '{rec_mount_rev}' != 当前 '{exp_mount_rev}'（防同机重装误复用）",
        )

    T = validate_se3_matrix(wc["T_link6_cam_cv"], name="workbench.wrist_camera.T_link6_cam_cv")
    cal_flag = require_strict_bool(wc.get("calibrated", False), "workbench.wrist_camera.calibrated")
    ext = ExtrinsicCalibration(
        mount_mode="eye_in_hand",
        parent_frame=str(wc.get("mount_link", "link6")),
        T_parent_cam_cv=T,
        calibrated=cal_flag,
        source="workbench_sim2real.yaml",
        method=str(wc.get("calibration_method", "imported_workbench")),
        rmse_mm=float(wc["calibration_rmse_mm"]) if wc.get("calibration_rmse_mm") is not None else None,
        corner_rmse_mm=(
            float(wc["calibration_corner_rmse_mm"]) if wc.get("calibration_corner_rmse_mm") is not None else None
        ),
        loo_corner_rmse_mm=(
            float(wc["calibration_loo_corner_rmse_mm"])
            if wc.get("calibration_loo_corner_rmse_mm") is not None
            else None
        ),
        num_samples=int(wc.get("num_samples", 0) or 0),
        camera_serial_bound=rec_serial,
        mount_id=rec_mount_id,
        mount_revision=rec_mount_rev,
        samples_sha256=str(wc.get("samples_sha256", "") or ""),
        samples_envelope_sha256=str(wc.get("samples_envelope_sha256", "") or ""),
        attestation_ref=str(wc.get("attestation_ref", "") or ""),
        attestation_sha256=str(wc.get("attestation_sha256", "") or ""),
    )
    return ext, "bound", f"序列号 {rec_serial}、安装位 {rec_mount_id} 与版本 {rec_mount_rev} 核验一致"


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(str(tmp_path), str(path))
    except Exception:
        try:
            if tmp_path.exists():
                tmp_path.unlink()
        except OSError:
            pass
        raise


def _verify_target_record_identity(
    target_entry: Dict[str, Any],
    *,
    label: str,
    new_serial: str,
    new_mount_id: str,
    new_mount_rev: str,
    allow_replace_identity: bool,
) -> None:
    has_existing_data = any(
        k in target_entry
        for k in ("serial_number", "mount_id", "mount_revision", "T_link6_cam_cv", "T_base_cam_cv", "calibrated")
    )
    if not has_existing_data:
        return

    ex_serial = str(target_entry.get("serial_number", "") or "").strip()
    ex_mount_id = str(target_entry.get("mount_id", "") or "").strip()
    ex_mount_rev = str(target_entry.get("mount_revision", "") or "").strip()

    if ex_serial == new_serial and ex_mount_id == new_mount_id and ex_mount_rev == new_mount_rev:
        return

    if not allow_replace_identity:
        raise ValueError(
            f"拒绝写回 {label}：目标记录身份 (serial={ex_serial!r}, mount_id={ex_mount_id!r}, "
            f"mount_revision={ex_mount_rev!r}) 与新配置 (serial={new_serial!r}, mount_id={new_mount_id!r}, "
            f"mount_revision={new_mount_rev!r}) 不一致或原记录未绑定！目标文件保持逐字节不变。"
        )


def sync_profile_to_workbench(
    profile: CameraProfile,
    workbench_yaml: str | Path,
    *,
    allow_replace_identity: bool = False,
    max_rmse_mm: float = DEFAULT_SYNC_MAX_RMSE_MM,
) -> Path:
    """
    安全写回已验证外参至 workbench_sim2real.yaml（独立于深度要求）：
      1. 强核验基础契约、外参来源与溯源证据、误差非负性、显式质量上限 `max_rmse_mm`、
         以及 `camera / extrinsics / mount / 目标记录` 四重身份绑定；
      2. 任一项不满足立即拒绝且目标文件逐字节不变（超限结果请保留在归档目录）；
      3. 清理旧标定指标后按字段合并并原子落盘。
    """
    profile.validate()
    require_non_negative_float(max_rmse_mm, "max_rmse_mm")
    identity_errors = _check_extrinsic_identity_and_quality(profile, max_rmse_mm=max_rmse_mm)
    if identity_errors:
        joined = "; ".join(identity_errors)
        raise ValueError(f"拒绝同步至 workbench（来源证据、质量或身份绑定不通过），目标文件未修改: {joined}")

    assert profile.extrinsics is not None
    ext = profile.extrinsics
    new_serial = ext.camera_serial_bound.strip()
    new_mount_id = ext.mount_id.strip()
    new_mount_rev = ext.mount_revision.strip()

    p = Path(workbench_yaml)
    cfg: Dict[str, Any] = {}
    if p.exists():
        loaded = yaml.safe_load(p.read_text(encoding="utf-8"))
        if loaded is not None and not isinstance(loaded, dict):
            raise ValueError(f"目标 workbench YAML 顶层不是映射对象: {p}")
        if isinstance(loaded, dict):
            cfg = loaded

    T = np.asarray(ext.T_parent_cam_cv, dtype=np.float64)
    cam_name = str(profile.camera.get("name", "Camera"))

    if ext.mount_mode == "eye_in_hand":
        wc = cfg.setdefault("wrist_camera", {})
        if not isinstance(wc, dict):
            raise ValueError("workbench YAML 中的 wrist_camera 字段不是 dict")
        _verify_target_record_identity(
            wc,
            label="wrist_camera",
            new_serial=new_serial,
            new_mount_id=new_mount_id,
            new_mount_rev=new_mount_rev,
            allow_replace_identity=allow_replace_identity,
        )
        for mk in _WORKBENCH_CALIB_METRIC_KEYS:
            wc.pop(mk, None)
        wc.update(
            {
                "model": cam_name,
                "serial_number": new_serial,
                "mount_id": new_mount_id,
                "mount_revision": new_mount_rev,
                "mount_link": ext.parent_frame,
                "calibrated": True,
                "calibration_source": ext.source,
                "calibration_method": ext.method,
                "num_samples": int(ext.num_samples),
                "pos_in_link6_m": [round(float(v), 5) for v in T[:3, 3]],
                "T_link6_cam_cv": [[round(float(v), 6) for v in row] for row in T],
                "samples_sha256": ext.samples_sha256,
            }
        )
        if ext.samples_envelope_sha256:
            wc["samples_envelope_sha256"] = ext.samples_envelope_sha256
        if ext.attestation_ref:
            wc["attestation_ref"] = ext.attestation_ref
        if ext.attestation_sha256:
            wc["attestation_sha256"] = ext.attestation_sha256
        if ext.rmse_mm is not None:
            wc["calibration_rmse_mm"] = round(float(ext.rmse_mm), 4)
        if ext.corner_rmse_mm is not None:
            wc["calibration_corner_rmse_mm"] = round(float(ext.corner_rmse_mm), 4)
        if ext.loo_corner_rmse_mm is not None:
            wc["calibration_loo_corner_rmse_mm"] = round(float(ext.loo_corner_rmse_mm), 4)
    else:
        ext_cams = cfg.setdefault("external_cameras", {})
        if not isinstance(ext_cams, dict):
            raise ValueError("workbench YAML 中的 external_cameras 字段不是 dict")
        dev_key = f"{profile.camera.get('adapter_type', 'cam')}_{profile.camera.get('device_id', '0')}"
        existing_entry = ext_cams.get(dev_key)
        if existing_entry is None:
            entry: Dict[str, Any] = {}
            ext_cams[dev_key] = entry
        elif isinstance(existing_entry, dict):
            entry = existing_entry
        else:
            raise ValueError(f"external_cameras.{dev_key} 不是 dict")

        _verify_target_record_identity(
            entry,
            label=f"external_cameras.{dev_key}",
            new_serial=new_serial,
            new_mount_id=new_mount_id,
            new_mount_rev=new_mount_rev,
            allow_replace_identity=allow_replace_identity,
        )
        for mk in _WORKBENCH_CALIB_METRIC_KEYS:
            entry.pop(mk, None)
        entry.update(
            {
                "model": cam_name,
                "serial_number": new_serial,
                "mount_id": new_mount_id,
                "mount_revision": new_mount_rev,
                "mount_frame": ext.parent_frame,
                "calibrated": True,
                "calibration_source": ext.source,
                "calibration_method": ext.method,
                "num_samples": int(ext.num_samples),
                "pos_in_base_m": [round(float(v), 5) for v in T[:3, 3]],
                "T_base_cam_cv": [[round(float(v), 6) for v in row] for row in T],
                "samples_sha256": ext.samples_sha256,
            }
        )
        if ext.samples_envelope_sha256:
            entry["samples_envelope_sha256"] = ext.samples_envelope_sha256
        if ext.attestation_ref:
            entry["attestation_ref"] = ext.attestation_ref
        if ext.attestation_sha256:
            entry["attestation_sha256"] = ext.attestation_sha256
        if ext.rmse_mm is not None:
            entry["calibration_rmse_mm"] = round(float(ext.rmse_mm), 4)
        if ext.corner_rmse_mm is not None:
            entry["calibration_corner_rmse_mm"] = round(float(ext.corner_rmse_mm), 4)
        if ext.loo_corner_rmse_mm is not None:
            entry["calibration_loo_corner_rmse_mm"] = round(float(ext.loo_corner_rmse_mm), 4)

    serialized = yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False)
    _atomic_write_text(p, serialized)
    return p
