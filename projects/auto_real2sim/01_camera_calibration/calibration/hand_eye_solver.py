"""
calibration/hand_eye_solver.py — 统一 Eye-in-Hand & Eye-to-Hand 4 算法对比手眼求解器（M1.3 冻结收口版）

M1.3 升级（落实 M1.2 复审阻断项 A & B）：
    1. V2 封包新增 `envelope_sha256`：覆盖规范化的 `{"provenance": ..., "samples": ...}` 联合内容，
       明确区分于仅覆盖样本数组的 `samples_sha256` 与原始文件字节的 `samples_file_sha256`；
       （注：内部校验和用于检出对元信息或样本的意外修改，不等同于独立密码学来源证明）
    2. 求解器 `solve()` 强制依据实际加载样本类型 (`samples_origin`: `v2_envelope` / `legacy_bare_list` /
       `in_memory`) 决定外参来源：
       - `legacy_bare_list` 在无独立人工核验 (`attestation`) 时，严禁绑定任何设备/安装身份（显式传入
         身份参数直接抛 `ValueError`，默认归档求解强制输出 `source='legacy_unverified_samples'` 且空绑定）；
       - 人工核验记录同时返回 `attestation_file_sha256` 供后续重读与写回独立核查。
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml

from calibration.intrinsic_calib import CharucoBoardSpec, draw_charuco_corners_safe
from calibration.profile_io import (
    VALID_MOUNT_MODES,
    ExtrinsicCalibration,
    invert_transform,
    is_valid_sha256_hex,
    make_transform,
    rot_to_rpy_deg,
    validate_se3_matrix,
)
from cameras.base import CameraIntrinsics


SAMPLES_SCHEMA_VERSION = "2.0"

HAND_EYE_METHODS: List[Tuple[str, int]] = [
    ("PARK", int(cv2.CALIB_HAND_EYE_PARK)),
    ("TSAI", int(cv2.CALIB_HAND_EYE_TSAI)),
    ("HORAUD", int(cv2.CALIB_HAND_EYE_HORAUD)),
    ("DANIILIDIS", int(cv2.CALIB_HAND_EYE_DANIILIDIS)),
]


@dataclass(frozen=True)
class HandEyeSamplesProvenance:
    """V2 手眼样本溯源元数据（记录采样时的历史设备/安装/内参指纹）。"""

    mount_mode: str
    camera_adapter_type: str
    camera_serial: str
    mount_id: str
    mount_revision: str
    intrinsics_sha256: str
    board_spec: Dict[str, Any] = field(default_factory=dict)
    captured_at: str = field(default_factory=lambda: datetime.now().isoformat(timespec="seconds"))

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        if self.mount_mode not in VALID_MOUNT_MODES:
            raise ValueError(f"provenance.mount_mode 必须为 {VALID_MOUNT_MODES} 之一，当前为 {self.mount_mode!r}")
        for fname in ("camera_adapter_type", "camera_serial", "mount_id", "mount_revision", "intrinsics_sha256"):
            val = getattr(self, fname)
            if not isinstance(val, str) or not val.strip():
                raise ValueError(f"provenance.{fname} 不能为空")

    def to_dict(self) -> Dict[str, Any]:
        self.validate()
        return {
            "mount_mode": self.mount_mode,
            "camera_adapter_type": self.camera_adapter_type,
            "camera_serial": self.camera_serial,
            "mount_id": self.mount_id,
            "mount_revision": self.mount_revision,
            "intrinsics_sha256": self.intrinsics_sha256,
            "board_spec": dict(self.board_spec),
            "captured_at": self.captured_at,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "HandEyeSamplesProvenance":
        if not isinstance(data, dict):
            raise ValueError("samples provenance 必须为 dict")
        return cls(
            mount_mode=str(data.get("mount_mode", "") or ""),
            camera_adapter_type=str(data.get("camera_adapter_type", "") or ""),
            camera_serial=str(data.get("camera_serial", "") or ""),
            mount_id=str(data.get("mount_id", "") or ""),
            mount_revision=str(data.get("mount_revision", "") or ""),
            intrinsics_sha256=str(data.get("intrinsics_sha256", "") or ""),
            board_spec=dict(data.get("board_spec", {})) if isinstance(data.get("board_spec"), dict) else {},
            captured_at=str(data.get("captured_at", "") or ""),
        )


def compute_samples_payload_sha256(samples_payload: Sequence[Dict[str, Any]]) -> str:
    """计算仅包含样本数组的规范化 JSON SHA-256。"""
    canonical = json.dumps(list(samples_payload), sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def compute_envelope_payload_sha256(
    provenance_dict: Dict[str, Any],
    samples_payload: Sequence[Dict[str, Any]],
) -> str:
    """
    计算覆盖规范化 `{provenance, samples}` 的联合内部完整性校验和（与整份文件原始字节摘要区分）。
    用于检出仅修改 `provenance` 元信息（如 mount_revision）或样本内容的意外改动。
    """
    canonical = json.dumps(
        {"provenance": provenance_dict, "samples": list(samples_payload)},
        sort_keys=True,
        ensure_ascii=False,
    ).encode("utf-8")
    return hashlib.sha256(canonical).hexdigest()


def load_and_verify_manual_attestation(
    attestation_path: str | Path,
    *,
    samples_file_sha256: str,
    expected_mount_mode: str,
) -> Dict[str, str]:
    """
    加载并校验针对历史无身份样本的独立人工核验记录（YAML/JSON）。
    返回包含核验记录自身原始字节摘要 `attestation_file_sha256` 的字典。
    """
    p = Path(attestation_path)
    if not p.is_file():
        raise FileNotFoundError(f"找不到人工核验记录文件: {p}")
    att_bytes = p.read_bytes()
    att_sha = hashlib.sha256(att_bytes).hexdigest()
    raw = yaml.safe_load(att_bytes.decode("utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"人工核验记录必须为映射对象 (dict): {p}")

    req_fields = (
        "samples_file_sha256",
        "camera_serial",
        "mount_id",
        "mount_revision",
        "mount_mode",
        "intrinsics_sha256",
        "verified_by",
        "verified_at",
        "verification_note",
    )
    out: Dict[str, str] = {}
    for k in req_fields:
        v = raw.get(k)
        if not isinstance(v, str) or not v.strip():
            raise ValueError(f"人工核验记录缺少必需非空字符串字段 '{k}': {p}")
        out[k] = v.strip()

    if out["samples_file_sha256"].lower() != samples_file_sha256.lower():
        raise ValueError(
            f"人工核验记录的 samples_file_sha256 ({out['samples_file_sha256'][:16]}...) "
            f"与当前样本文件实际字节摘要 ({samples_file_sha256[:16]}...) 不一致，拒绝绑定！"
        )
    if out["mount_mode"] != expected_mount_mode:
        raise ValueError(
            f"人工核验记录的 mount_mode={out['mount_mode']!r} 与当前求解模式 {expected_mount_mode!r} 冲突！"
        )
    out["attestation_file"] = str(p)
    out["attestation_file_sha256"] = att_sha
    return out


@dataclass
class HandEyeSample:
    """单组手眼配对样本。"""

    T_base_link6: np.ndarray
    T_cam_board: np.ndarray
    joints_deg: List[float] = field(default_factory=lambda: [0.0] * 6)
    n_corners: int = 0
    reproj_px: float = 0.0
    source: str = "ChArUco"


@dataclass
class HandEyeSolveResult:
    ok: bool
    extrinsics: Optional[ExtrinsicCalibration]
    comparison: List[Dict[str, Any]]
    message: str


def get_board_outer_corners_m(board_spec: CharucoBoardSpec) -> np.ndarray:
    """返回 ChArUco 实际图案四外角在标定板坐标系下的 3D 坐标 (4, 3)，单位米。"""
    w_m = float(board_spec.squares_x) * float(board_spec.square_len_m)
    h_m = float(board_spec.squares_y) * float(board_spec.square_len_m)
    return np.array(
        [
            [0.0, 0.0, 0.0],
            [w_m, 0.0, 0.0],
            [w_m, h_m, 0.0],
            [0.0, h_m, 0.0],
        ],
        dtype=np.float64,
    )


def _transform_points_batch(T: np.ndarray, pts_3d: np.ndarray) -> np.ndarray:
    return (pts_3d @ T[:3, :3].T) + T[:3, 3]


def _rotation_spread_deg(rotations: Sequence[np.ndarray]) -> float:
    if len(rotations) < 2:
        return 0.0
    R0 = rotations[0]
    log_vecs = []
    for R in rotations:
        rvec, _ = cv2.Rodrigues(R0.T @ R)
        log_vecs.append(rvec.ravel())
    mean_vec = np.mean(log_vecs, axis=0)
    dR_mean, _ = cv2.Rodrigues(mean_vec)
    R_mean = R0 @ dR_mean

    angles_deg = []
    for R in rotations:
        R_err = R_mean.T @ R
        cos_a = np.clip(0.5 * (float(np.trace(R_err)) - 1.0), -1.0, 1.0)
        angles_deg.append(float(np.rad2deg(np.arccos(cos_a))))
    return float(np.sqrt(np.mean(np.square(angles_deg))))


def _solve_single_opencv_method(
    robot_Ts: Sequence[np.ndarray],
    cam_board_Ts: Sequence[np.ndarray],
    method_flag: int,
) -> Optional[np.ndarray]:
    R_a = [T[:3, :3] for T in robot_Ts]
    t_a = [T[:3, 3].reshape(3, 1) for T in robot_Ts]
    R_b = [T[:3, :3] for T in cam_board_Ts]
    t_b = [T[:3, 3].reshape(3, 1) for T in cam_board_Ts]
    try:
        R_x, t_x = cv2.calibrateHandEye(
            R_gripper2base=R_a,
            t_gripper2base=t_a,
            R_target2cam=R_b,
            t_target2cam=t_b,
            method=method_flag,
        )
        T_x = make_transform(R_x, t_x.ravel())
        validate_se3_matrix(T_x, name="T_hand_eye_candidate")
        return T_x
    except Exception:
        return None


def _evaluate_in_sample_metrics(
    robot_Ts: Sequence[np.ndarray],
    cam_board_Ts: Sequence[np.ndarray],
    T_x: np.ndarray,
    board_corners_m: np.ndarray,
) -> Dict[str, float]:
    const_Ts = [T_r @ T_x @ T_cb for T_r, T_cb in zip(robot_Ts, cam_board_Ts)]

    origins = np.asarray([Tc[:3, 3] for Tc in const_Ts], dtype=np.float64)
    mean_origin = np.mean(origins, axis=0)
    origin_dists_mm = np.linalg.norm(origins - mean_origin, axis=1) * 1000.0
    origin_rmse_mm = float(np.sqrt(np.mean(origin_dists_mm ** 2)))
    origin_max_mm = float(np.max(origin_dists_mm))

    corners_mapped = np.asarray([_transform_points_batch(Tc, board_corners_m) for Tc in const_Ts], dtype=np.float64)
    corner_means = np.mean(corners_mapped, axis=0)
    sq_dists_m2 = np.sum((corners_mapped - corner_means[None, :, :]) ** 2, axis=-1)
    corner_rmse_mm = float(np.sqrt(np.mean(sq_dists_m2)) * 1000.0)
    corner_max_mm = float(np.sqrt(np.max(sq_dists_m2)) * 1000.0)

    rot_std_deg = _rotation_spread_deg([Tc[:3, :3] for Tc in const_Ts])

    return {
        "rmse_mm_raw": origin_rmse_mm,
        "max_error_mm_raw": origin_max_mm,
        "corner_rmse_mm_raw": corner_rmse_mm,
        "corner_max_error_mm_raw": corner_max_mm,
        "rot_std_deg_raw": rot_std_deg,
    }


def _evaluate_leave_one_out(
    robot_Ts: Sequence[np.ndarray],
    cam_board_Ts: Sequence[np.ndarray],
    method_flag: int,
    board_corners_m: np.ndarray,
) -> Dict[str, Any]:
    n = len(robot_Ts)
    if n < 5:
        return {
            "loo_corner_rmse_mm_raw": None,
            "loo_worst_pose_index": None,
            "loo_worst_pose_rmse_mm_raw": None,
            "loo_solve_failures": 0,
            "loo_folds_evaluated": 0,
        }

    fold_sq_errors_m2: List[np.ndarray] = []
    worst_idx: Optional[int] = None
    worst_rmse_mm: float = -1.0
    solve_failures = 0

    for j in range(n):
        train_r = [robot_Ts[i] for i in range(n) if i != j]
        train_cb = [cam_board_Ts[i] for i in range(n) if i != j]
        T_fold = _solve_single_opencv_method(train_r, train_cb, method_flag)
        if T_fold is None:
            solve_failures += 1
            continue

        train_corners = np.asarray(
            [_transform_points_batch(T_r @ T_fold @ T_cb, board_corners_m) for T_r, T_cb in zip(train_r, train_cb)],
            dtype=np.float64,
        )
        train_corner_means = np.mean(train_corners, axis=0)

        held_corners = _transform_points_batch(robot_Ts[j] @ T_fold @ cam_board_Ts[j], board_corners_m)
        sq_d = np.sum((held_corners - train_corner_means) ** 2, axis=-1)
        fold_rmse_mm = float(np.sqrt(np.mean(sq_d)) * 1000.0)
        fold_sq_errors_m2.append(sq_d)

        if fold_rmse_mm > worst_rmse_mm:
            worst_rmse_mm = fold_rmse_mm
            worst_idx = j

    if not fold_sq_errors_m2:
        return {
            "loo_corner_rmse_mm_raw": None,
            "loo_worst_pose_index": None,
            "loo_worst_pose_rmse_mm_raw": None,
            "loo_solve_failures": solve_failures,
            "loo_folds_evaluated": 0,
        }

    all_sq = np.concatenate(fold_sq_errors_m2, axis=0)
    loo_rmse_mm = float(np.sqrt(np.mean(all_sq)) * 1000.0)
    return {
        "loo_corner_rmse_mm_raw": loo_rmse_mm,
        "loo_worst_pose_index": worst_idx,
        "loo_worst_pose_rmse_mm_raw": worst_rmse_mm,
        "loo_solve_failures": solve_failures,
        "loo_folds_evaluated": len(fold_sq_errors_m2),
    }


class UnifiedHandEyeCalibrator:
    """统一支持 Eye-in-Hand 与 Eye-to-Hand 的多算法手眼标定器（含 V2 联合校验与来源强约束）。"""

    def __init__(
        self,
        mount_mode: str = "eye_in_hand",
        board_spec: CharucoBoardSpec = CharucoBoardSpec(),
    ) -> None:
        if mount_mode not in VALID_MOUNT_MODES:
            raise ValueError(f"mount_mode 必须为 {VALID_MOUNT_MODES} 之一，当前为 '{mount_mode}'")
        self.mount_mode = mount_mode
        self.board_spec = board_spec
        self._dict = board_spec.create_dictionary()
        self._board = board_spec.create_board()
        self._charuco_det = cv2.aruco.CharucoDetector(self._board)
        self._aruco_det = cv2.aruco.ArucoDetector(self._dict, cv2.aruco.DetectorParameters())
        self.samples: List[HandEyeSample] = []
        self.samples_origin: str = "in_memory"  # "in_memory" | "v2_envelope" | "legacy_bare_list"
        self.samples_provenance: Optional[HandEyeSamplesProvenance] = None
        self.samples_file_sha256: str = ""
        self.samples_envelope_sha256: str = ""

    def clear(self) -> None:
        self.samples.clear()
        self.samples_origin = "in_memory"
        self.samples_provenance = None
        self.samples_file_sha256 = ""
        self.samples_envelope_sha256 = ""

    def detect_board_pose(
        self,
        rgb: np.ndarray,
        intr: CameraIntrinsics,
        min_corners: int = 6,
    ) -> Tuple[bool, Optional[np.ndarray], int, float, np.ndarray, str]:
        vis = rgb.copy()
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        K = intr.to_matrix()
        dist = intr.to_dist_coeffs()

        ch_corners, ch_ids, _, _ = self._charuco_det.detectBoard(gray)
        if ch_ids is not None and len(ch_ids) >= min_corners:
            obj_pts, img_pts = self._board.matchImagePoints(ch_corners, ch_ids)
            if obj_pts is not None and len(obj_pts) >= min_corners:
                ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
                if ok:
                    R, _ = cv2.Rodrigues(rvec)
                    T_cb = make_transform(R, tvec.ravel())
                    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
                    err = np.linalg.norm(proj.reshape(-1, 2) - img_pts.reshape(-1, 2), axis=1)
                    reproj_px = float(np.sqrt(np.mean(err ** 2)))
                    vis = draw_charuco_corners_safe(vis, ch_corners, ch_ids)
                    cv2.drawFrameAxes(vis, K, dist, rvec, tvec, 0.05)
                    return (
                        True,
                        T_cb,
                        len(obj_pts),
                        round(reproj_px, 4),
                        vis,
                        f"ChArUco {len(obj_pts)} 角点 | 距相机 {float(tvec.ravel()[2]):.3f} m | 重投影 {reproj_px:.2f} px",
                    )

        corners, ids, _ = self._aruco_det.detectMarkers(gray)
        if ids is not None and len(ids) >= 1:
            half = self.board_spec.single_marker_len_m * 0.5
            obj_m = np.array(
                [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]],
                dtype=np.float64,
            )
            img_m = corners[0].reshape(4, 2).astype(np.float64)
            ok, rvec, tvec = cv2.solvePnP(obj_m, img_m, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                R, _ = cv2.Rodrigues(rvec)
                T_cb = make_transform(R, tvec.ravel())
                proj, _ = cv2.projectPoints(obj_m, rvec, tvec, K, dist)
                err = np.linalg.norm(proj.reshape(-1, 2) - img_m.reshape(-1, 2), axis=1)
                reproj_px = float(np.sqrt(np.mean(err ** 2)))
                cv2.aruco.drawDetectedMarkers(vis, corners, ids)
                cv2.drawFrameAxes(vis, K, dist, rvec, tvec, 0.04)
                return (
                    True,
                    T_cb,
                    4,
                    round(reproj_px, 4),
                    vis,
                    f"单 ArUco #{int(ids[0][0])} | 距相机 {float(tvec.ravel()[2]):.3f} m | 重投影 {reproj_px:.2f} px",
                )

        return False, None, 0, 0.0, vis, "未检测到 ChArUco / ArUco 标定板"

    def add_sample(
        self,
        T_base_link6: np.ndarray,
        T_cam_board: np.ndarray,
        joints_deg: Optional[Sequence[float]] = None,
        n_corners: int = 8,
        reproj_px: float = 0.0,
        source: str = "ChArUco",
        check_diversity: bool = True,
        min_angle_deg: float = 4.0,
        min_trans_mm: float = 12.0,
    ) -> Tuple[bool, str]:
        T_bg = validate_se3_matrix(T_base_link6, name="T_base_link6")
        T_cb = validate_se3_matrix(T_cam_board, name="T_cam_board")

        if check_diversity:
            for s in self.samples:
                R_rel = s.T_base_link6[:3, :3].T @ T_bg[:3, :3]
                ang = float(np.rad2deg(np.arccos(np.clip(0.5 * (np.trace(R_rel) - 1.0), -1.0, 1.0))))
                dist_mm = float(np.linalg.norm(s.T_base_link6[:3, 3] - T_bg[:3, 3]) * 1000.0)
                if ang < min_angle_deg and dist_mm < min_trans_mm:
                    return (
                        False,
                        f"姿态与已有样本过于接近 (Δ角度={ang:.1f}°, Δ位移={dist_mm:.1f}mm)，请明显改变俯仰/偏航角后再采",
                    )

        self.samples.append(
            HandEyeSample(
                T_base_link6=T_bg.copy(),
                T_cam_board=T_cb.copy(),
                joints_deg=[float(a) for a in (joints_deg[:6] if joints_deg else [0.0] * 6)],
                n_corners=int(n_corners),
                reproj_px=float(reproj_px),
                source=str(source),
            )
        )
        return True, f"已采集第 {len(self.samples)} 组手眼样本（建议 8~15 组覆盖多角度）"

    def _serialize_samples_list(self) -> List[Dict[str, Any]]:
        return [
            {
                "T_base_link6": s.T_base_link6.tolist(),
                "T_cam_board": s.T_cam_board.tolist(),
                "joints_deg": [float(a) for a in s.joints_deg],
                "n_corners": int(s.n_corners),
                "source": s.source,
                "reproj_px": round(float(s.reproj_px), 4),
            }
            for s in self.samples
        ]

    def load_samples_json(self, json_path: str | Path) -> int:
        """
        加载手眼配对样本：
          - V2 溯源封包（dict）：校验 `schema_version=="2.0"`、`provenance`、`mount_mode`、
            `samples_sha256`（样本数组）以及 `envelope_sha256`（`{provenance, samples}` 联合摘要）；
          - 历史裸列表（list）：标记 `samples_origin="legacy_bare_list"`、`samples_provenance=None`，
            禁止无人工核验时直接绑定身份。
        """
        p = Path(json_path)
        raw_bytes = p.read_bytes()
        file_sha = hashlib.sha256(raw_bytes).hexdigest()
        raw = json.loads(raw_bytes.decode("utf-8"))

        self.clear()
        self.samples_file_sha256 = file_sha

        if isinstance(raw, dict):
            sv = raw.get("schema_version")
            if sv != SAMPLES_SCHEMA_VERSION:
                raise ValueError(f"不支持的手眼样本封包版本 schema_version={sv!r}（期望 {SAMPLES_SCHEMA_VERSION!r}）")
            raw_prov = raw.get("provenance")
            prov = HandEyeSamplesProvenance.from_dict(raw_prov)
            if prov.mount_mode != self.mount_mode:
                raise ValueError(
                    f"样本封包构型 provenance.mount_mode={prov.mount_mode!r} 与求解器构型 {self.mount_mode!r} 冲突"
                )
            samples_list = raw.get("samples")
            if not isinstance(samples_list, list):
                raise ValueError("V2 样本封包缺少合法的 samples 列表")

            expected_samples_sha = str(raw.get("samples_sha256", "") or "").strip().lower()
            actual_samples_sha = compute_samples_payload_sha256(samples_list)
            if not expected_samples_sha or expected_samples_sha != actual_samples_sha:
                raise ValueError(
                    f"V2 样本数组校验失败：samples_sha256={expected_samples_sha[:16]}... "
                    f"!= 实际 {actual_samples_sha[:16]}..."
                )

            expected_env_sha = str(raw.get("envelope_sha256", "") or "").strip().lower()
            actual_env_sha = compute_envelope_payload_sha256(raw_prov, samples_list)
            if not expected_env_sha or expected_env_sha != actual_env_sha:
                raise ValueError(
                    f"V2 封包元信息/样本联合校验失败（检出 provenance 或 samples 被修改）："
                    f"envelope_sha256={expected_env_sha[:16]}... != 实际 {actual_env_sha[:16]}..."
                )

            self.samples_origin = "v2_envelope"
            self.samples_provenance = prov
            self.samples_envelope_sha256 = actual_env_sha
        elif isinstance(raw, list):
            samples_list = raw
            self.samples_origin = "legacy_bare_list"
            self.samples_provenance = None
            self.samples_envelope_sha256 = ""
        else:
            raise ValueError(f"手眼样本 JSON 格式无效: {p}")

        for item in samples_list:
            self.samples.append(
                HandEyeSample(
                    T_base_link6=validate_se3_matrix(item["T_base_link6"], name="sample.T_base_link6"),
                    T_cam_board=validate_se3_matrix(item["T_cam_board"], name="sample.T_cam_board"),
                    joints_deg=[float(a) for a in item.get("joints_deg", [0.0] * 6)[:6]],
                    n_corners=int(item.get("n_corners", 12)),
                    reproj_px=float(item.get("reproj_px", 0.0)),
                    source=str(item.get("source", "ChArUco")),
                )
            )
        return len(self.samples)

    def save_samples_json(
        self,
        out_path: str | Path,
        *,
        provenance: Optional[HandEyeSamplesProvenance] = None,
    ) -> Path:
        p = Path(out_path)
        p.parent.mkdir(parents=True, exist_ok=True)
        samples_list = self._serialize_samples_list()
        if provenance is not None:
            prov_dict = provenance.to_dict()
            envelope = {
                "schema_version": SAMPLES_SCHEMA_VERSION,
                "provenance": prov_dict,
                "samples_sha256": compute_samples_payload_sha256(samples_list),
                "envelope_sha256": compute_envelope_payload_sha256(prov_dict, samples_list),
                "samples": samples_list,
            }
            text = json.dumps(envelope, indent=2, ensure_ascii=False)
        else:
            text = json.dumps(samples_list, indent=2, ensure_ascii=False)
        p.write_text(text, encoding="utf-8")
        return p

    def solve(
        self,
        *,
        min_samples: int = 4,
        run_leave_one_out: bool = True,
        camera_serial_bound: str = "",
        mount_id: str = "",
        mount_revision: str = "",
        extrinsic_source: Optional[str] = None,
        samples_sha256: str = "",
        attestation: Optional[Dict[str, str]] = None,
    ) -> HandEyeSolveResult:
        """
        对比 4 种经典 OpenCV 手眼算法，按未舍入四角联合闭环 RMSE 择优并附 LOO 验证。
        重要（阻断项 A）：依据 `self.samples_origin` 自动裁定外参来源与绑定合法性：
          - `legacy_bare_list` 无 `attestation` 时禁止直接绑定设备/安装身份；
          - `v2_envelope` 必须与 `self.samples_provenance` 完全一致，禁止外部标签覆盖。
        """
        if len(self.samples) < min_samples:
            return HandEyeSolveResult(
                ok=False,
                extrinsics=None,
                comparison=[],
                message=f"至少需要 {min_samples} 组不同旋转姿态的手眼样本（当前仅 {len(self.samples)} 组）",
            )

        # 依据实际加载的样本来源决定最终外参来源与绑定三元组
        req_serial = str(camera_serial_bound or "").strip()
        req_mount_id = str(mount_id or "").strip()
        req_mount_rev = str(mount_revision or "").strip()
        eff_attestation_ref = ""
        eff_attestation_sha = ""
        eff_env_sha = ""

        if self.samples_origin == "legacy_bare_list":
            if attestation is None:
                if req_serial or req_mount_id or req_mount_rev or extrinsic_source in (
                    "hand_eye_solver",
                    "legacy_samples_attested",
                ):
                    raise ValueError(
                        "拒绝直接绑定历史裸列表样本：该样本缺少设备/安装/内参溯源，"
                        "未经独立人工核验 (attestation) 不得宣称为已绑定外参！"
                    )
                eff_source = "legacy_unverified_samples"
                eff_serial = ""
                eff_mount_id = ""
                eff_mount_rev = ""
                eff_samples_sha = self.samples_file_sha256
            else:
                # 核验传入的 attestation 与当前样本文件字节摘要、构型一致
                if str(attestation.get("samples_file_sha256", "")).lower() != self.samples_file_sha256.lower():
                    raise ValueError("attestation.samples_file_sha256 与已加载样本文件不匹配")
                if attestation.get("mount_mode") != self.mount_mode:
                    raise ValueError("attestation.mount_mode 与求解器构型冲突")
                att_sha = str(attestation.get("attestation_file_sha256", "") or "").strip()
                if not is_valid_sha256_hex(att_sha):
                    raise ValueError("attestation 缺少合法 64 位 attestation_file_sha256")
                eff_source = "legacy_samples_attested"
                eff_serial = str(attestation["camera_serial"]).strip()
                eff_mount_id = str(attestation["mount_id"]).strip()
                eff_mount_rev = str(attestation["mount_revision"]).strip()
                eff_samples_sha = self.samples_file_sha256
                eff_attestation_ref = str(attestation.get("attestation_file", "")).strip()
                eff_attestation_sha = att_sha
        elif self.samples_origin == "v2_envelope":
            assert self.samples_provenance is not None
            prov = self.samples_provenance
            if req_serial and req_serial != prov.camera_serial:
                raise ValueError(f"传入 camera_serial_bound={req_serial!r} 与 V2 样本溯源 {prov.camera_serial!r} 冲突")
            if req_mount_id and req_mount_id != prov.mount_id:
                raise ValueError(f"传入 mount_id={req_mount_id!r} 与 V2 样本溯源 {prov.mount_id!r} 冲突")
            if req_mount_rev and req_mount_rev != prov.mount_revision:
                raise ValueError(f"传入 mount_revision={req_mount_rev!r} 与 V2 样本溯源 {prov.mount_revision!r} 冲突")
            eff_source = "hand_eye_solver"
            eff_serial = prov.camera_serial
            eff_mount_id = prov.mount_id
            eff_mount_rev = prov.mount_revision
            eff_samples_sha = self.samples_file_sha256
            eff_env_sha = self.samples_envelope_sha256
        else:
            # in_memory（合成/离线回归）
            eff_source = extrinsic_source or "hand_eye_solver"
            eff_serial = req_serial
            eff_mount_id = req_mount_id
            eff_mount_rev = req_mount_rev
            eff_samples_sha = str(samples_sha256 or "").strip() or compute_samples_payload_sha256(
                self._serialize_samples_list()
            )

        if self.mount_mode == "eye_in_hand":
            robot_Ts = [s.T_base_link6 for s in self.samples]
            parent_frame = "link6"
        else:
            robot_Ts = [invert_transform(s.T_base_link6) for s in self.samples]
            parent_frame = "base_link"

        cam_board_Ts = [s.T_cam_board for s in self.samples]
        board_corners_m = get_board_outer_corners_m(self.board_spec)

        candidates: List[Dict[str, Any]] = []
        for mname, mflag in HAND_EYE_METHODS:
            T_x = _solve_single_opencv_method(robot_Ts, cam_board_Ts, mflag)
            if T_x is None:
                continue

            metrics = _evaluate_in_sample_metrics(robot_Ts, cam_board_Ts, T_x, board_corners_m)
            loo = (
                _evaluate_leave_one_out(robot_Ts, cam_board_Ts, mflag, board_corners_m)
                if run_leave_one_out
                else {
                    "loo_corner_rmse_mm_raw": None,
                    "loo_worst_pose_index": None,
                    "loo_worst_pose_rmse_mm_raw": None,
                    "loo_solve_failures": 0,
                    "loo_folds_evaluated": 0,
                }
            )
            candidates.append(
                {
                    "method": mname,
                    "T_parent_cam_cv": T_x,
                    **metrics,
                    **loo,
                    "pos_mm": [round(float(v * 1000.0), 2) for v in T_x[:3, 3]],
                    "rpy_deg": rot_to_rpy_deg(T_x[:3, :3]),
                }
            )

        if not candidates:
            return HandEyeSolveResult(
                ok=False,
                extrinsics=None,
                comparison=[],
                message="4 种手眼算法均解算失败，请增加旋转轴多样性后重试",
            )

        candidates.sort(
            key=lambda c: (
                c["corner_rmse_mm_raw"],
                c["rmse_mm_raw"],
                c["rot_std_deg_raw"],
            )
        )
        best = candidates[0]

        comparison_public = [
            {
                "method": c["method"],
                "corner_rmse_mm": round(float(c["corner_rmse_mm_raw"]), 4),
                "corner_max_error_mm": round(float(c["corner_max_error_mm_raw"]), 4),
                "rmse_mm": round(float(c["rmse_mm_raw"]), 4),
                "max_error_mm": round(float(c["max_error_mm_raw"]), 4),
                "rot_std_deg": round(float(c["rot_std_deg_raw"]), 4),
                "loo_corner_rmse_mm": (
                    round(float(c["loo_corner_rmse_mm_raw"]), 4) if c["loo_corner_rmse_mm_raw"] is not None else None
                ),
                "loo_worst_pose_index": c["loo_worst_pose_index"],
                "loo_worst_pose_rmse_mm": (
                    round(float(c["loo_worst_pose_rmse_mm_raw"]), 4)
                    if c["loo_worst_pose_rmse_mm_raw"] is not None
                    else None
                ),
                "loo_solve_failures": int(c["loo_solve_failures"]),
                "pos_mm": c["pos_mm"],
                "rpy_deg": c["rpy_deg"],
            }
            for c in candidates
        ]

        ext = ExtrinsicCalibration(
            mount_mode=self.mount_mode,
            parent_frame=parent_frame,
            T_parent_cam_cv=best["T_parent_cam_cv"],
            calibrated=True,
            source=eff_source,
            method=f"charuco_{self.mount_mode}_{best['method'].lower()}",
            rmse_mm=round(float(best["rmse_mm_raw"]), 4),
            corner_rmse_mm=round(float(best["corner_rmse_mm_raw"]), 4),
            corner_max_error_mm=round(float(best["corner_max_error_mm_raw"]), 4),
            loo_corner_rmse_mm=(
                round(float(best["loo_corner_rmse_mm_raw"]), 4) if best["loo_corner_rmse_mm_raw"] is not None else None
            ),
            loo_worst_pose_index=best["loo_worst_pose_index"],
            loo_worst_pose_rmse_mm=(
                round(float(best["loo_worst_pose_rmse_mm_raw"]), 4)
                if best["loo_worst_pose_rmse_mm_raw"] is not None
                else None
            ),
            loo_solve_failures=int(best["loo_solve_failures"]),
            max_error_mm=round(float(best["max_error_mm_raw"]), 4),
            rot_std_deg=round(float(best["rot_std_deg_raw"]), 4),
            num_samples=len(self.samples),
            camera_serial_bound=eff_serial,
            mount_id=eff_mount_id,
            mount_revision=eff_mount_rev,
            samples_sha256=eff_samples_sha,
            samples_envelope_sha256=eff_env_sha,
            attestation_ref=eff_attestation_ref,
            attestation_sha256=eff_attestation_sha,
            algorithm_comparison=comparison_public,
        )

        cmp_str = " | ".join(
            f"{c['method']}:Corner={c['corner_rmse_mm']:.2f}mm/Origin={c['rmse_mm']:.2f}mm"
            + (f"/LOO={c['loo_corner_rmse_mm']:.2f}mm" if c["loo_corner_rmse_mm"] is not None else "")
            for c in comparison_public
        )
        loo_str = (
            f" | LOO四角RMSE={ext.loo_corner_rmse_mm:.2f} mm (最差姿态 #{ext.loo_worst_pose_index}: "
            f"{ext.loo_worst_pose_rmse_mm:.2f} mm, 求解失败={ext.loo_solve_failures})"
            if ext.loo_corner_rmse_mm is not None
            else ""
        )
        msg = (
            f"手眼标定成功 [{self.mount_mode}] ({len(self.samples)} 组, 最优 {best['method']}) | "
            f"四角联合RMSE={ext.corner_rmse_mm:.2f} mm (Max {ext.corner_max_error_mm:.2f} mm) | "
            f"样本内原点离散度={ext.rmse_mm:.2f} mm (非绝对精度/安全余量) | "
            f"RotRMS={ext.rot_std_deg:.2f}°{loo_str}\n"
            f"位置={best['pos_mm']} mm, RPY={best['rpy_deg']}°\n"
            f"4 算法对比: {cmp_str}"
        )
        return HandEyeSolveResult(ok=True, extrinsics=ext, comparison=comparison_public, message=msg)
