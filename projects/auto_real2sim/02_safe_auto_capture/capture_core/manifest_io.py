"""
capture_core/manifest_io.py — 契约 2 (`capture_manifest.json` v1.0) 分层强校验与读写引擎（M2.2）

严格分离 4 层判定（落实 M2 / M2.1 复审全部阻断项）：
    1. **可归档结构校验 (`CaptureManifest.from_dict / validate`)**：
       - 拒绝非 64 位十六进制 SHA-256、递归拒绝任意 `NaN/Inf`、拒绝缺失必需列表键；
       - 保留 `plan_executable=False` 的失败清单用于离线诊断；
       - 一旦声明 `plan_executable=True`，强制内部强自洽：
         * `provenance_bindings` 必含 `planning_config_path/sha256`、`mjcf_path/sha256`、`gripper_state`、
           `interpolation_spec`、`tool_versions`（含 `python/mujoco/opencv/numpy`）；
         * 桌面发现必须 `ok=True`；视角非空、ID 唯一、计数与门槛一致、已接受视角必含合法 6 轴关节与 SE(3)；
         * 过渡段必构成完整闭合路径 `safe_park_start → accepted_tour_order → safe_park_end`，且每段强制包含：
           合法 6 轴起止关节与段间连续、与视角关节一致、`samples_checked == samples_planned > 0`、
           实测采样步长 `<= 2.0°`、非空 `command_waypoints_deg`（数量/单步上限/末路点对齐终点）、
           几何距离满足桌面与自碰正间隙阈值并与 `planning_summary` 重算最小值一致；
         * 帧时间戳满足同步偏差容限。
    2. **可信输入绑定核验 (`verify_manifest_trusted_bindings`)**：
       - 对 `camera_profile.yaml` 重算原始字节 SHA-256，复用 M1 `require_profile_ready_for_capture(..., require_depth=True)`
         并核对 `eye_in_hand` + `parent_frame='link6'`；
       - 对权威 `safety_limits.yaml` 重算字节 SHA-256，并核对起止停泊姿态与权威 `safe_park_joints_deg` 一致、
         全部关节在软限位内、单步/速度不超过权威上限；
       - 对规划配置 YAML 与官方 Alicia-M MJCF 资产重算字节 SHA-256；
       - 核验每个已接受视角的 `T_base_link6_fk @ T_link6_cam_cv == T_base_cam_cv_fk`。
    3. **离线规划可执行准入 (`validate_manifest_for_execution`)**：
       - 必须同时通过第 1 层与第 2 层；注意：本函数通过仅代表离线计划与可信输入绑定有效，**绝不**授予真机执行权。
    4. **M3 实采/合成数据可重建准入**：
       - 统一标准实采帧角色名为 `CAPTURE_FRAME_ROLE = "capture_frame"`（拒绝 `table_discovery_replay` 与非标准 `capture`）；
       - `validate_manifest_for_reconstruction`：排除 `dry_run=True`，校验帧 ID 唯一、`view_id` 属于已接受视角、
         `camera_serial` 与绑定相机一致、4×4 SE(3) `T_base_cam_cv_measured_interp`、合法曝光与时间域映射/同步误差、
         路径严格位于受信任 `run_dir` 内（防 `..` 穿越）、SHA-256 字节一致，并按真实图像/NumPy 格式解码核验尺寸、
         浮点深度类型、米制单位与有效范围；
       - `validate_manifest_for_synthetic_reconstruction`：独立的合成数据开发验证入口（`dry_run=True` +
         `role="synthetic_capture_frame"`），复用同样严格的格式解码与几何一致性校验。
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

from shared.env_guard import SAFETY_YAML_PATH

from calibration.profile_io import (
    compute_profile_file_sha256,
    is_valid_sha256_hex,
    load_camera_profile,
    require_profile_ready_for_capture,
    validate_se3_matrix,
)
from cameras.base import require_finite_float, require_strict_bool
from studio.core.smooth_motion import user_speed_to_rad_s

MANIFEST_SCHEMA_VERSION = "1.0"
VALID_CAPTURE_MODES = ("orbit_3d", "recognition")
DEFAULT_MAX_SYNC_SKEW_MS = 50.0
DEFAULT_TABLE_CONTACT_MARGIN_MM = 2.0
DEFAULT_SELF_CONTACT_MARGIN_MM = 1.0

# 统一帧角色约定（契约 2 v1.0）
REPLAY_FRAME_ROLE = "table_discovery_replay"
CAPTURE_FRAME_ROLE = "capture_frame"
SYNTHETIC_CAPTURE_FRAME_ROLE = "synthetic_capture_frame"

DEFAULT_TIME_BASE_MAP: Dict[str, str] = {
    "unix_epoch_s": "unix_seconds",
    "unix_seconds": "unix_seconds",
    "monotonic_s": "perf_counter_seconds",
    "perf_counter_seconds": "perf_counter_seconds",
}


def compute_file_sha256(path: str | Path) -> str:
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"找不到文件: {p}")
    return hashlib.sha256(p.read_bytes()).hexdigest()


def _require_strict_int(val: Any, name: str, *, min_value: Optional[int] = None) -> int:
    if isinstance(val, bool) or not isinstance(val, (int, np.integer)):
        raise ValueError(f"{name} 必须为整数，当前为 {val!r}")
    iv = int(val)
    if min_value is not None and iv < min_value:
        raise ValueError(f"{name}={iv} 小于下限 {min_value}")
    return iv


def _require_vec6_deg(val: Any, name: str) -> np.ndarray:
    if not isinstance(val, list) or len(val) != 6:
        raise ValueError(f"{name} 必须为长度 6 的关节角度列表")
    return np.array([require_finite_float(x, f"{name}[{i}]") for i, x in enumerate(val)], dtype=np.float64)


def _assert_all_finite(obj: Any, path: str = "manifest") -> None:
    """递归拒绝任意位置的 NaN / Inf。"""
    if isinstance(obj, bool) or obj is None or isinstance(obj, str):
        return
    if isinstance(obj, (int, float, np.integer, np.floating)):
        if not math.isfinite(float(obj)):
            raise ValueError(f"{path} 包含非有限数值: {obj!r}")
        return
    if isinstance(obj, dict):
        for k, v in obj.items():
            _assert_all_finite(v, f"{path}.{k}")
        return
    if isinstance(obj, (list, tuple)):
        for idx, item in enumerate(obj):
            _assert_all_finite(item, f"{path}[{idx}]")
        return


def _atomic_write_json(path: Path, payload: Dict[str, Any]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False)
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
    return path


@dataclass
class CaptureManifest:
    """契约 2：`capture_manifest.json` (v1.0) 标准结构与内部强一致性校验。"""

    run_id: str
    mode: str
    dry_run: bool
    plan_executable: bool
    camera_profile_path: str
    camera_profile_file_sha256: str
    safety_limits_path: str
    safety_limits_sha256: str
    table_discovery: Dict[str, Any]
    planning_summary: Dict[str, Any]
    viewpoints: List[Dict[str, Any]]
    transitions: List[Dict[str, Any]]
    frames: List[Dict[str, Any]]
    provenance_bindings: Dict[str, Any] = field(default_factory=dict)
    time_base: Dict[str, Any] = field(
        default_factory=lambda: {
            "epoch_unit": "unix_seconds",
            "monotonic_unit": "perf_counter_seconds",
            "time_base_map": dict(DEFAULT_TIME_BASE_MAP),
        }
    )
    schema_version: str = MANIFEST_SCHEMA_VERSION
    created_at: str = field(default_factory=lambda: datetime.now().isoformat(timespec="seconds"))
    notes: str = ""

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        if self.schema_version != MANIFEST_SCHEMA_VERSION:
            raise ValueError(f"不支持的 capture_manifest schema_version={self.schema_version!r}")
        if self.mode not in VALID_CAPTURE_MODES:
            raise ValueError(f"mode 必须为 {VALID_CAPTURE_MODES} 之一，当前为 {self.mode!r}")
        require_strict_bool(self.dry_run, "dry_run")
        require_strict_bool(self.plan_executable, "plan_executable")

        if not is_valid_sha256_hex(self.camera_profile_file_sha256):
            raise ValueError(
                f"camera_profile_file_sha256 必须为合法 64 位十六进制 SHA-256: {self.camera_profile_file_sha256!r}"
            )
        if not is_valid_sha256_hex(self.safety_limits_sha256):
            raise ValueError(
                f"safety_limits_sha256 必须为合法 64 位十六进制 SHA-256: {self.safety_limits_sha256!r}"
            )

        if not isinstance(self.table_discovery, dict):
            raise ValueError("table_discovery 必须为 dict")
        if not isinstance(self.planning_summary, dict):
            raise ValueError("planning_summary 必须为 dict")
        if not isinstance(self.viewpoints, list):
            raise ValueError("viewpoints 必须为 list")
        if not isinstance(self.transitions, list):
            raise ValueError("transitions 必须为 list")
        if not isinstance(self.frames, list):
            raise ValueError("frames 必须为 list")
        if not isinstance(self.provenance_bindings, dict):
            raise ValueError("provenance_bindings 必须为 dict")
        if not isinstance(self.time_base, dict):
            raise ValueError("time_base 必须为 dict")

        # 递归拒绝所有 NaN / Inf
        _assert_all_finite(
            {
                "table_discovery": self.table_discovery,
                "planning_summary": self.planning_summary,
                "viewpoints": self.viewpoints,
                "transitions": self.transitions,
                "frames": self.frames,
                "provenance_bindings": self.provenance_bindings,
                "time_base": self.time_base,
            }
        )

        # 校验 frames 的时间域与时间戳同步规则（对已宣称可执行的清单强拦截 bad_time）
        sync_policy = self.provenance_bindings.get("sync_policy") or {}
        if not isinstance(sync_policy, dict):
            raise ValueError("provenance_bindings.sync_policy 必须为 dict")
        max_skew_ms = require_finite_float(
            sync_policy.get("max_timestamp_skew_ms", DEFAULT_MAX_SYNC_SKEW_MS),
            "provenance_bindings.sync_policy.max_timestamp_skew_ms",
            strictly_positive=True,
        )
        for idx, fr in enumerate(self.frames):
            if not isinstance(fr, dict):
                raise ValueError(f"frames[{idx}] 必须为 dict")
            if "timestamp_s" not in fr or "robot_timestamp_s" not in fr:
                raise ValueError(f"frames[{idx}] 缺少 timestamp_s 或 robot_timestamp_s")
            t_cam = require_finite_float(fr["timestamp_s"], f"frames[{idx}].timestamp_s")
            t_rob = require_finite_float(fr["robot_timestamp_s"], f"frames[{idx}].robot_timestamp_s")
            if not str(fr.get("time_base", "") or "").strip():
                raise ValueError(f"frames[{idx}] 缺少非空 time_base")
            skew_ms = abs(t_cam - t_rob) * 1000.0
            if self.plan_executable and skew_ms > max_skew_ms:
                raise ValueError(
                    f"frames[{idx}] 相机与机械臂时间偏差 {skew_ms:.2f}ms 超过同步阈值 {max_skew_ms:.1f}ms"
                )

        # 失败归档清单允许保留部分诊断信息退出；可执行清单必须满足全部内部强一致性！
        if not self.plan_executable:
            return

        # 0. 可执行清单必须具备完整的 provenance_bindings（拦截 no_bindings）
        pb = self.provenance_bindings
        for path_key, sha_key in (
            ("planning_config_path", "planning_config_sha256"),
            ("mjcf_path", "mjcf_sha256"),
        ):
            if not str(pb.get(path_key, "") or "").strip():
                raise ValueError(f"plan_executable=True 时 provenance_bindings 缺少非空 '{path_key}'")
            if not is_valid_sha256_hex(pb.get(sha_key)):
                raise ValueError(f"plan_executable=True 时 provenance_bindings.{sha_key} 必须为合法 64 位 SHA-256")
        if not isinstance(pb.get("gripper_state"), dict) or not pb["gripper_state"]:
            raise ValueError("plan_executable=True 时 provenance_bindings 缺少有效 gripper_state")
        if not isinstance(pb.get("interpolation_spec"), dict) or not pb["interpolation_spec"]:
            raise ValueError("plan_executable=True 时 provenance_bindings 缺少有效 interpolation_spec")
        tv = pb.get("tool_versions")
        if not isinstance(tv, dict):
            raise ValueError("plan_executable=True 时 provenance_bindings 缺少 tool_versions 字典")
        for tk in ("python", "mujoco", "opencv", "numpy"):
            if not str(tv.get(tk, "") or "").strip():
                raise ValueError(f"plan_executable=True 时 provenance_bindings.tool_versions 缺少 '{tk}'")

        # 1. 桌面发现必须 ok=True
        if self.table_discovery.get("ok") is not True:
            raise ValueError("plan_executable=True 与 table_discovery.ok!=True 矛盾，拒绝接受")

        # 2. 视角列表非空、ID 唯一、计数与门槛一致、拒绝原因非空、已接受视角具备完整 6 轴关节与 FK SE(3)
        if not self.viewpoints:
            raise ValueError("plan_executable=True 但 viewpoints 为空，拒绝接受")

        seen_ids = set()
        accepted_ids_set = set()
        recomputed_accepted = 0
        recomputed_rejected = 0
        joints_by_vid: Dict[str, np.ndarray] = {}

        for idx, vp in enumerate(self.viewpoints):
            if not isinstance(vp, dict):
                raise ValueError(f"viewpoints[{idx}] 必须为 dict")
            vid = str(vp.get("view_id", "") or "").strip()
            if not vid:
                raise ValueError(f"viewpoints[{idx}] 缺少非空 view_id")
            if vid in seen_ids:
                raise ValueError(f"viewpoints 存在重复 view_id: {vid!r}")
            seen_ids.add(vid)

            st = vp.get("status")
            if st == "accepted":
                recomputed_accepted += 1
                accepted_ids_set.add(vid)
                q_arr = _require_vec6_deg(vp.get("joints_deg"), f"{vid}.joints_deg")
                joints_by_vid[vid] = q_arr
                if "T_base_link6_fk" not in vp or vp["T_base_link6_fk"] is None:
                    raise ValueError(f"已接受视角 {vid} 缺少 T_base_link6_fk")
                if "T_base_cam_cv_fk" not in vp or vp["T_base_cam_cv_fk"] is None:
                    raise ValueError(f"已接受视角 {vid} 缺少 T_base_cam_cv_fk")
                validate_se3_matrix(vp["T_base_link6_fk"], name=f"{vid}.T_base_link6_fk")
                validate_se3_matrix(vp["T_base_cam_cv_fk"], name=f"{vid}.T_base_cam_cv_fk")
            elif st == "rejected":
                recomputed_rejected += 1
                r_list = vp.get("rejection_reasons")
                if not isinstance(r_list, list) or not r_list:
                    raise ValueError(f"被拒绝视角 {vid} 必须记录非空 rejection_reasons")
            else:
                raise ValueError(f"视角 {vid} 状态无效: {st!r}")

        ps = self.planning_summary
        if _require_strict_int(ps.get("total_candidates"), "planning_summary.total_candidates") != len(self.viewpoints):
            raise ValueError("planning_summary.total_candidates 与 viewpoints 实际数量不一致")
        if _require_strict_int(ps.get("accepted_count"), "planning_summary.accepted_count") != recomputed_accepted:
            raise ValueError("planning_summary.accepted_count 与 viewpoints 实际通过数不一致")
        if _require_strict_int(ps.get("rejected_count"), "planning_summary.rejected_count") != recomputed_rejected:
            raise ValueError("planning_summary.rejected_count 与 viewpoints 实际拒绝数不一致")
        min_req = _require_strict_int(ps.get("min_required_views", 1), "planning_summary.min_required_views", min_value=1)
        if recomputed_accepted < min_req:
            raise ValueError(f"通过视角数 ({recomputed_accepted}) 小于门槛 ({min_req})，与 plan_executable=True 矛盾")

        tour_order = ps.get("accepted_tour_order")
        if not isinstance(tour_order, list) or len(tour_order) != recomputed_accepted or set(tour_order) != accepted_ids_set:
            raise ValueError("planning_summary.accepted_tour_order 与已接受视角集合不一致")

        table_margin_mm = require_finite_float(
            ps.get("table_contact_margin_mm", DEFAULT_TABLE_CONTACT_MARGIN_MM),
            "planning_summary.table_contact_margin_mm",
            strictly_positive=True,
        )
        self_margin_mm = require_finite_float(
            ps.get("self_contact_margin_mm", DEFAULT_SELF_CONTACT_MARGIN_MM),
            "planning_summary.self_contact_margin_mm",
            strictly_positive=True,
        )

        # 3. 过渡段必须构成完整连续闭合路径：safe_park_start -> tour_order[0] -> ... -> tour_order[-1] -> safe_park_end
        expected_nodes = ["safe_park_start", *tour_order, "safe_park_end"]
        expected_edges = list(zip(expected_nodes[:-1], expected_nodes[1:]))
        if len(self.transitions) != len(expected_edges):
            raise ValueError(
                f"transitions 段数 ({len(self.transitions)}) 与完整停泊往返路径 ({len(expected_edges)} 段) 不一致"
            )

        recomputed_all_safe = True
        first_q_start: Optional[np.ndarray] = None
        prev_q_end: Optional[np.ndarray] = None
        recomputed_min_table = float("inf")
        recomputed_min_self = float("inf")
        recomputed_max_sample_step = 0.0

        interp_spec = pb["interpolation_spec"]
        spec_interp_model = str(interp_spec.get("interpolation_model", "") or "").strip()
        if not spec_interp_model:
            raise ValueError("provenance_bindings.interpolation_spec 缺少非空 interpolation_model")
        spec_speed_param = require_finite_float(
            interp_spec.get("speed_param"), "provenance_bindings.interpolation_spec.speed_param", strictly_positive=True
        )
        spec_v_max_rad = require_finite_float(
            interp_spec.get("v_max_rad_s"), "provenance_bindings.interpolation_spec.v_max_rad_s", strictly_positive=True
        )
        spec_a_max = require_finite_float(
            interp_spec.get("a_max_rad_s2"), "provenance_bindings.interpolation_spec.a_max_rad_s2", strictly_positive=True
        )
        spec_j_max = require_finite_float(
            interp_spec.get("j_max_rad_s3"), "provenance_bindings.interpolation_spec.j_max_rad_s3", strictly_positive=True
        )
        summary_speed_param = require_finite_float(
            ps.get("capped_auto_speed_param"), "planning_summary.capped_auto_speed_param", strictly_positive=True
        )
        if abs(summary_speed_param - spec_speed_param) > 1e-2:
            raise ValueError(
                f"planning_summary.capped_auto_speed_param ({summary_speed_param}) "
                f"与 interpolation_spec.speed_param ({spec_speed_param}) 不一致"
            )

        for idx, (tr, (exp_from, exp_to)) in enumerate(zip(self.transitions, expected_edges)):
            if not isinstance(tr, dict):
                raise ValueError(f"transitions[{idx}] 必须为 dict")
            if tr.get("from_id") != exp_from or tr.get("to_id") != exp_to:
                raise ValueError(
                    f"transitions[{idx}] 有向路径断裂：期望 {exp_from}->{exp_to}，"
                    f"实际 {tr.get('from_id')}->{tr.get('to_id')}"
                )
            seg_safe = require_strict_bool(tr.get("safe"), f"transitions[{idx}].safe")
            recomputed_all_safe = recomputed_all_safe and seg_safe
            if not seg_safe:
                raise ValueError(f"transitions[{idx}] ({exp_from}->{exp_to}) safe=False，与 plan_executable=True 矛盾")

            # 强制 6 轴起止关节存在且逐段闭合（拦截 no_endpoints）
            if "q_start_deg" not in tr or "q_end_deg" not in tr:
                raise ValueError(f"transitions[{idx}] ({exp_from}->{exp_to}) 缺少必需的 q_start_deg 或 q_end_deg")
            q_s = _require_vec6_deg(tr["q_start_deg"], f"transitions[{idx}].q_start_deg")
            q_e = _require_vec6_deg(tr["q_end_deg"], f"transitions[{idx}].q_end_deg")
            if first_q_start is None:
                first_q_start = q_s
            if prev_q_end is not None and not np.allclose(prev_q_end, q_s, atol=1e-2):
                raise ValueError(f"transitions[{idx}] ({exp_from}->{exp_to}) 与前一段终点关节不连续")
            if exp_from in joints_by_vid and not np.allclose(q_s, joints_by_vid[exp_from], atol=1e-2):
                raise ValueError(f"transitions[{idx}] 起点关节与视角 {exp_from} 关节不一致")
            if exp_to in joints_by_vid and not np.allclose(q_e, joints_by_vid[exp_to], atol=1e-2):
                raise ValueError(f"transitions[{idx}] 终点关节与视角 {exp_to} 关节不一致")
            prev_q_end = q_e

            # 由端点独立计算最大轴跨度，并核对 max_joint_span_deg
            computed_span_deg = float(np.max(np.abs(q_e - q_s)))
            declared_span_deg = require_finite_float(
                tr.get("max_joint_span_deg"), f"transitions[{idx}].max_joint_span_deg"
            )
            if abs(declared_span_deg - computed_span_deg) > 1e-2:
                raise ValueError(
                    f"transitions[{idx}] ({exp_from}->{exp_to}) max_joint_span_deg={declared_span_deg:.3f}° "
                    f"与端点实算最大轴跨度 {computed_span_deg:.3f}° 不一致"
                )

            # 强制完整采样检验与端点跨度覆盖核验（采样序列不含起点、以终点结束，共 samples_checked 个相邻校验间隔）
            samples_checked = _require_strict_int(
                tr.get("samples_checked"), f"transitions[{idx}].samples_checked", min_value=1
            )
            samples_planned = _require_strict_int(
                tr.get("samples_planned"), f"transitions[{idx}].samples_planned", min_value=1
            )
            if samples_checked < samples_planned:
                raise ValueError(
                    f"transitions[{idx}] ({exp_from}->{exp_to}) 未完成全部计划样本检验 "
                    f"(samples_checked={samples_checked} < samples_planned={samples_planned})"
                )
            sampling_limit = require_finite_float(
                tr.get("sampling_step_deg", 2.0), f"transitions[{idx}].sampling_step_deg", strictly_positive=True
            )
            if sampling_limit > 2.0 + 1e-6:
                raise ValueError(f"transitions[{idx}] sampling_step_deg={sampling_limit} 超过硬上限 2.0°")

            # 强制记录实测最大相邻步长（拦截 missing_step），且与跨度及检查间隔数满足三角不等式（拦截 sample_count）
            if "max_actual_sample_step_deg" not in tr or tr["max_actual_sample_step_deg"] is None:
                raise ValueError(f"transitions[{idx}] ({exp_from}->{exp_to}) 缺少必需字段 max_actual_sample_step_deg")
            actual_step = require_finite_float(
                tr["max_actual_sample_step_deg"], f"transitions[{idx}].max_actual_sample_step_deg"
            )
            eff_step_cap = min(sampling_limit, 2.0)
            if actual_step < 0.0 or actual_step > eff_step_cap + 1e-2:
                raise ValueError(
                    f"transitions[{idx}] 实际最大相邻采样步长 {actual_step:.4f}° 超过允许上限 {eff_step_cap:.2f}°"
                )
            if samples_checked * eff_step_cap + 1e-2 < computed_span_deg:
                raise ValueError(
                    f"transitions[{idx}] ({exp_from}->{exp_to}) 校验间隔数不足以覆盖端点跨度："
                    f"{samples_checked} × {eff_step_cap:.2f}° = {samples_checked * eff_step_cap:.2f}° < {computed_span_deg:.3f}°"
                )
            if samples_checked * actual_step + 1e-2 < computed_span_deg:
                raise ValueError(
                    f"transitions[{idx}] ({exp_from}->{exp_to}) 校验间隔数与实测步长矛盾："
                    f"{samples_checked} × {actual_step:.4f}° = {samples_checked * actual_step:.3f}° < {computed_span_deg:.3f}°"
                )
            recomputed_max_sample_step = max(recomputed_max_sample_step, actual_step)

            # 强制记录正有限速度参数、物理角速度与插补元信息一致性（拦截 missing_speed / zero_speed）
            if "speed_param" not in tr or tr["speed_param"] is None:
                raise ValueError(f"transitions[{idx}] ({exp_from}->{exp_to}) 缺少必需字段 speed_param")
            tr_speed = require_finite_float(
                tr["speed_param"], f"transitions[{idx}].speed_param", strictly_positive=True
            )
            tr_v_rad = require_finite_float(
                tr.get("v_max_rad_s"), f"transitions[{idx}].v_max_rad_s", strictly_positive=True
            )
            tr_v_deg = require_finite_float(
                tr.get("v_max_deg_s"), f"transitions[{idx}].v_max_deg_s", strictly_positive=True
            )
            tr_a_max = require_finite_float(
                tr.get("a_max_rad_s2"), f"transitions[{idx}].a_max_rad_s2", strictly_positive=True
            )
            tr_j_max = require_finite_float(
                tr.get("j_max_rad_s3"), f"transitions[{idx}].j_max_rad_s3", strictly_positive=True
            )
            expected_v_rad = user_speed_to_rad_s(tr_speed, min_rad_s=0.12, max_rad_s=1.25)
            if abs(tr_v_rad - expected_v_rad) > 1e-3:
                raise ValueError(
                    f"transitions[{idx}] v_max_rad_s ({tr_v_rad}) 与 speed_param ({tr_speed}) 换算值 ({expected_v_rad}) 不一致"
                )
            if abs(tr_v_deg - math.degrees(tr_v_rad)) > 0.05:
                raise ValueError(
                    f"transitions[{idx}] v_max_deg_s ({tr_v_deg}) 与 v_max_rad_s ({tr_v_rad}) 不一致"
                )
            if abs(tr_speed - spec_speed_param) > 1e-2 or abs(tr_v_rad - spec_v_max_rad) > 1e-3:
                raise ValueError(
                    f"transitions[{idx}] 速度参数 ({tr_speed}, {tr_v_rad} rad/s) "
                    f"与 interpolation_spec ({spec_speed_param}, {spec_v_max_rad} rad/s) 不一致"
                )
            if abs(tr_a_max - spec_a_max) > 1e-3 or abs(tr_j_max - spec_j_max) > 1e-3:
                raise ValueError(f"transitions[{idx}] 加速度/加加速度上限与 interpolation_spec 不一致")
            tr_interp_model = str(tr.get("interpolation_model", "") or "").strip()
            if tr_interp_model != spec_interp_model:
                raise ValueError(
                    f"transitions[{idx}] interpolation_model={tr_interp_model!r} "
                    f"与 interpolation_spec={spec_interp_model!r} 不一致"
                )

            # 强制几何安全阈值（拦截 negative_gap）
            td_mm = require_finite_float(
                tr.get("min_table_geom_dist_mm"), f"transitions[{idx}].min_table_geom_dist_mm"
            )
            sd_mm = require_finite_float(
                tr.get("min_self_geom_dist_mm"), f"transitions[{idx}].min_self_geom_dist_mm"
            )
            if td_mm < table_margin_mm:
                raise ValueError(
                    f"transitions[{idx}] ({exp_from}->{exp_to}) 最小桌距 {td_mm:.3f}mm < 阈值 {table_margin_mm:.3f}mm"
                )
            if sd_mm < self_margin_mm:
                raise ValueError(
                    f"transitions[{idx}] ({exp_from}->{exp_to}) 最小自碰距 {sd_mm:.3f}mm < 阈值 {self_margin_mm:.3f}mm"
                )
            recomputed_min_table = min(recomputed_min_table, td_mm)
            recomputed_min_self = min(recomputed_min_self, sd_mm)

            # 强制命令路点非空、数量/相邻步长/末路点与终点一致（拦截 no_waypoints）
            wps = tr.get("command_waypoints_deg")
            if not isinstance(wps, list) or len(wps) == 0:
                raise ValueError(f"transitions[{idx}] ({exp_from}->{exp_to}) command_waypoints_deg 不得为空")
            wp_count = _require_strict_int(
                tr.get("command_waypoints_count"), f"transitions[{idx}].command_waypoints_count", min_value=1
            )
            if wp_count != len(wps):
                raise ValueError(
                    f"transitions[{idx}] command_waypoints_count={wp_count} 与实际路点数 {len(wps)} 不一致"
                )
            max_single_step = require_finite_float(
                tr.get("max_single_step_deg"), f"transitions[{idx}].max_single_step_deg", strictly_positive=True
            )
            prev_wp = q_s
            for w_idx, wp in enumerate(wps):
                wp_arr = _require_vec6_deg(wp, f"transitions[{idx}].command_waypoints_deg[{w_idx}]")
                step_delta = float(np.max(np.abs(wp_arr - prev_wp)))
                if step_delta > max_single_step + 1e-2:
                    raise ValueError(
                        f"transitions[{idx}] 路点[{w_idx}] 相邻关节步长 {step_delta:.3f}° 超过单步上限 {max_single_step:.3f}°"
                    )
                prev_wp = wp_arr
            if not np.allclose(prev_wp, q_e, atol=1e-2):
                raise ValueError(f"transitions[{idx}] 最后一个命令路点与终点关节 q_end_deg 不一致")

        # 停泊往返闭环检查：起点停泊与终点停泊必须一致
        assert first_q_start is not None and prev_q_end is not None
        if not np.allclose(first_q_start, prev_q_end, atol=1e-2):
            raise ValueError("transitions 起始停泊姿态与终止停泊姿态不一致，往返未闭合")

        if ps.get("all_transitions_safe") is not True or not recomputed_all_safe:
            raise ValueError("planning_summary.all_transitions_safe 与逐段重算结果矛盾")
        if _require_strict_int(ps.get("transitions_checked"), "planning_summary.transitions_checked") != len(
            self.transitions
        ):
            raise ValueError("planning_summary.transitions_checked 与 transitions 实际段数不一致")

        # 核验 planning_summary 记录的全程最小几何距离与最大相邻采样步长均与逐段重算一致
        sum_td = require_finite_float(ps.get("min_table_geom_dist_mm"), "planning_summary.min_table_geom_dist_mm")
        sum_sd = require_finite_float(ps.get("min_self_geom_dist_mm"), "planning_summary.min_self_geom_dist_mm")
        if abs(sum_td - recomputed_min_table) > 1e-2:
            raise ValueError(
                f"planning_summary.min_table_geom_dist_mm ({sum_td}) 与逐段重算最小值 ({recomputed_min_table}) 不一致"
            )
        if abs(sum_sd - recomputed_min_self) > 1e-2:
            raise ValueError(
                f"planning_summary.min_self_geom_dist_mm ({sum_sd}) 与逐段重算最小值 ({recomputed_min_self}) 不一致"
            )
        sum_max_step = require_finite_float(
            ps.get("max_actual_sample_step_deg"), "planning_summary.max_actual_sample_step_deg"
        )
        if abs(sum_max_step - recomputed_max_sample_step) > 1e-2:
            raise ValueError(
                f"planning_summary.max_actual_sample_step_deg ({sum_max_step}) "
                f"与逐段重算最大值 ({recomputed_max_sample_step}) 不一致"
            )

    def to_dict(self) -> Dict[str, Any]:
        self.validate()
        return {
            "schema_version": self.schema_version,
            "run_id": self.run_id,
            "created_at": self.created_at,
            "mode": self.mode,
            "dry_run": self.dry_run,
            "plan_executable": self.plan_executable,
            "camera_profile_path": self.camera_profile_path,
            "camera_profile_file_sha256": self.camera_profile_file_sha256,
            "safety_limits_path": self.safety_limits_path,
            "safety_limits_sha256": self.safety_limits_sha256,
            "provenance_bindings": dict(self.provenance_bindings),
            "time_base": dict(self.time_base),
            "table_discovery": dict(self.table_discovery),
            "planning_summary": dict(self.planning_summary),
            "viewpoints": list(self.viewpoints),
            "transitions": list(self.transitions),
            "frames": list(self.frames),
            "notes": self.notes,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CaptureManifest":
        if not isinstance(data, dict):
            raise ValueError("capture_manifest 顶层必须为 dict")
        # 禁止缺失必需键时静默补空列表！
        required_keys = (
            "schema_version",
            "run_id",
            "mode",
            "dry_run",
            "plan_executable",
            "camera_profile_path",
            "camera_profile_file_sha256",
            "safety_limits_path",
            "safety_limits_sha256",
            "table_discovery",
            "planning_summary",
            "viewpoints",
            "transitions",
            "frames",
        )
        for rk in required_keys:
            if rk not in data:
                raise ValueError(f"capture_manifest 缺少必需字段 '{rk}'")
        return cls(
            schema_version=str(data["schema_version"]),
            run_id=str(data["run_id"]),
            created_at=str(data.get("created_at", "")),
            mode=str(data["mode"]),
            dry_run=data["dry_run"],
            plan_executable=data["plan_executable"],
            camera_profile_path=str(data["camera_profile_path"]),
            camera_profile_file_sha256=str(data["camera_profile_file_sha256"]),
            safety_limits_path=str(data["safety_limits_path"]),
            safety_limits_sha256=str(data["safety_limits_sha256"]),
            provenance_bindings=dict(data.get("provenance_bindings", {}))
            if isinstance(data.get("provenance_bindings", {}), dict)
            else data["provenance_bindings"],
            time_base=dict(data.get("time_base", {}))
            if isinstance(data.get("time_base", {}), dict)
            else data["time_base"],
            table_discovery=data["table_discovery"],
            planning_summary=data["planning_summary"],
            viewpoints=data["viewpoints"],
            transitions=data["transitions"],
            frames=data["frames"],
            notes=str(data.get("notes", "")),
        )


def _load_trusted_planning_policy(cfg_path: Path) -> Dict[str, Any]:
    """从已核验 SHA-256 的可信规划配置 YAML 解析权威策略阈值（统一换算为 ms / mm / deg）。"""
    raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"可信规划配置 YAML 格式无效（非映射对象）: {cfg_path}")
    rt = raw.get("replay_and_table")
    dr = raw.get("dry_run_safety")
    modes = raw.get("modes")
    if not isinstance(rt, dict) or not isinstance(dr, dict):
        raise ValueError(f"可信规划配置缺少 replay_and_table 或 dry_run_safety 节: {cfg_path}")

    max_skew_ms = require_finite_float(
        rt.get("max_timestamp_skew_ms", DEFAULT_MAX_SYNC_SKEW_MS),
        "trusted_config.replay_and_table.max_timestamp_skew_ms",
        strictly_positive=True,
    )
    table_margin_m = require_finite_float(
        dr.get("table_contact_margin_m", DEFAULT_TABLE_CONTACT_MARGIN_MM / 1000.0),
        "trusted_config.dry_run_safety.table_contact_margin_m",
        strictly_positive=True,
    )
    self_margin_m = require_finite_float(
        dr.get("self_contact_margin_m", DEFAULT_SELF_CONTACT_MARGIN_MM / 1000.0),
        "trusted_config.dry_run_safety.self_contact_margin_m",
        strictly_positive=True,
    )
    step_deg = require_finite_float(
        dr.get("transition_step_deg", 2.0),
        "trusted_config.dry_run_safety.transition_step_deg",
        strictly_positive=True,
    )
    speed_raw = dr.get("max_auto_speed_param", dr.get("max_auto_speed_deg_s", 18.0))
    speed_param = require_finite_float(
        speed_raw,
        "trusted_config.dry_run_safety.max_auto_speed_param",
        strictly_positive=True,
    )
    min_views_by_mode: Dict[str, int] = {}
    if isinstance(modes, dict):
        for mname, mcfg in modes.items():
            if isinstance(mcfg, dict) and "min_accepted_views" in mcfg:
                min_views_by_mode[str(mname)] = _require_strict_int(
                    mcfg["min_accepted_views"], f"trusted_config.modes.{mname}.min_accepted_views", min_value=1
                )

    return {
        "max_timestamp_skew_ms": max_skew_ms,
        "table_contact_margin_mm": round(table_margin_m * 1000.0, 6),
        "self_contact_margin_mm": round(self_margin_m * 1000.0, 6),
        "transition_step_deg": min(step_deg, 2.0),
        "max_auto_speed_param": speed_param,
        "min_views_by_mode": min_views_by_mode,
    }


def _verify_trusted_bindings_impl(
    manifest: CaptureManifest,
    *,
    trusted_profile_path: Optional[str | Path] = None,
    trusted_safety_path: str | Path = SAFETY_YAML_PATH,
    trusted_config_path: Optional[str | Path] = None,
    trusted_mjcf_path: Optional[str | Path] = None,
    verify_extrinsic_chain: bool = True,
) -> Tuple[bool, List[str], Any, Optional[Dict[str, Any]], Dict[str, float]]:
    """
    内部共用可信输入层：核验快照字节、派生并强制执行可信策略阈值（禁止清单自行放宽阈值），
    同时返回 `(ok, reasons, profile_obj, safety_cfg, effective_policy)` 供第 3/4 层复用。
    """
    from capture_core.mujoco_dry_run import (
        get_official_alicia_mjcf_path,
        load_authoritative_safety_limits,
    )

    effective_policy: Dict[str, float] = {
        "max_timestamp_skew_ms": DEFAULT_MAX_SYNC_SKEW_MS,
        "table_contact_margin_mm": DEFAULT_TABLE_CONTACT_MARGIN_MM,
        "self_contact_margin_mm": DEFAULT_SELF_CONTACT_MARGIN_MM,
        "transition_step_deg": 2.0,
    }

    reasons: List[str] = []
    try:
        manifest.validate()
    except Exception as exc:
        return False, [f"结构校验失败: {exc}"], None, None, effective_policy

    # 1. 核验 camera_profile.yaml 原始快照字节 SHA-256 + 复用 M1 准入 + 核对 eye_in_hand/link6 构型
    prof_path = Path(trusted_profile_path) if trusted_profile_path else Path(manifest.camera_profile_path)
    profile_obj = None
    if not prof_path.is_file():
        reasons.append(f"找不到绑定的相机配置快照文件: {prof_path}")
    else:
        actual_prof_sha = compute_profile_file_sha256(prof_path)
        if actual_prof_sha.lower() != manifest.camera_profile_file_sha256.lower():
            reasons.append(
                f"相机快照 SHA-256 失配：清单记录 {manifest.camera_profile_file_sha256[:16]}... "
                f"!= 快照实际字节 {actual_prof_sha[:16]}..."
            )
        else:
            try:
                profile_obj = load_camera_profile(prof_path)
                require_profile_ready_for_capture(profile_obj, require_depth=True)
                if profile_obj.extrinsics is None:
                    reasons.append("绑定的相机配置缺少 extrinsics")
                elif profile_obj.extrinsics.mount_mode != "eye_in_hand" or profile_obj.extrinsics.parent_frame != "link6":
                    reasons.append(
                        f"绑定的相机安装构型与 M2 要求不符 "
                        f"(mount_mode={profile_obj.extrinsics.mount_mode!r}, parent_frame={profile_obj.extrinsics.parent_frame!r})"
                    )
            except Exception as exc:
                reasons.append(f"绑定相机快照未通过 M1 准入: {exc}")

    # 2. 核验主仓权威 safety_limits.yaml 原始字节 SHA-256 + 权威停泊姿态/软限位/单步与速度上限
    s_path = Path(trusted_safety_path)
    safety_cfg: Optional[Dict[str, Any]] = None
    if not s_path.is_file():
        reasons.append(f"找不到权威安全配置文件: {s_path}")
    else:
        try:
            safety_cfg, actual_safety_sha = load_authoritative_safety_limits(
                s_path, allow_non_authoritative_for_test=False
            )
            if actual_safety_sha.lower() != manifest.safety_limits_sha256.lower():
                reasons.append(
                    f"权威安全限位 SHA-256 失配：清单记录 {manifest.safety_limits_sha256[:16]}... "
                    f"!= 权威文件实际字节 {actual_safety_sha[:16]}..."
                )
        except Exception as exc:
            reasons.append(f"权威安全限位核验失败: {exc}")

    # 3. 核验规划配置 YAML 字节 SHA-256，并从已核验快照解析可信策略阈值（禁止清单自行放宽！）
    pb = manifest.provenance_bindings
    cfg_raw = str(pb.get("planning_config_path", "") or "").strip()
    cfg_sha = str(pb.get("planning_config_sha256", "") or "").strip()
    trusted_policy: Optional[Dict[str, Any]] = None
    if not cfg_raw or not is_valid_sha256_hex(cfg_sha):
        reasons.append("provenance_bindings 缺少有效的 planning_config_path 或 planning_config_sha256")
    else:
        cfg_path = Path(trusted_config_path) if trusted_config_path else Path(cfg_raw)
        if not cfg_path.is_file():
            reasons.append(f"找不到绑定的规划配置文件: {cfg_path}")
        else:
            actual_cfg_sha = compute_file_sha256(cfg_path)
            if actual_cfg_sha.lower() != cfg_sha.lower():
                reasons.append(
                    f"规划配置 SHA-256 失配：清单记录 {cfg_sha[:16]}... != 文件实际字节 {actual_cfg_sha[:16]}..."
                )
            else:
                try:
                    trusted_policy = _load_trusted_planning_policy(cfg_path)
                except Exception as exc:
                    reasons.append(f"解析已核验规划配置策略失败: {exc}")

    # 3b. 派生并强制核对有效策略（上限取更严格 min，下限取更严格 max；清单声明与可信配置冲突直接拒绝！）
    if trusted_policy is not None:
        cfg_skew = float(trusted_policy["max_timestamp_skew_ms"])
        cfg_tbl = float(trusted_policy["table_contact_margin_mm"])
        cfg_self = float(trusted_policy["self_contact_margin_mm"])
        cfg_step = float(trusted_policy["transition_step_deg"])
        cfg_spd = float(trusted_policy["max_auto_speed_param"])
        if safety_cfg is not None:
            cfg_spd = min(cfg_spd, float(safety_cfg["real_robot_safety"]["max_speed"]))

        # 时间同步上限：取更严格上限 min(trusted, declared)，清单声明更宽松时明确拒绝
        sync_pol = pb.get("sync_policy") if isinstance(pb.get("sync_policy"), dict) else {}
        decl_skew_raw = sync_pol.get("max_timestamp_skew_ms")
        if decl_skew_raw is None:
            reasons.append("provenance_bindings.sync_policy 缺少 max_timestamp_skew_ms，与可信配置冲突")
            eff_skew = cfg_skew
        else:
            decl_skew = float(decl_skew_raw)
            if decl_skew > cfg_skew + 1e-6:
                reasons.append(
                    f"清单声明 sync_policy.max_timestamp_skew_ms={decl_skew:.2f}ms 放宽于可信规划配置上限 {cfg_skew:.2f}ms"
                )
            eff_skew = min(cfg_skew, decl_skew)
        effective_policy["max_timestamp_skew_ms"] = eff_skew

        # 按有效时间偏差上限复核清单中所有帧
        for idx, fr in enumerate(manifest.frames):
            if not isinstance(fr, dict):
                continue
            t_cam = float(fr["timestamp_s"])
            t_rob = float(fr["robot_timestamp_s"])
            skew_ms = abs(t_cam - t_rob) * 1000.0
            if skew_ms > eff_skew:
                reasons.append(
                    f"frames[{idx}] 相机与机械臂时间偏差 {skew_ms:.2f}ms 超过可信有效上限 {eff_skew:.2f}ms"
                )

        # 桌距与自碰距下限：取更严格下限 max(trusted, declared)，清单声明低于可信配置时明确拒绝
        ps = manifest.planning_summary
        decl_tbl_raw = ps.get("table_contact_margin_mm")
        decl_self_raw = ps.get("self_contact_margin_mm")
        if decl_tbl_raw is None:
            reasons.append("planning_summary 缺少 table_contact_margin_mm，与可信配置冲突")
            eff_tbl = cfg_tbl
        else:
            decl_tbl = float(decl_tbl_raw)
            if decl_tbl < cfg_tbl - 1e-6:
                reasons.append(
                    f"清单声明 table_contact_margin_mm={decl_tbl:.3f}mm 低于可信规划配置下限 {cfg_tbl:.3f}mm"
                )
            eff_tbl = max(cfg_tbl, decl_tbl)

        if decl_self_raw is None:
            reasons.append("planning_summary 缺少 self_contact_margin_mm，与可信配置冲突")
            eff_self = cfg_self
        else:
            decl_self = float(decl_self_raw)
            if decl_self < cfg_self - 1e-6:
                reasons.append(
                    f"清单声明 self_contact_margin_mm={decl_self:.3f}mm 低于可信规划配置下限 {cfg_self:.3f}mm"
                )
            eff_self = max(cfg_self, decl_self)

        effective_policy["table_contact_margin_mm"] = eff_tbl
        effective_policy["self_contact_margin_mm"] = eff_self
        effective_policy["transition_step_deg"] = cfg_step

        if manifest.plan_executable:
            # 复核模式最少接受视角门槛
            cfg_min_views = trusted_policy["min_views_by_mode"].get(manifest.mode)
            if cfg_min_views is not None:
                decl_min_views = int(ps.get("min_required_views", 0))
                if decl_min_views < cfg_min_views:
                    reasons.append(
                        f"清单声明 min_required_views={decl_min_views} 低于可信配置模式 '{manifest.mode}' 下限 {cfg_min_views}"
                    )
                if int(ps.get("accepted_count", 0)) < cfg_min_views:
                    reasons.append(
                        f"通过视角数 ({ps.get('accepted_count')}) 低于可信配置门槛 ({cfg_min_views})"
                    )

            # 复核全程与逐段几何间隙、采样步长、速度上限
            sum_td = float(ps["min_table_geom_dist_mm"])
            sum_sd = float(ps["min_self_geom_dist_mm"])
            if sum_td < eff_tbl:
                reasons.append(f"planning_summary.min_table_geom_dist_mm={sum_td:.3f}mm 低于可信有效下限 {eff_tbl:.3f}mm")
            if sum_sd < eff_self:
                reasons.append(f"planning_summary.min_self_geom_dist_mm={sum_sd:.3f}mm 低于可信有效下限 {eff_self:.3f}mm")
            if float(ps["capped_auto_speed_param"]) > cfg_spd + 1e-3:
                reasons.append(
                    f"planning_summary.capped_auto_speed_param={ps['capped_auto_speed_param']} 超过可信有效上限 {cfg_spd}"
                )
            if float(ps["max_actual_sample_step_deg"]) > cfg_step + 1e-2:
                reasons.append(
                    f"planning_summary.max_actual_sample_step_deg={ps['max_actual_sample_step_deg']} 超过可信步长上限 {cfg_step}°"
                )

            for idx, tr in enumerate(manifest.transitions):
                if float(tr["min_table_geom_dist_mm"]) < eff_tbl:
                    reasons.append(
                        f"transitions[{idx}] min_table_geom_dist_mm={tr['min_table_geom_dist_mm']}mm "
                        f"低于可信有效下限 {eff_tbl:.3f}mm"
                    )
                if float(tr["min_self_geom_dist_mm"]) < eff_self:
                    reasons.append(
                        f"transitions[{idx}] min_self_geom_dist_mm={tr['min_self_geom_dist_mm']}mm "
                        f"低于可信有效下限 {eff_self:.3f}mm"
                    )
                if float(tr["sampling_step_deg"]) > cfg_step + 1e-6:
                    reasons.append(
                        f"transitions[{idx}] sampling_step_deg={tr['sampling_step_deg']}° 超过可信步长上限 {cfg_step}°"
                    )
                if float(tr["max_actual_sample_step_deg"]) > cfg_step + 1e-2:
                    reasons.append(
                        f"transitions[{idx}] max_actual_sample_step_deg={tr['max_actual_sample_step_deg']}° "
                        f"超过可信步长上限 {cfg_step}°"
                    )
                if float(tr["speed_param"]) > cfg_spd + 1e-3:
                    reasons.append(
                        f"transitions[{idx}] speed_param={tr['speed_param']} 超过可信速度参数上限 {cfg_spd}"
                    )

    mjcf_raw = str(pb.get("mjcf_path", "") or "").strip()
    mjcf_sha = str(pb.get("mjcf_sha256", "") or "").strip()
    if not mjcf_raw or not is_valid_sha256_hex(mjcf_sha):
        reasons.append("provenance_bindings 缺少有效的 mjcf_path 或 mjcf_sha256")
    else:
        mp = Path(trusted_mjcf_path) if trusted_mjcf_path else Path(mjcf_raw)
        if not mp.is_file():
            reasons.append(f"找不到绑定的 MJCF 资产文件: {mp}")
        else:
            if trusted_mjcf_path is None:
                try:
                    official_mjcf = get_official_alicia_mjcf_path().resolve()
                    if mp.resolve() != official_mjcf:
                        reasons.append(f"绑定的 MJCF 路径 ({mp.resolve()}) 不是官方 Alicia-M 模型 ({official_mjcf})")
                except Exception as exc:
                    reasons.append(f"无法核对官方 Alicia-M MJCF 路径: {exc}")
            actual_mjcf_sha = compute_file_sha256(mp)
            if actual_mjcf_sha.lower() != mjcf_sha.lower():
                reasons.append(
                    f"绑定的 MJCF 资产文件 SHA-256 失配：清单记录 {mjcf_sha[:16]}... != 实际 {actual_mjcf_sha[:16]}..."
                )

    # 4. 核验权威停泊姿态、软限位与单步/速度上限（拦截 wrong_park 及超限篡改）
    if safety_cfg is not None and manifest.plan_executable and manifest.transitions:
        park_deg = np.asarray(safety_cfg["real_robot_safety"]["safe_park_joints_deg"], dtype=np.float64)
        soft_min = np.asarray(safety_cfg["joints"]["soft_min_deg"], dtype=np.float64)
        soft_max = np.asarray(safety_cfg["joints"]["soft_max_deg"], dtype=np.float64)
        auth_max_step = float(safety_cfg["real_robot_safety"]["max_single_step_deg"])
        auth_max_speed = float(safety_cfg["real_robot_safety"]["max_speed"])

        q_park_start = np.asarray(manifest.transitions[0]["q_start_deg"], dtype=np.float64)
        q_park_end = np.asarray(manifest.transitions[-1]["q_end_deg"], dtype=np.float64)
        if not np.allclose(q_park_start, park_deg, atol=1e-2):
            reasons.append(
                f"起始停泊姿态 {q_park_start.tolist()} 与权威 safe_park_joints_deg {park_deg.tolist()} 不一致"
            )
        if not np.allclose(q_park_end, park_deg, atol=1e-2):
            reasons.append(
                f"终止停泊姿态 {q_park_end.tolist()} 与权威 safe_park_joints_deg {park_deg.tolist()} 不一致"
            )

        for vp in manifest.viewpoints:
            if vp.get("status") != "accepted":
                continue
            qv = np.asarray(vp["joints_deg"], dtype=np.float64)
            if np.any(qv < soft_min - 1e-2) or np.any(qv > soft_max + 1e-2):
                reasons.append(f"已接受视角 {vp['view_id']} 关节超出权威软限位")

        for idx, tr in enumerate(manifest.transitions):
            if float(tr["max_single_step_deg"]) > auth_max_step + 1e-3:
                reasons.append(
                    f"transitions[{idx}] max_single_step_deg={tr['max_single_step_deg']} 超过权威上限 {auth_max_step}"
                )
            if float(tr["speed_param"]) > auth_max_speed + 1e-3:
                reasons.append(
                    f"transitions[{idx}] speed_param={tr['speed_param']} 超过权威 max_speed {auth_max_speed}"
                )
            for wp_idx, wp in enumerate(tr["command_waypoints_deg"]):
                qw = np.asarray(wp, dtype=np.float64)
                if np.any(qw < soft_min - 1e-2) or np.any(qw > soft_max + 1e-2):
                    reasons.append(f"transitions[{idx}] 路点[{wp_idx}] 超出权威软限位")

    # 5. 核验已接受视角的相机外参链：T_base_link6_fk @ T_link6_cam_cv == T_base_cam_cv_fk
    if verify_extrinsic_chain and profile_obj is not None and profile_obj.extrinsics is not None:
        if profile_obj.extrinsics.mount_mode == "eye_in_hand":
            T_l6_c = profile_obj.extrinsics.T_parent_cam_cv
            for vp in manifest.viewpoints:
                if vp.get("status") != "accepted":
                    continue
                T_bl6 = np.asarray(vp["T_base_link6_fk"], dtype=np.float64)
                T_bc_fk = np.asarray(vp["T_base_cam_cv_fk"], dtype=np.float64)
                err = float(np.max(np.abs((T_bl6 @ T_l6_c) - T_bc_fk)))
                if err > 1e-4:
                    reasons.append(
                        f"视角 {vp['view_id']} 外参链不一致：max|T_base_link6_fk @ T_link6_cam_cv - T_base_cam_cv_fk|={err:.2e}"
                    )

    return len(reasons) == 0, reasons, profile_obj, safety_cfg, effective_policy


def verify_manifest_trusted_bindings(
    manifest: CaptureManifest,
    *,
    trusted_profile_path: Optional[str | Path] = None,
    trusted_safety_path: str | Path = SAFETY_YAML_PATH,
    trusted_config_path: Optional[str | Path] = None,
    trusted_mjcf_path: Optional[str | Path] = None,
    verify_extrinsic_chain: bool = True,
) -> Tuple[bool, List[str]]:
    """
    第 2 层判定：核验清单与受信任快照/权威安全配置/规划配置策略/MJCF/外参链的真实字节与语义一致性。
    """
    ok, reasons, _, _, _ = _verify_trusted_bindings_impl(
        manifest,
        trusted_profile_path=trusted_profile_path,
        trusted_safety_path=trusted_safety_path,
        trusted_config_path=trusted_config_path,
        trusted_mjcf_path=trusted_mjcf_path,
        verify_extrinsic_chain=verify_extrinsic_chain,
    )
    return ok, reasons


def validate_manifest_for_execution(
    manifest: CaptureManifest,
    *,
    trusted_profile_path: Optional[str | Path] = None,
    trusted_safety_path: str | Path = SAFETY_YAML_PATH,
    trusted_config_path: Optional[str | Path] = None,
    trusted_mjcf_path: Optional[str | Path] = None,
) -> Tuple[bool, List[str]]:
    """
    第 3 层判定：离线规划与可信输入绑定自洽检查。
    注意：本函数返回 `(True, [])` 仅证明离线计划满足安全约束与可信绑定，
    绝不代表授予真机运动执行权（真机入口须待独立真机准入评审通过后解锁）。
    """
    reasons: List[str] = []
    if not manifest.plan_executable:
        reasons.append("manifest.plan_executable 为 False")
    ok_bind, bind_reasons = verify_manifest_trusted_bindings(
        manifest,
        trusted_profile_path=trusted_profile_path,
        trusted_safety_path=trusted_safety_path,
        trusted_config_path=trusted_config_path,
        trusted_mjcf_path=trusted_mjcf_path,
    )
    if not ok_bind:
        reasons.extend(bind_reasons)
    return len(reasons) == 0, reasons


def _validate_exposure_field(fr: Dict[str, Any], fid: str) -> List[str]:
    """校验单帧曝光时长/曝光区间：必须为正有限微秒数，若附带 exposure_interval_s 则核验起止合法性。"""
    errs: List[str] = []
    exp_us = fr.get("exposure_us")
    if isinstance(exp_us, bool) or not isinstance(exp_us, (int, float, np.integer, np.floating)):
        errs.append(f"帧 {fid} 缺少合法正数 exposure_us: {exp_us!r}")
    else:
        val = float(exp_us)
        if not math.isfinite(val) or val <= 0.0 or val > 2_000_000.0:
            errs.append(f"帧 {fid} exposure_us={val} 超出合理曝光区间 (0, 2e6] us")

    if "exposure_interval_s" in fr and fr["exposure_interval_s"] is not None:
        iv = fr["exposure_interval_s"]
        if not isinstance(iv, list) or len(iv) != 2:
            errs.append(f"帧 {fid} exposure_interval_s 必须为 [start_s, end_s]")
        else:
            try:
                t0 = require_finite_float(iv[0], f"{fid}.exposure_interval_s[0]")
                t1 = require_finite_float(iv[1], f"{fid}.exposure_interval_s[1]")
                if t1 < t0 or (t1 - t0) > 2.0:
                    errs.append(f"帧 {fid} exposure_interval_s=[{t0}, {t1}] 非法")
            except Exception as exc:
                errs.append(f"帧 {fid} exposure_interval_s 数值非法: {exc}")
    return errs


def _validate_reconstruction_frames(
    manifest: CaptureManifest,
    *,
    run_dir: str | Path,
    expected_role: str,
    allow_dry_run: bool,
    min_capture_frames: int = 4,
    trusted_profile_path: Optional[str | Path] = None,
    trusted_safety_path: str | Path = SAFETY_YAML_PATH,
    trusted_config_path: Optional[str | Path] = None,
    trusted_mjcf_path: Optional[str | Path] = None,
) -> Tuple[bool, List[str]]:
    reasons: List[str] = []
    if not manifest.plan_executable:
        reasons.append("manifest.plan_executable 为 False，禁止进入 M3 重建阶段")
    if not allow_dry_run and manifest.dry_run:
        reasons.append(
            "manifest.dry_run=True：真实数据重建入口拒绝 dry-run 清单"
            "（合成开发请改用 validate_manifest_for_synthetic_reconstruction）"
        )
    if allow_dry_run and not manifest.dry_run:
        reasons.append("manifest.dry_run=False：合成数据重建入口仅接受显式标记 dry_run=True 的合成清单")

    ok_bind, bind_reasons, profile_obj, _, effective_policy = _verify_trusted_bindings_impl(
        manifest,
        trusted_profile_path=trusted_profile_path,
        trusted_safety_path=trusted_safety_path,
        trusted_config_path=trusted_config_path,
        trusted_mjcf_path=trusted_mjcf_path,
    )
    if not ok_bind:
        reasons.extend(bind_reasons)

    base_dir = Path(run_dir).resolve()
    if not base_dir.is_dir():
        reasons.append(f"受信任运行目录不存在: {base_dir}")
        return False, reasons

    capture_frames = [f for f in manifest.frames if isinstance(f, dict) and f.get("role") == expected_role]
    if len(capture_frames) < min_capture_frames:
        other_roles = sorted(
            {str(f.get("role", "")) for f in manifest.frames if isinstance(f, dict) and f.get("role") != expected_role}
        )
        reasons.append(
            f"缺少足够数量的巡拍帧 (要求 role={expected_role!r} >= {min_capture_frames}，"
            f"实际 {len(capture_frames)}；清单中其他角色={other_roles}，"
            f"{REPLAY_FRAME_ROLE!r} 与非标准角色不可计作重建帧)"
        )
        return False, reasons

    accepted_view_ids = {
        str(vp["view_id"]) for vp in manifest.viewpoints if isinstance(vp, dict) and vp.get("status") == "accepted"
    }
    expected_serial = str((profile_obj.camera or {}).get("serial", "")) if profile_obj is not None else ""
    expected_h = int(profile_obj.intrinsics.height) if profile_obj is not None else None
    expected_w = int(profile_obj.intrinsics.width) if profile_obj is not None else None
    valid_range = (
        (profile_obj.depth or {}).get("valid_range_m") if profile_obj is not None else None
    ) or [0.05, 2.50]

    # 时间偏差上限必须采用共用可信输入层派生的有效策略（取可信配置与清单声明中的更严格者）
    max_skew_ms = float(effective_policy["max_timestamp_skew_ms"])
    tb_map = manifest.time_base.get("time_base_map") if isinstance(manifest.time_base, dict) else None
    valid_time_bases = set(tb_map.keys()) if isinstance(tb_map, dict) and tb_map else set(DEFAULT_TIME_BASE_MAP.keys())

    seen_frame_ids = set()
    for idx, fr in enumerate(capture_frames):
        fid = str(fr.get("frame_id", "") or "").strip()
        label = fid or f"idx_{idx}"
        if not fid:
            reasons.append(f"帧[{idx}] 缺少非空 frame_id")
        elif fid in seen_frame_ids:
            reasons.append(f"帧 frame_id 重复: {fid!r}")
        else:
            seen_frame_ids.add(fid)

        # 1. 视角引用与相机序列号一致性
        vid = str(fr.get("view_id", "") or "").strip()
        if not vid:
            reasons.append(f"帧 {label} 缺少非空 view_id")
        elif vid not in accepted_view_ids:
            reasons.append(f"帧 {label} 的 view_id={vid!r} 不在已接受视角集合中")

        c_serial = str(fr.get("camera_serial", "") or "").strip()
        if not c_serial:
            reasons.append(f"帧 {label} 缺少非空 camera_serial")
        elif expected_serial and c_serial != expected_serial:
            reasons.append(f"帧 {label} camera_serial={c_serial!r} 与绑定相机序列号 {expected_serial!r} 不一致")

        # 2. 时间域映射、同步偏差与曝光校验
        tb = str(fr.get("time_base", "") or "").strip()
        if tb not in valid_time_bases:
            reasons.append(f"帧 {label} time_base={tb!r} 未在 manifest.time_base 映射中声明 ({sorted(valid_time_bases)})")
        try:
            t_cam = require_finite_float(fr.get("timestamp_s"), f"{label}.timestamp_s")
            t_rob = require_finite_float(fr.get("robot_timestamp_s"), f"{label}.robot_timestamp_s")
            skew_ms = abs(t_cam - t_rob) * 1000.0
            if skew_ms > max_skew_ms:
                reasons.append(f"帧 {label} 时间同步偏差 {skew_ms:.2f}ms 超过阈值 {max_skew_ms:.1f}ms")
        except Exception as exc:
            reasons.append(f"帧 {label} 时间戳非法: {exc}")

        reasons.extend(_validate_exposure_field(fr, label))

        # 3. 实测插值相机位姿 SE(3) 强校验
        if "T_base_cam_cv_measured_interp" not in fr or fr["T_base_cam_cv_measured_interp"] is None:
            reasons.append(f"帧 {label} 缺少 T_base_cam_cv_measured_interp")
        else:
            try:
                validate_se3_matrix(fr["T_base_cam_cv_measured_interp"], name=f"{label}.T_base_cam_cv_measured_interp")
            except Exception as exc:
                reasons.append(f"帧 {label} T_base_cam_cv_measured_interp 非合法 4x4 SE(3): {exc}")

        # 4. 深度语义单位校验
        if fr.get("depth_unit") != "meters" or fr.get("depth_aligned_to") != "color":
            reasons.append(
                f"帧 {label} 深度语义非法 (depth_unit={fr.get('depth_unit')!r}, depth_aligned_to={fr.get('depth_aligned_to')!r})"
            )

        # 5. 受信任目录内路径 containment + SHA-256 + 真实格式解码与尺寸/类型核验
        resolved_files: Dict[str, Path] = {}
        for path_k, sha_k in (("rgb_path", "rgb_sha256"), ("depth_m_path", "depth_m_sha256")):
            rel = str(fr.get(path_k, "") or "").strip()
            exp_sha = str(fr.get(sha_k, "") or "").strip()
            if not rel:
                reasons.append(f"帧 {label} 缺少非空 '{path_k}'")
                continue
            if not is_valid_sha256_hex(exp_sha):
                reasons.append(f"帧 {label} '{sha_k}' 非合法 64 位十六进制 SHA-256")
                continue
            p = Path(rel)
            if p.is_absolute():
                reasons.append(f"帧 {label} {path_k} 必须为相对运行目录路径: {rel!r}")
                continue
            full = (base_dir / p).resolve()
            if not full.is_relative_to(base_dir):
                reasons.append(f"帧 {label} {path_k}={rel!r} 路径越界，逃逸受信任运行目录 {base_dir}")
                continue
            if not full.is_file():
                reasons.append(f"帧 {label} 找不到文件: {full}")
                continue
            actual_sha = compute_file_sha256(full)
            if actual_sha.lower() != exp_sha.lower():
                reasons.append(f"帧 {label} 文件 {rel} SHA-256 失配")
                continue
            resolved_files[path_k] = full

        # 解码 RGB（使用 imdecode 兼容 Windows 中文临时路径）
        if "rgb_path" in resolved_files:
            rgb_full = resolved_files["rgb_path"]
            try:
                raw_buf = np.frombuffer(rgb_full.read_bytes(), dtype=np.uint8)
                img = cv2.imdecode(raw_buf, cv2.IMREAD_UNCHANGED)
            except Exception:
                img = None
            if img is None or not isinstance(img, np.ndarray) or img.ndim != 3 or img.shape[2] != 3 or img.dtype != np.uint8:
                reasons.append(f"帧 {label} RGB 文件 {rgb_full.name} 无法解码为有效 3 通道 uint8 图像")
            elif expected_h is not None and expected_w is not None and (img.shape[0] != expected_h or img.shape[1] != expected_w):
                reasons.append(
                    f"帧 {label} RGB 尺寸 {img.shape[1]}x{img.shape[0]} 与绑定内参 {expected_w}x{expected_h} 不一致"
                )

        # 解码米制浮点深度 (.npy, 禁止 pickle)
        if "depth_m_path" in resolved_files:
            depth_full = resolved_files["depth_m_path"]
            depth_arr = None
            try:
                depth_arr = np.load(str(depth_full), allow_pickle=False)
            except Exception as exc:
                reasons.append(f"帧 {label} 深度文件 {depth_full.name} 无法按 .npy 解码: {exc}")
            if depth_arr is not None:
                if not isinstance(depth_arr, np.ndarray) or depth_arr.ndim != 2:
                    reasons.append(f"帧 {label} 深度文件 {depth_full.name} 非 2D 数组")
                elif not np.issubdtype(depth_arr.dtype, np.floating):
                    reasons.append(
                        f"帧 {label} 深度文件 {depth_full.name} 类型为 {depth_arr.dtype}，必须为浮点米制 (float32/float64)"
                    )
                elif expected_h is not None and expected_w is not None and (
                    depth_arr.shape[0] != expected_h or depth_arr.shape[1] != expected_w
                ):
                    reasons.append(
                        f"帧 {label} 深度尺寸 {depth_arr.shape[1]}x{depth_arr.shape[0]} 与绑定内参 {expected_w}x{expected_h} 不一致"
                    )
                else:
                    if np.isinf(depth_arr).any():
                        reasons.append(f"帧 {label} 深度图包含 Inf 非法值")
                    finite_vals = depth_arr[np.isfinite(depth_arr)]
                    if finite_vals.size == 0:
                        reasons.append(f"帧 {label} 深度图无任何有限像素")
                    elif float(np.min(finite_vals)) < 0.0:
                        reasons.append(f"帧 {label} 深度图包含负深度值")
                    else:
                        in_range = (finite_vals >= float(valid_range[0])) & (finite_vals <= float(valid_range[1]))
                        if int(np.sum(in_range)) == 0:
                            reasons.append(
                                f"帧 {label} 深度图在有效量程 {valid_range} m 内无有效深度像素"
                            )

    return len(reasons) == 0, reasons


def validate_manifest_for_reconstruction(
    manifest: CaptureManifest,
    *,
    run_dir: str | Path,
    min_capture_frames: int = 4,
    trusted_profile_path: Optional[str | Path] = None,
    trusted_safety_path: str | Path = SAFETY_YAML_PATH,
    trusted_config_path: Optional[str | Path] = None,
    trusted_mjcf_path: Optional[str | Path] = None,
) -> Tuple[bool, List[str]]:
    """
    第 4 层判定（真实数据重建准入）：
      - 强制 `dry_run=False` 与 `role='capture_frame'`；
      - 明确排除 `role='table_discovery_replay'` 与任何非标准角色；
      - 执行完整的路径约束、SHA-256、图像/浮点深度真实解码、视角/序列号/SE(3)/曝光/同步误差校验。
    """
    return _validate_reconstruction_frames(
        manifest,
        run_dir=run_dir,
        expected_role=CAPTURE_FRAME_ROLE,
        allow_dry_run=False,
        min_capture_frames=min_capture_frames,
        trusted_profile_path=trusted_profile_path,
        trusted_safety_path=trusted_safety_path,
        trusted_config_path=trusted_config_path,
        trusted_mjcf_path=trusted_mjcf_path,
    )


def validate_manifest_for_synthetic_reconstruction(
    manifest: CaptureManifest,
    *,
    run_dir: str | Path,
    min_capture_frames: int = 4,
    trusted_profile_path: Optional[str | Path] = None,
    trusted_safety_path: str | Path = SAFETY_YAML_PATH,
    trusted_config_path: Optional[str | Path] = None,
    trusted_mjcf_path: Optional[str | Path] = None,
) -> Tuple[bool, List[str]]:
    """
    独立的 M3 离线合成数据重建准入入口：
      - 强制 `dry_run=True` 与 `role='synthetic_capture_frame'`，与真实实采入口严格隔离；
      - 复用与真实实采完全一致的格式解码、路径 containment、SE(3)、视角/序列号与时间同步校验。
    """
    return _validate_reconstruction_frames(
        manifest,
        run_dir=run_dir,
        expected_role=SYNTHETIC_CAPTURE_FRAME_ROLE,
        allow_dry_run=True,
        min_capture_frames=min_capture_frames,
        trusted_profile_path=trusted_profile_path,
        trusted_safety_path=trusted_safety_path,
        trusted_config_path=trusted_config_path,
        trusted_mjcf_path=trusted_mjcf_path,
    )


def save_capture_manifest(manifest: CaptureManifest, out_path: str | Path) -> Path:
    return _atomic_write_json(Path(out_path), manifest.to_dict())


def load_capture_manifest(path: str | Path) -> CaptureManifest:
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"找不到 capture_manifest.json: {p}")
    raw = json.loads(p.read_text(encoding="utf-8"))
    return CaptureManifest.from_dict(raw)
