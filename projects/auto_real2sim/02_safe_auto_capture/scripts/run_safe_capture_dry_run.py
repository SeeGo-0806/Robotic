"""
run_safe_capture_dry_run.py — M2.1（Phase 2）安全范围发现 + 上位机 S 曲线 + MuJoCo 正间隙预演 CLI

安全执行链（全部 fail-closed，任何一步失败即停止生成可执行计划）：
    1. 锁定 `msdk` 环境与统一 `runtime_logs/`；默认仅 `--dry-run`（对 `--execute` 硬阻断，退出码 4）；
    2. 门控 1：强制通过 M1 `load_and_gate_camera_profile(..., require_depth=True)`，绑定原始 YAML 字节 SHA-256；
    3. 门控 2：强制加载主仓唯一 `C:\\Robotic\\hardware\\configs\\safety_limits.yaml`（禁止随意覆写非权威配置）；
    4. 门控 3：执行离线 RGB-D 回放坐标链验证与确定性 RANSAC 倾斜桌面平面拟合 + 非空围栏交集与目标越界拦截；
    5. 门控 4：生成 16~24 候选视角 → 传入完整倾斜桌面方程 → 5-DoF 光轴 IK + `mujoco.mj_geomDistance`
       全模型正间隙检查 + 实际 FK 目标视场/夹爪遮挡检查 + 上位机同源 7 段 S 曲线过渡预演；
    6. 输出强绑定契约 2 (`capture_manifest.json` v1.0) 与 `dry_run_summary.json`。
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import mujoco
import numpy as np
import yaml

PHASE2_DIR = Path(__file__).resolve().parents[1]
AUTO_REAL2SIM_ROOT = Path(__file__).resolve().parents[2]
PHASE1_DIR = AUTO_REAL2SIM_ROOT / "01_camera_calibration"
ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROBOTIC_ROOT), str(PHASE1_DIR), str(PHASE2_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import SAFETY_YAML_PATH, prepare_runtime_logs_dir, require_env

from capture_core import (
    CaptureManifest,
    DryRunSafetyParams,
    ReplayFrameInput,
    StudioSCurveDryRunBackend,
    TableDiscoveryConfig,
    build_m2_collision_model,
    check_target_inside_safe_bounds,
    compute_file_sha256,
    discover_table_plane,
    generate_orbit_3d_viewpoints,
    generate_recognition_viewpoints,
    generate_synthetic_tabletop_replay_frame,
    get_link6_pose,
    load_and_gate_camera_profile,
    load_authoritative_safety_limits,
    replay_rgbd_frames_to_base_points,
    run_mujoco_capture_dry_run,
    save_capture_manifest,
)
from capture_core.mujoco_dry_run import _set_arm_qpos_rad


DEFAULT_CFG_PATH = PHASE2_DIR / "configs" / "default_safe_capture.yaml"
TOOL_VERSION = "auto_real2sim_m2.2"


def load_replay_bundle_from_dir(replay_dir: Path) -> List[ReplayFrameInput]:
    meta_path = replay_dir / "replay_frames.json"
    if not meta_path.is_file():
        raise FileNotFoundError(f"离线回放目录缺少 replay_frames.json: {meta_path}")
    items = json.loads(meta_path.read_text(encoding="utf-8"))
    if not isinstance(items, list) or not items:
        raise ValueError(f"replay_frames.json 必须为非空列表: {meta_path}")

    frames: List[ReplayFrameInput] = []
    for item in items:
        dpath_raw = item.get("depth_m_path", "")
        depth_arr: Optional[np.ndarray] = None
        resolved_dpath = ""
        if dpath_raw:
            dp = Path(dpath_raw)
            if not dp.is_absolute():
                dp = replay_dir / dp
            resolved_dpath = str(dp)
            if dp.is_file():
                depth_arr = np.load(dp)
        frames.append(
            ReplayFrameInput(
                frame_id=str(item["frame_id"]),
                depth_m=depth_arr,
                T_base_link6=np.asarray(item["T_base_link6"], dtype=np.float64),
                camera_timestamp_s=float(item["camera_timestamp_s"]),
                robot_timestamp_s=float(item["robot_timestamp_s"]),
                time_base=str(item.get("time_base", "unix_epoch_s")),
                exposure_us=int(item["exposure_us"]) if item.get("exposure_us") is not None else None,
                rgb_path=str(item.get("rgb_path", "")),
                depth_m_path=resolved_dpath,
            )
        )
    return frames


def build_synthetic_overhead_replay_frames(
    profile: Any,
    table_z_m: float,
    target_xy: Tuple[float, float],
    *,
    table_tilt_x_deg: float = 0.0,
) -> List[ReplayFrameInput]:
    model, data = build_m2_collision_model(table_z_m, profile)
    scan_q_deg = [0.0, -65.0, -58.0, 0.0, -50.0, 0.0]
    _set_arm_qpos_rad(model, data, np.deg2rad(scan_q_deg))
    T_base_link6 = get_link6_pose(data)
    frame = generate_synthetic_tabletop_replay_frame(
        profile,
        T_base_link6,
        table_z_m=table_z_m,
        table_tilt_x_deg=table_tilt_x_deg,
        object_center_xy=target_xy,
        frame_id="synth_overhead_00",
    )
    return [frame]


def _save_failed_manifest(
    *,
    out_dir: Path,
    run_id: str,
    mode: str,
    profile_path: Path,
    profile_sha: str,
    safety_path: Path,
    safety_sha: str,
    provenance_bindings: Dict[str, Any],
    table_discovery: Dict[str, Any],
    failure_reason: str,
    notes: str,
) -> Path:
    manifest = CaptureManifest(
        run_id=run_id,
        mode=mode,
        dry_run=True,
        plan_executable=False,
        camera_profile_path=str(profile_path.resolve()),
        camera_profile_file_sha256=profile_sha,
        safety_limits_path=str(safety_path.resolve()),
        safety_limits_sha256=safety_sha,
        provenance_bindings=provenance_bindings,
        table_discovery=table_discovery,
        planning_summary={
            "total_candidates": 0,
            "accepted_count": 0,
            "rejected_count": 0,
            "failure_reason": failure_reason,
        },
        viewpoints=[],
        transitions=[],
        frames=[],
        notes=notes,
    )
    return save_capture_manifest(manifest, out_dir / "capture_manifest.json")


def run_dry_run_pipeline(args: argparse.Namespace) -> int:
    if args.execute:
        print(
            "[M2 SAFETY BLOCK] 当前阶段仅允许离线 `--dry-run` 预演；真机运动准入须待 M2 离线与真机评审通过后单独解锁！",
            file=sys.stderr,
        )
        return 4

    cfg_path = Path(args.config)
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else {}
    cfg_sha = compute_file_sha256(cfg_path) if cfg_path.is_file() else ""
    rt_cfg = cfg.get("replay_and_table", {})
    dr_cfg = cfg.get("dry_run_safety", {})
    mode_cfg = cfg.get("modes", {}).get(args.mode, {})

    # 门控 1：强校验 camera_profile.yaml 并固定快照原始字节 SHA-256
    try:
        profile, profile_file_sha = load_and_gate_camera_profile(args.camera_profile, require_depth=True)
    except Exception as exc:
        print(f"[M2 GATE-1 BLOCKED] camera_profile 未通过 M2 准入检查，已阻断加载运动模块：\n{exc}", file=sys.stderr)
        return 2

    # 门控 2：强读主仓唯一权威 safety_limits.yaml（拒绝非权威覆盖路径）
    safety_path = Path(args.safety_limits) if args.safety_limits else SAFETY_YAML_PATH
    try:
        safety_cfg, safety_sha = load_authoritative_safety_limits(safety_path, allow_non_authoritative_for_test=False)
    except Exception as exc:
        print(f"[M2 GATE-2 BLOCKED] 权威安全限位加载失败，已停机：{exc}", file=sys.stderr)
        return 2

    run_id = args.run_id or f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_m2_{args.mode}_dryrun"
    out_dir = Path(args.out_dir) if args.out_dir else (AUTO_REAL2SIM_ROOT / "workspace_runs" / run_id)
    out_dir.mkdir(parents=True, exist_ok=True)

    max_skew_ms = float(rt_cfg.get("max_timestamp_skew_ms", 50.0))
    base_provenance: Dict[str, Any] = {
        "tool_version": TOOL_VERSION,
        "tool_versions": {
            "auto_real2sim": TOOL_VERSION,
            "python": sys.version.split()[0],
            "mujoco": str(mujoco.__version__),
            "opencv": str(cv2.__version__),
            "numpy": str(np.__version__),
        },
        "planning_config_path": str(cfg_path.resolve()) if cfg_path.is_file() else "",
        "planning_config_sha256": cfg_sha,
        "sync_policy": {"max_timestamp_skew_ms": max_skew_ms},
    }

    target_xy = (
        float(args.target_x) if args.target_x is not None else float(mode_cfg.get("target_xy_m", [0.30, 0.0])[0]),
        float(args.target_y) if args.target_y is not None else float(mode_cfg.get("target_xy_m", [0.30, 0.0])[1]),
    )

    # 门控 3：离线 RGB-D 回放坐标链验证与倾斜桌面平面发现
    if args.replay_dir:
        replay_frames = load_replay_bundle_from_dir(Path(args.replay_dir))
    elif args.synthetic_replay:
        replay_frames = build_synthetic_overhead_replay_frames(
            profile,
            args.synthetic_table_z,
            target_xy,
            table_tilt_x_deg=float(args.synthetic_table_tilt_deg),
        )
    else:
        print("[M2 ERROR] 请指定 `--replay-dir <dir>` 或 `--synthetic-replay` 提供离线 RGB-D 回放输入。", file=sys.stderr)
        return 2

    coord_res = replay_rgbd_frames_to_base_points(
        replay_frames,
        profile,
        profile_file_sha256=profile_file_sha,
        max_timestamp_skew_ms=max_skew_ms,
        min_valid_depth_ratio=float(rt_cfg.get("min_valid_depth_ratio", 0.15)),
        stride=int(rt_cfg.get("deproject_stride", 3)),
    )

    if not coord_res.ok:
        mpath = _save_failed_manifest(
            out_dir=out_dir,
            run_id=run_id,
            mode=args.mode,
            profile_path=Path(args.camera_profile),
            profile_sha=profile_file_sha,
            safety_path=safety_path,
            safety_sha=safety_sha,
            provenance_bindings=base_provenance,
            table_discovery={"ok": False, "failure_reason": "RGB-D 回放坐标链校验失败，未执行桌面拟合"},
            failure_reason="; ".join(coord_res.failure_reasons),
            notes="Stopped at Gate 3 (RGB-D coordinate replay failed)",
        )
        print(f"[M2 GATE-3 BLOCKED] RGB-D 坐标链回放失败：{coord_res.failure_reasons}", file=sys.stderr)
        print(f"失败诊断已落盘: {mpath}", file=sys.stderr)
        return 3

    td_cfg = TableDiscoveryConfig(
        min_valid_points=int(rt_cfg.get("min_valid_points", 200)),
        ransac_dist_thresh_m=float(rt_cfg.get("ransac_dist_thresh_m", 0.006)),
        ransac_iters=int(rt_cfg.get("ransac_iters", 250)),
        min_plane_inlier_ratio=float(rt_cfg.get("min_plane_inlier_ratio", 0.35)),
        max_table_tilt_deg=float(rt_cfg.get("max_table_tilt_deg", 6.0)),
        table_z_bounds_m=(
            float(rt_cfg.get("table_z_bounds_m", [-0.08, 0.12])[0]),
            float(rt_cfg.get("table_z_bounds_m", [-0.08, 0.12])[1]),
        ),
        seed=int(rt_cfg.get("ransac_seed", 42)),
    )
    table_res = discover_table_plane(
        coord_res.points_base_m,
        td_cfg,
        workspace_fence=safety_cfg["workspace_fence"],
    )

    if not table_res.ok or table_res.z_table_m is None or table_res.plane_normal is None:
        mpath = _save_failed_manifest(
            out_dir=out_dir,
            run_id=run_id,
            mode=args.mode,
            profile_path=Path(args.camera_profile),
            profile_sha=profile_file_sha,
            safety_path=safety_path,
            safety_sha=safety_sha,
            provenance_bindings=base_provenance,
            table_discovery=table_res.to_dict(),
            failure_reason=f"桌面平面发现失败: {table_res.failure_reason}",
            notes="Stopped at Gate 3 (Table discovery failed)",
        )
        print(f"[M2 GATE-3 BLOCKED] 桌面拟合不可靠或与围栏无有效交集：{table_res.failure_reason}", file=sys.stderr)
        print(f"失败诊断已落盘: {mpath}", file=sys.stderr)
        return 3

    # 强制核验巡拍目标位于安全桌面边界内！
    tgt_ok, tgt_reason = check_target_inside_safe_bounds(target_xy, table_res, margin_m=0.01)
    if not tgt_ok:
        mpath = _save_failed_manifest(
            out_dir=out_dir,
            run_id=run_id,
            mode=args.mode,
            profile_path=Path(args.camera_profile),
            profile_sha=profile_file_sha,
            safety_path=safety_path,
            safety_sha=safety_sha,
            provenance_bindings=base_provenance,
            table_discovery=table_res.to_dict(),
            failure_reason=tgt_reason,
            notes="Stopped at Gate 3 (Target outside safe_work_bounds_xy)",
        )
        print(f"[M2 GATE-3 BLOCKED] {tgt_reason}", file=sys.stderr)
        print(f"失败诊断已落盘: {mpath}", file=sys.stderr)
        return 3

    # 使用目标点处由完整倾斜平面方程算出的真实桌面高度生成候选视角！
    z_table_at_target = table_res.plane_z_at_xy(target_xy[0], target_xy[1])
    if args.mode == "orbit_3d":
        candidates = generate_orbit_3d_viewpoints(
            profile,
            target_xy_m=target_xy,
            z_table_m=z_table_at_target,
            target_height_offset_m=float(mode_cfg.get("target_height_offset_m", 0.030)),
            rings=mode_cfg.get("rings"),
            session_id=args.session_id or f"S01_{args.mode}",
        )
    else:
        candidates = generate_recognition_viewpoints(
            profile,
            target_xy_m=target_xy,
            z_table_m=z_table_at_target,
            target_height_offset_m=float(mode_cfg.get("target_height_offset_m", 0.025)),
            high_z_above_table_m=mode_cfg.get("high_z_above_table_m", [0.33, 0.37]),
            low_z_above_table_m=mode_cfg.get("low_z_above_table_m", [0.16, 0.19]),
            session_id=args.session_id or f"S01_{args.mode}",
        )

    safety_params = DryRunSafetyParams(
        min_camera_table_clearance_m=float(dr_cfg.get("min_camera_table_clearance_m", 0.080)),
        table_contact_margin_m=float(dr_cfg.get("table_contact_margin_m", 0.002)),
        self_contact_margin_m=float(dr_cfg.get("self_contact_margin_m", 0.001)),
        ik_pos_tol_m=float(dr_cfg.get("ik_pos_tol_m", 0.004)),
        ik_rot_tol_deg=float(dr_cfg.get("ik_rot_tol_deg", 3.0)),
        transition_step_deg=float(dr_cfg.get("transition_step_deg", 2.0)),
        max_auto_speed_param=float(dr_cfg.get("max_auto_speed_param", dr_cfg.get("max_auto_speed_deg_s", 18.0))),
        settle_time_per_view_s=float(dr_cfg.get("settle_time_per_view_s", 0.5)),
        min_accepted_views=int(mode_cfg.get("min_accepted_views", 8)),
    )

    dry_res = run_mujoco_capture_dry_run(
        candidates,
        profile,
        table_z_m=table_res.z_table_m,
        table_plane_normal=table_res.plane_normal,
        table_plane_point_m=table_res.plane_point_m,
        safety_yaml_path=safety_path,
        params=safety_params,
        motion_backend=StudioSCurveDryRunBackend(),
    )

    full_provenance = dict(base_provenance)
    full_provenance.update(
        {
            "mjcf_path": dry_res.mjcf_path,
            "mjcf_sha256": dry_res.mjcf_sha256,
            "gripper_state": dry_res.gripper_state,
            "interpolation_spec": dry_res.interpolation_spec,
        }
    )

    replay_frame_records = [
        {
            "frame_id": f.frame_id,
            "role": "table_discovery_replay",
            "rgb_path": f.rgb_path,
            "depth_m_path": f.depth_m_path,
            "timestamp_s": f.camera_timestamp_s,
            "robot_timestamp_s": f.robot_timestamp_s,
            "exposure_us": f.exposure_us,
            "time_base": f.time_base,
            "T_base_link6": [[round(float(v), 6) for v in row] for row in f.T_base_link6],
        }
        for f in replay_frames
    ]

    manifest = CaptureManifest(
        run_id=run_id,
        mode=args.mode,
        dry_run=True,
        plan_executable=dry_res.plan_executable,
        camera_profile_path=str(Path(args.camera_profile).resolve()),
        camera_profile_file_sha256=profile_file_sha,
        safety_limits_path=str(safety_path.resolve()),
        safety_limits_sha256=dry_res.safety_limits_sha256,
        provenance_bindings=full_provenance,
        table_discovery=table_res.to_dict(),
        planning_summary=dry_res.planning_summary,
        viewpoints=dry_res.viewpoints,
        transitions=dry_res.transitions,
        frames=replay_frame_records,
        notes=f"M2.2 offline dry-run ({args.mode}, Studio S-curve adaptive backend); real-robot execution NOT enabled.",
    )
    manifest_path = save_capture_manifest(manifest, out_dir / "capture_manifest.json")

    summary_payload = {
        "run_id": run_id,
        "mode": args.mode,
        "dry_run": True,
        "plan_executable": dry_res.plan_executable,
        "camera_profile_file_sha256": profile_file_sha,
        "safety_limits_sha256": dry_res.safety_limits_sha256,
        "provenance_bindings": full_provenance,
        "table_discovery": table_res.to_dict(),
        "planning_summary": dry_res.planning_summary,
        "manifest_path": str(manifest_path),
    }
    (out_dir / "dry_run_summary.json").write_text(
        json.dumps(summary_payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    s = dry_res.planning_summary
    print("=" * 86)
    print(f"[auto_real2sim M2.2 离线安全预演 DRY-RUN] run_id={run_id} | mode={args.mode}")
    print("=" * 86)
    print(f"Profile File SHA256 : {profile_file_sha[:16]}...")
    print(f"Safety Limits SHA256: {dry_res.safety_limits_sha256[:16]}...")
    print(f"运动规划后端        : {dry_res.interpolation_spec.get('interpolation_model')}")
    print(
        f"倾斜桌面 RANSAC     : Z_med={table_res.z_table_m:+.4f}m (区间高边 {table_res.table_z_max_in_bounds_m:+.4f}m) | "
        f"倾角={table_res.tilt_deg:.2f}° | 内点率={table_res.inlier_ratio:.1%}"
    )
    print(
        f"MuJoCo 视角预演     : 通过 {s['accepted_count']}/{s['total_candidates']} "
        f"(拒绝 {s['rejected_count']}，拒绝分布={s['rejection_reason_counts']})"
    )
    print(
        f"全模型几何距离 & 过渡: {s['transitions_checked']} 段全安全={s['all_transitions_safe']} | "
        f"最小桌距={s['min_table_geom_dist_mm']}mm | 最小自碰距={s['min_self_geom_dist_mm']}mm | "
        f"S曲线估时={s['estimated_duration_s']}s"
    )
    print(f"最终可执行判定      : {'PLAN_EXECUTABLE (DRY-RUN OK)' if dry_res.plan_executable else 'STOPPED / NOT EXECUTABLE'}")
    if dry_res.failure_reason:
        print(f"阻断原因            : {dry_res.failure_reason}")
    print(f"契约 2 输出         : {manifest_path}")
    print("=" * 86)

    return 0 if dry_res.plan_executable else 3


def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="auto_real2sim M2.1: 离线 RGB-D 回放、倾斜桌面发现与 MuJoCo 安全预演")
    p.add_argument("--config", type=str, default=str(DEFAULT_CFG_PATH), help="M2 默认配置 YAML")
    p.add_argument("--camera-profile", type=str, required=True, help="冻结契约 1 (camera_profile.yaml v1.1)")
    p.add_argument("--safety-limits", type=str, default="", help="权威 safety_limits.yaml 路径（非权威路径将被拒绝）")
    p.add_argument("--mode", type=str, default="orbit_3d", choices=["orbit_3d", "recognition"], help="巡拍模式")
    p.add_argument("--replay-dir", type=str, default="", help="离线 RGB-D + 位姿回放目录")
    p.add_argument("--synthetic-replay", action="store_true", help="使用官方 Alicia-M MuJoCo FK 合成离线桌面回放帧")
    p.add_argument("--synthetic-table-z", type=float, default=0.0, help="合成桌面高度 Z (m)")
    p.add_argument("--synthetic-table-tilt-deg", type=float, default=0.0, help="合成桌面倾角 (deg)")
    p.add_argument("--target-x", type=float, default=None, help="目标中心 X (m)")
    p.add_argument("--target-y", type=float, default=None, help="目标中心 Y (m)")
    p.add_argument("--session-id", type=str, default="", help="Session 标识")
    p.add_argument("--run-id", type=str, default="", help="自定义 workspace_runs/<run_id>")
    p.add_argument("--out-dir", type=str, default="", help="自定义输出目录")
    p.add_argument("--dry-run", action="store_true", default=True, help="默认仅 MuJoCo 离线预演")
    p.add_argument("--execute", action="store_true", help="真机执行（M2 离线评审前强制阻断）")
    return p


def main() -> int:
    require_env("msdk", task_name="auto_real2sim M2.1 离线安全巡拍预演")
    prepare_runtime_logs_dir()
    args = build_argparser().parse_args()
    return run_dry_run_pipeline(args)


if __name__ == "__main__":
    raise SystemExit(main())
