"""
check_hardware_health.py — Phase 1 软硬件连接自检与契约 1 (v1.1 / M1.2) 生成器

M1.2 升级：
    1. 显式区分 RGB-D 任务准入 (`require_depth=True`) 与单目任务准入 (`require_depth=False`)，
       绝不由输入数据的 `depth.available` 反向降低任务要求；
    2. 明确分别输出 `camera_profile_file_sha256`（原始快照字节摘要，供 capture_manifest 绑定）
       与 `camera_profile_semantic_sha256`（规范化语义摘要）；
    3. UVC 身份仅采信 DirectShow 实际采集后端 `DevicePath` + 快照稳定核验，不依赖 SetupAPI 排序。
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

PHASE1_DIR = Path(__file__).resolve().parents[1]
ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROBOTIC_ROOT), str(PHASE1_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import (
    AUTO_REAL2SIM_ROOT,
    CALIB_YAML_PATH,
    prepare_runtime_logs_dir,
    require_env,
)

from calibration.profile_io import (
    EXPECTED_OPTICAL_CONVENTION,
    CameraProfile,
    compute_profile_file_sha256,
    compute_profile_semantic_sha256,
    import_extrinsic_from_workbench,
    save_camera_profile,
    validate_profile_for_capture,
)
from cameras import DEFAULT_REGISTRY


DEFAULT_CFG_PATH = PHASE1_DIR / "configs" / "default_camera_calib.yaml"


def load_config(path: Path = DEFAULT_CFG_PATH) -> Dict[str, Any]:
    if path.exists():
        return yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    return {}


def probe_robot_serial_readonly(
    default_port: str = "COM9",
    keywords: Optional[List[str]] = None,
) -> Dict[str, Any]:
    """纯只读探测本机串口列表（绝不打开或发送电机指令，100% 物理安全）。"""
    kw = [k.upper() for k in (keywords or ["CH340", "CH341", "CH343", "USB-SERIAL", "CP210", "FTDI"])]
    try:
        import serial.tools.list_ports as list_ports
    except Exception as exc:
        return {"available": False, "error": f"缺少 pyserial: {exc}", "ports": [], "candidate_robot_ports": []}

    ports_out: List[Dict[str, str]] = []
    candidates: List[str] = []
    for p in list_ports.comports():
        desc = str(getattr(p, "description", "") or "")
        hwid = str(getattr(p, "hwid", "") or "")
        dev = str(getattr(p, "device", "") or "")
        ports_out.append({"device": dev, "description": desc, "hwid": hwid})
        upper_all = f"{dev} {desc} {hwid}".upper()
        if dev.upper() == default_port.upper() or any(k in upper_all for k in kw):
            candidates.append(dev)

    return {
        "available": len(candidates) > 0,
        "default_port": default_port,
        "default_port_present": any(p["device"].upper() == default_port.upper() for p in ports_out),
        "candidate_robot_ports": candidates,
        "ports": ports_out,
    }


def evaluate_camera_health(metrics: Dict[str, Any], thresholds: Dict[str, Any], dev_extra: Dict[str, Any]) -> Dict[str, Any]:
    issues: List[str] = []
    warnings: List[str] = []

    min_fps = float(thresholds.get("min_fps", 12.0))
    max_drop = float(thresholds.get("max_drop_rate", 0.10))
    min_depth_valid = float(thresholds.get("min_depth_valid_ratio", 0.35))

    if int(metrics.get("ok_frames", 0)) == 0:
        issues.append("未能采集到任何有效帧")
    if float(metrics.get("measured_fps", 0.0)) < min_fps:
        warnings.append(f"帧率偏低 ({metrics.get('measured_fps')} < {min_fps} FPS)")
    if float(metrics.get("drop_rate", 1.0)) > max_drop:
        issues.append(f"丢帧率超标 ({metrics.get('drop_rate'):.1%} > {max_drop:.1%})")

    if metrics.get("has_depth"):
        dv = metrics.get("depth_valid_ratio_mean")
        if dv is None:
            issues.append("深度通道无有效数据")
        elif float(dv) < min_depth_valid:
            warnings.append(f"深度有效率偏低 ({dv:.1%} < {min_depth_valid:.1%}，请检查镜头是否过近/强反光)")

    intr = metrics.get("intrinsics") or {}
    if not intr.get("calibrated", False):
        warnings.append("相机内参尚未标定（当前为名义值，请运行 run_camera_calibration.py --mode intrinsic）")

    dup_status = str(dev_extra.get("duplicate_status", "") or "")
    if dup_status.startswith("suspected_duplicate") or dup_status == "unverified_identity":
        warnings.append(f"设备身份状态={dup_status}（禁止自动选为主相机，如需使用请显式传 --adapter/--device）")
    elif dup_status == "matched_sdk_endpoint":
        warnings.append(
            f"检测到与 {dev_extra.get('matched_device_adapter')}:{dev_extra.get('matched_device_serial')} "
            f"同容器端点 ({dev_extra.get('match_basis')})，已禁止自动选为主相机"
        )

    if issues:
        status = "FAIL"
    elif warnings:
        status = "WARN"
    else:
        status = "PASS"
    return {"status": status, "issues": issues, "warnings": warnings}


def run_health_check(args: argparse.Namespace) -> Dict[str, Any]:
    cfg = load_config(Path(args.config))
    cam_defaults = cfg.get("camera_defaults", {})
    thresholds = cfg.get("health_thresholds", {})
    robot_cfg = cfg.get("robot_probe", {})

    num_frames = int(args.frames or thresholds.get("num_frames", 25))
    warmup = int(thresholds.get("warmup_frames", 5))
    timeout_ms = int(thresholds.get("timeout_ms", 2000))
    width = int(args.width or cam_defaults.get("width", 640))
    height = int(args.height or cam_defaults.get("height", 480))
    fps = int(args.fps or cam_defaults.get("fps", 30))
    min_depth_m = float(thresholds.get("min_depth_m", 0.05))
    max_depth_m = float(thresholds.get("max_depth_m", 2.50))

    adapter_filter = [args.adapter] if args.adapter else None
    devices, probe_errors = DEFAULT_REGISTRY.discover_all(
        include_mock=bool(args.include_mock),
        adapter_types=adapter_filter,
    )
    explicit_device = bool(args.device)
    if args.device:
        devices = [d for d in devices if d.device_id == args.device or (d.serial and d.serial == args.device)]

    camera_reports: List[Dict[str, Any]] = []
    primary_profile: Optional[CameraProfile] = None
    primary_binding_info: Dict[str, str] = {"status": "none", "reason": ""}

    for dev in devices:
        entry: Dict[str, Any] = {
            "device": dev.to_dict(),
            "status": "FAIL",
            "metrics": None,
            "verdict": None,
            "extrinsic_binding": None,
            "error": None,
        }
        try:
            adapter = DEFAULT_REGISTRY.create(
                dev.adapter_type,
                device_id=dev.device_id,
                width=width,
                height=height,
                fps=fps,
            )
            with adapter:
                metrics = adapter.run_stream_health_check(
                    num_frames=num_frames,
                    warmup_frames=warmup,
                    timeout_ms=timeout_ms,
                    min_depth_m=min_depth_m,
                    max_depth_m=max_depth_m,
                )
                verdict = evaluate_camera_health(metrics, thresholds, dev.extra)
                entry["metrics"] = metrics
                entry["verdict"] = verdict
                entry["status"] = verdict["status"]

                ext_bound = None
                b_status, b_reason = "not_attempted", "未启用 --import-workbench"
                if args.import_workbench and dev.adapter_type == "realsense":
                    ext_bound, b_status, b_reason = import_extrinsic_from_workbench(
                        CALIB_YAML_PATH,
                        expected_serial=dev.serial,
                        expected_mount_id=args.mount_id,
                        expected_mount_revision=args.mount_revision,
                    )
                entry["extrinsic_binding"] = {"status": b_status, "reason": b_reason}

                can_be_primary = explicit_device or bool(dev.extra.get("auto_select_allowed", True))
                if (
                    primary_profile is None
                    and can_be_primary
                    and verdict["status"] in ("PASS", "WARN")
                    and adapter.intrinsics is not None
                ):
                    actual_dev = adapter.device_info or dev
                    raw_scale = actual_dev.extra.get("depth_scale_m_per_unit")
                    res = metrics.get("resolution") or [actual_dev.default_width, actual_dev.default_height]
                    primary_profile = CameraProfile.from_device_and_intrinsics(
                        device_info=actual_dev,
                        intrinsics=adapter.intrinsics,
                        extrinsics=ext_bound,
                        mount={
                            "mount_id": ext_bound.mount_id if ext_bound else args.mount_id,
                            "mount_mode": ext_bound.mount_mode if ext_bound else "",
                            "mount_revision": ext_bound.mount_revision if ext_bound else args.mount_revision,
                            "camera_serial_bound": ext_bound.camera_serial_bound if ext_bound else "",
                            "binding_status": b_status,
                            "unbound_reason": "" if b_status == "bound" else b_reason,
                        },
                        stream={
                            "width": int(res[0]),
                            "height": int(res[1]),
                            "fps": int(actual_dev.default_fps),
                            "color_format": "RGB8",
                            "optical_convention": EXPECTED_OPTICAL_CONVENTION,
                        },
                        depth={
                            "available": bool(metrics.get("has_depth", False)),
                            "unit": "meters" if metrics.get("has_depth") else "none",
                            "already_scaled_to_meters": bool(metrics.get("has_depth", False)),
                            "raw_depth_scale_m_per_unit": float(raw_scale) if raw_scale is not None else None,
                            "aligned_to": "color" if metrics.get("has_depth") else None,
                            "valid_range_m": [min_depth_m, max_depth_m] if metrics.get("has_depth") else None,
                            "valid_range_source": "default_camera_calib.yaml" if metrics.get("has_depth") else "none",
                        },
                        health_metrics={
                            "status": verdict["status"],
                            "measured_fps": metrics["measured_fps"],
                            "drop_rate": metrics["drop_rate"],
                            "depth_valid_ratio_mean": metrics["depth_valid_ratio_mean"],
                            "center_depth_mm_median": metrics["center_depth_mm_median"],
                        },
                        notes="Generated by Phase 1 check_hardware_health.py (v1.1/M1.2)",
                    )
                    primary_binding_info = {"status": b_status, "reason": b_reason}
        except Exception as exc:
            entry["error"] = str(exc)
            entry["verdict"] = {"status": "FAIL", "issues": [str(exc)], "warnings": []}
        camera_reports.append(entry)

    robot_report = probe_robot_serial_readonly(
        default_port=str(robot_cfg.get("default_port", "COM9")),
        keywords=robot_cfg.get("preferred_keywords"),
    )

    run_id = args.run_id or f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_health"
    out_dir = Path(args.out_dir) if args.out_dir else (AUTO_REAL2SIM_ROOT / "workspace_runs" / run_id)
    out_dir.mkdir(parents=True, exist_ok=True)

    profile_path: Optional[Path] = None
    profile_file_sha256: Optional[str] = None
    profile_semantic_sha256: Optional[str] = None
    rgbd_ready, rgbd_reasons = False, []
    mono_ready, mono_reasons = False, []

    if primary_profile is not None:
        profile_path = save_camera_profile(primary_profile, out_dir / "camera_profile.yaml")
        profile_file_sha256 = compute_profile_file_sha256(profile_path)
        profile_semantic_sha256 = compute_profile_semantic_sha256(primary_profile)
        # 显式分别执行 RGB-D 与单目准入检查，绝不让输入数据自行降低任务要求！
        rgbd_ready, rgbd_reasons = validate_profile_for_capture(primary_profile, require_depth=True)
        mono_ready, mono_reasons = validate_profile_for_capture(primary_profile, require_depth=False)

    task_require_depth = args.task_mode == "rgbd"
    task_ready = rgbd_ready if task_require_depth else mono_ready
    task_reasons = rgbd_reasons if task_require_depth else mono_reasons

    report: Dict[str, Any] = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "run_id": run_id,
        "task_mode": args.task_mode,
        "output_dir": str(out_dir),
        "camera_profile_path": str(profile_path) if profile_path else None,
        "camera_profile_file_sha256": profile_file_sha256,
        "camera_profile_semantic_sha256": profile_semantic_sha256,
        "primary_extrinsic_binding": primary_binding_info,
        "m2_task_ready": task_ready,
        "m2_task_blocking_reasons": task_reasons,
        "m2_rgbd_ready": rgbd_ready,
        "m2_rgbd_blocking_reasons": rgbd_reasons,
        "m2_mono_ready": mono_ready,
        "m2_mono_blocking_reasons": mono_reasons,
        "registered_adapters": DEFAULT_REGISTRY.list_adapter_types(include_mock=bool(args.include_mock)),
        "probe_errors": probe_errors,
        "cameras_discovered": len(devices),
        "cameras": camera_reports,
        "robot_serial_readonly": robot_report,
    }

    report_path = out_dir / "hardware_health_report.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    return report


def print_summary(report: Dict[str, Any]) -> None:
    print("=" * 84)
    print(f"[auto_real2sim Phase 1 硬件连接体检 v1.1/M1.2] run_id = {report['run_id']} | task={report['task_mode']}")
    print("=" * 84)
    print(f"已注册适配器 : {', '.join(report['registered_adapters'])}")
    if report["probe_errors"]:
        print(f"探测告警     : {report['probe_errors']}")
    print(f"在线相机数   : {report['cameras_discovered']}")

    for idx, c in enumerate(report["cameras"], 1):
        d = c["device"]
        extra = d.get("extra") or {}
        m = c.get("metrics") or {}
        v = c.get("verdict") or {}
        b = c.get("extrinsic_binding") or {}
        depth_str = (
            f"DepthValid={m.get('depth_valid_ratio_mean', 0.0) * 100:.1f}% "
            f"(center={m.get('center_depth_mm_median')}mm)"
            if m.get("has_depth")
            else "Mono (No Depth)"
        )
        dup_tag = extra.get("duplicate_status", "")
        map_src = extra.get("identity_mapping_source", "")
        vid_pid = f"VID={extra.get('vid')}/PID={extra.get('pid')}" if extra.get("vid") else "VID=?"
        print(
            f"  [{idx}] {c['status']:4s} | {d['adapter_type']}:{d['device_id']} ({d['name']}) | "
            f"{vid_pid} | {dup_tag} ({map_src or 'sdk'}) | FPS={m.get('measured_fps', 0)} | "
            f"Drop={float(m.get('drop_rate', 0))*100:.1f}% | {depth_str}"
        )
        if b.get("status") and b.get("status") != "not_attempted":
            print(f"       [BIND] {b.get('status')}: {b.get('reason')}")
        for w in v.get("warnings", []):
            print(f"       [WARN] {w}")
        for err in v.get("issues", []):
            print(f"       [FAIL] {err}")

    rb = report["robot_serial_readonly"]
    print("-" * 84)
    print(
        f"机械臂串口(只读): 候选口={rb.get('candidate_robot_ports', [])} | "
        f"默认口 {rb.get('default_port')} 在线={rb.get('default_port_present')}"
    )
    print(f"体检报告输出    : {Path(report['output_dir']) / 'hardware_health_report.json'}")
    if report["camera_profile_path"]:
        print(f"契约 1 (v1.1)   : {report['camera_profile_path']}")
        print(f"File SHA-256    : {report['camera_profile_file_sha256'][:16]}... (capture_manifest 绑定值)")
        print(f"Semantic SHA256 : {report['camera_profile_semantic_sha256'][:16]}...")
        print(
            f"M2 准入判定     : RGB-D={'READY' if report['m2_rgbd_ready'] else 'BLOCKED'} | "
            f"Mono={'READY' if report['m2_mono_ready'] else 'BLOCKED'}"
        )
        for r in report.get("m2_task_blocking_reasons", []):
            print(f"  - [M2-{report['task_mode'].upper()}-BLOCK] {r}")
    else:
        print("契约 1 (v1.1)   : 未生成（无可用主相机，可加 --include-mock 做离线演练）")
    print("=" * 84)


def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="auto_real2sim Phase 1 (v1.1/M1.2): 多相机与机械臂串口只读体检")
    p.add_argument("--config", type=str, default=str(DEFAULT_CFG_PATH), help="默认体检配置 YAML")
    p.add_argument("--task-mode", type=str, default="rgbd", choices=["rgbd", "mono"], help="下游任务深度要求（默认 rgbd）")
    p.add_argument("--adapter", type=str, default="", help="仅探测指定适配器，如 realsense / uvc / mock")
    p.add_argument("--device", type=str, default="", help="仅体检指定 device_id 或序列号")
    p.add_argument("--include-mock", action="store_true", help="包含虚拟 MockCameraAdapter（用于无硬件联调）")
    p.add_argument("--mount-id", type=str, default="", help="期望核验的安装位标识（如 wrist_link6）")
    p.add_argument("--mount-revision", type=str, default="", help="期望核验的支架安装版本（如 rev_202612）")
    p.add_argument("--frames", type=int, default=0, help="采集测速帧数（默认读取 YAML）")
    p.add_argument("--width", type=int, default=0, help="请求宽度")
    p.add_argument("--height", type=int, default=0, help="请求高度")
    p.add_argument("--fps", type=int, default=0, help="请求帧率")
    p.add_argument("--run-id", type=str, default="", help="自定义 workspace_runs/<run_id>")
    p.add_argument("--out-dir", type=str, default="", help="自定义输出目录（覆盖 workspace_runs/<run_id>）")
    p.add_argument(
        "--no-import-workbench",
        dest="import_workbench",
        action="store_false",
        help="不尝试从 workbench_sim2real.yaml 匹配历史腕部外参",
    )
    p.set_defaults(import_workbench=True)
    return p


def main() -> int:
    require_env("msdk", task_name="auto_real2sim Phase 1 软硬件体检")
    prepare_runtime_logs_dir()
    args = build_argparser().parse_args()
    report = run_health_check(args)
    print_summary(report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
