"""
run_camera_calibration.py — Phase 1 统一相机标定 CLI（v1.1 / M1.2 独立溯源与防串机版）

M1.2 关键防错升级（落实 M1.1 复审 P0-1 / P0-2 / P1-1 / P1-3）：
    1. 历史裸列表样本（无 `provenance`）默认仅允许复算归档（`binding_status='unbound_legacy_samples'`），
       **绝不**将 `--base-profile` 序列号或命令行 `--mount-id/--mount-revision` 冒充为已验证绑定！
    2. 只有两种合法路径可产出 `bound / READY`：
       - 路径 A：输入 V2 带溯源封包（自动核验 `samples_sha256`、`mount_mode`、并与 `--base-profile`
         独立比对 `camera.serial` 与 `intrinsics_sha256`）；
       - 路径 B：对历史裸列表样本额外传入独立可追溯的 `--attestation-file`（核验样本原始字节
         `samples_file_sha256` + `intrinsics_sha256` + `camera_serial` + 审计签名）。
    3. 显式分别输出 RGB-D (`require_depth=True`) 与单目 (`require_depth=False`) 准入判定，
       由 `--task-mode` 固定任务要求，不让输入数据自行降级；
    4. 请求 `--sync-workbench` 时，若未通过完整绑定与身份核验，直接拒绝写回并返回非零退出码！
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional

import cv2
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

from calibration.hand_eye_solver import (
    UnifiedHandEyeCalibrator,
    load_and_verify_manual_attestation,
)
from calibration.intrinsic_calib import CharucoBoardSpec, IntrinsicCalibrator
from calibration.profile_io import (
    CameraProfile,
    build_default_depth_section,
    build_default_stream_section,
    compute_intrinsics_sha256,
    compute_profile_file_sha256,
    compute_profile_semantic_sha256,
    load_camera_profile,
    save_camera_profile,
    sync_profile_to_workbench,
    validate_profile_for_capture,
)
from cameras import DEFAULT_REGISTRY, CameraIntrinsics, DeviceInfo


DEFAULT_CFG_PATH = PHASE1_DIR / "configs" / "default_camera_calib.yaml"


def load_board_spec(args: argparse.Namespace, cfg: Dict[str, Any]) -> CharucoBoardSpec:
    b = cfg.get("board", {})
    sq_m = float(args.square_mm) / 1000.0 if args.square_mm > 0 else float(b.get("square_len_m", 0.030))
    mk_m = float(args.marker_mm) / 1000.0 if args.marker_mm > 0 else float(b.get("marker_len_m", 0.022))
    return CharucoBoardSpec(
        squares_x=int(b.get("squares_x", 5)),
        squares_y=int(b.get("squares_y", 7)),
        square_len_m=sq_m,
        marker_len_m=mk_m,
        dictionary=str(b.get("dictionary", "DICT_4X4_50")),
        single_marker_len_m=float(b.get("single_marker_len_m", 0.050)),
    )


def resolve_output_dir(args: argparse.Namespace, tag: str) -> Path:
    if args.out_dir:
        out_dir = Path(args.out_dir)
    else:
        run_id = args.run_id or f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{tag}"
        out_dir = AUTO_REAL2SIM_ROOT / "workspace_runs" / run_id
    out_dir.mkdir(parents=True, exist_ok=True)
    return out_dir


def run_intrinsic_interactive(args: argparse.Namespace, cfg: Dict[str, Any]) -> int:
    board_spec = load_board_spec(args, cfg)
    calibrator = IntrinsicCalibrator(spec=board_spec)
    min_views = int(cfg.get("calibration", {}).get("min_intrinsic_views", 8))

    dev = DEFAULT_REGISTRY.auto_select_device(
        prefer_depth=(args.adapter != "uvc"),
        adapter_type=args.adapter or None,
        device_id=args.device or None,
        include_mock=bool(args.include_mock),
    )
    adapter = DEFAULT_REGISTRY.create(
        dev.adapter_type,
        device_id=dev.device_id,
        width=int(args.width or 640),
        height=int(args.height or 480),
        fps=int(args.fps or 30),
    )

    print(f"[Intrinsic] 打开相机: {dev.adapter_type}:{dev.device_id} ({dev.name})")
    print("按键操作: [Space] 采集当前帧 | [c] 开始解算并保存 | [r] 清空重来 | [q/Esc] 退出")

    win = "auto_real2sim Intrinsic Calibration (Space=Capture, C=Solve, Q=Quit)"
    solved_intr: Optional[CameraIntrinsics] = None
    reproj_err = 0.0
    dev_info: DeviceInfo = dev

    with adapter:
        dev_info = adapter.device_info or dev
        try:
            while True:
                frame = adapter.get_frame(timeout_ms=2000)
                ok_det, _, _, vis_rgb, det_msg = calibrator.detect_corners(frame.rgb)
                vis_bgr = cv2.cvtColor(vis_rgb, cv2.COLOR_RGB2BGR)
                hud = f"Views: {calibrator.num_views}/{min_views} | {det_msg}"
                cv2.putText(
                    vis_bgr,
                    hud,
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 255, 180) if ok_det else (0, 120, 255),
                    2,
                )
                cv2.imshow(win, vis_bgr)
                key = cv2.waitKey(10) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("r"):
                    calibrator.clear()
                    print("[Intrinsic] 已清空已采样本。")
                elif key == ord(" "):
                    ok_add, _, msg = calibrator.add_frame(frame.rgb)
                    print(f"[Intrinsic] {msg}" if ok_add else f"[Intrinsic][跳过] {msg}")
                elif key in (ord("c"), ord("C")):
                    res = calibrator.solve(min_views=min_views)
                    print(f"[Intrinsic] {res.message}")
                    if res.ok and res.intrinsics is not None:
                        solved_intr = res.intrinsics
                        reproj_err = res.reproj_error_px
                        break
        finally:
            cv2.destroyAllWindows()

    if solved_intr is None:
        print("[Intrinsic] 未完成内参求解，已退出。")
        return 1

    out_dir = resolve_output_dir(args, f"intrinsic_{dev_info.adapter_type}")
    profile = CameraProfile.from_device_and_intrinsics(
        device_info=dev_info,
        intrinsics=solved_intr,
        health_metrics={"intrinsic_reproj_rms_px": reproj_err, "intrinsic_num_views": calibrator.num_views},
        notes=f"ChArUco intrinsic calibration ({board_spec.squares_x}x{board_spec.squares_y}, {board_spec.square_len_m*1000:.1f}mm)",
    )
    out_path = save_camera_profile(profile, out_dir / "camera_profile.yaml")
    print(
        f"[Intrinsic] 已输出标准契约 1 (v1.1): {out_path} "
        f"(file_sha256={compute_profile_file_sha256(out_path)[:16]}..., "
        f"semantic_sha256={compute_profile_semantic_sha256(profile)[:16]}...)"
    )
    return 0


def _check_base_profile_known_mount(
    base_prof: CameraProfile,
    *,
    expected_mount_id: str,
    expected_mount_revision: str,
    expected_mount_mode: str,
) -> None:
    """核对 --base-profile 中所有已知的非空安装位、安装版本与构型，与样本/核验记录冲突即拒止。"""
    known_checks = []
    if isinstance(base_prof.mount, dict):
        known_checks.append(
            (
                "base_profile.mount",
                str(base_prof.mount.get("mount_id", "") or "").strip(),
                str(base_prof.mount.get("mount_revision", "") or "").strip(),
                str(base_prof.mount.get("mount_mode", "") or "").strip(),
            )
        )
    if base_prof.extrinsics is not None:
        known_checks.append(
            (
                "base_profile.extrinsics",
                str(base_prof.extrinsics.mount_id or "").strip(),
                str(base_prof.extrinsics.mount_revision or "").strip(),
                str(base_prof.extrinsics.mount_mode or "").strip(),
            )
        )

    for loc, k_id, k_rev, k_mode in known_checks:
        if k_id and k_id != expected_mount_id:
            raise ValueError(
                f"安装位冲突：{loc}.mount_id={k_id!r} != 样本/核验记录 {expected_mount_id!r}（禁止跨安装位复用！）"
            )
        if k_rev and k_rev != expected_mount_revision:
            raise ValueError(
                f"安装版本冲突：{loc}.mount_revision={k_rev!r} != 样本/核验记录 {expected_mount_revision!r}（已重装/换版本，禁止直接绑定！）"
            )
        if k_mode and k_mode != expected_mount_mode:
            raise ValueError(
                f"构型冲突：{loc}.mount_mode={k_mode!r} != 当前求解构型 {expected_mount_mode!r}"
            )


def run_hand_eye_from_json(args: argparse.Namespace, cfg: Dict[str, Any]) -> int:
    mount_mode = "eye_in_hand" if args.mode == "eye-in-hand" else "eye_to_hand"
    board_spec = load_board_spec(args, cfg)
    solver = UnifiedHandEyeCalibrator(mount_mode=mount_mode, board_spec=board_spec)

    n = solver.load_samples_json(args.from_json)
    print(
        f"[Hand-Eye] 已加载 {n} 组配对样本: {args.from_json} "
        f"(samples_file_sha256={solver.samples_file_sha256[:16]}..., "
        f"provenance={'V2_VERIFIED' if solver.samples_provenance else 'LEGACY_UNBOUND'})"
    )

    base_prof: Optional[CameraProfile] = load_camera_profile(args.base_profile) if args.base_profile else None
    if base_prof is not None:
        cam_meta = dict(base_prof.camera)
        intr = base_prof.intrinsics
        stream_meta = dict(base_prof.stream) if base_prof.stream is not None else None
        depth_meta = dict(base_prof.depth) if base_prof.depth is not None else None
        health = dict(base_prof.health_metrics)
    else:
        cam_meta = {
            "adapter_type": args.adapter or "realsense",
            "device_id": args.device or "offline_json",
            "name": "Intel RealSense D405 (offline solve)" if (args.adapter or "realsense") == "realsense" else "Camera",
            "serial": "",
            "firmware": "",
            "has_depth": (args.adapter or "realsense") == "realsense",
        }
        intr = CameraIntrinsics(
            width=int(args.width or 640),
            height=int(args.height or 480),
            fx=385.0,
            fy=385.0,
            cx=320.0,
            cy=240.0,
            calibrated=False,
            distortion_model="none",
            source="offline_placeholder",
        )
        stream_meta = build_default_stream_section(cam_meta, intr)
        depth_meta = build_default_depth_section(cam_meta)
        health = {}

    binding_status = "unbound_legacy_samples"
    unbound_reason = ""
    sample_hist_mount_id = ""
    sample_hist_mount_rev = ""
    verified_attestation: Optional[Dict[str, str]] = None

    if solver.samples_provenance is not None:
        prov = solver.samples_provenance
        sample_hist_mount_id = prov.mount_id
        sample_hist_mount_rev = prov.mount_revision
        if args.camera_serial and args.camera_serial.strip() != prov.camera_serial:
            raise ValueError(
                f"命令行 --camera-serial={args.camera_serial!r} 与 V2 样本溯源 {prov.camera_serial!r} 冲突"
            )
        if args.mount_id and args.mount_id.strip() != prov.mount_id:
            raise ValueError(f"命令行 --mount-id={args.mount_id!r} 与 V2 样本溯源 {prov.mount_id!r} 冲突")
        if args.mount_revision and args.mount_revision.strip() != prov.mount_revision:
            raise ValueError(
                f"命令行 --mount-revision={args.mount_revision!r} 与 V2 样本溯源 {prov.mount_revision!r} 冲突"
            )

        if base_prof is not None:
            base_serial = str(base_prof.camera.get("serial", "") or "").strip()
            if base_serial != prov.camera_serial:
                raise ValueError(
                    f"--base-profile 相机序列号 {base_serial!r} 与 V2 样本溯源 {prov.camera_serial!r} 不一致！"
                )
            base_intr_sha = compute_intrinsics_sha256(base_prof.intrinsics)
            if base_intr_sha != prov.intrinsics_sha256:
                raise ValueError(
                    f"--base-profile 内参指纹 ({base_intr_sha[:16]}...) 与 V2 样本溯源 ({prov.intrinsics_sha256[:16]}...) 不一致！"
                )
            # 核对基准配置中已知的安装位、安装版本与构型（防重装后沿用旧样本！）
            _check_base_profile_known_mount(
                base_prof,
                expected_mount_id=prov.mount_id,
                expected_mount_revision=prov.mount_revision,
                expected_mount_mode=mount_mode,
            )
            binding_status = "bound"
        else:
            cam_meta["serial"] = prov.camera_serial
            cam_meta["device_id"] = prov.camera_serial
            binding_status = "bound_without_base_profile"
            unbound_reason = "V2 样本自带溯源，但未传入 --base-profile 核验真实内参指纹与当前安装状态"
    elif args.attestation_file:
        if base_prof is None:
            raise ValueError("使用 --attestation-file 恢复历史样本绑定时，必须同时传入 --base-profile 核验相机与内参指纹")
        att = load_and_verify_manual_attestation(
            args.attestation_file,
            samples_file_sha256=solver.samples_file_sha256,
            expected_mount_mode=mount_mode,
        )
        base_serial = str(base_prof.camera.get("serial", "") or "").strip()
        if base_serial != att["camera_serial"]:
            raise ValueError(
                f"人工核验记录 camera_serial={att['camera_serial']!r} 与 --base-profile 序列号 {base_serial!r} 不一致！"
            )
        base_intr_sha = compute_intrinsics_sha256(base_prof.intrinsics)
        if base_intr_sha != att["intrinsics_sha256"]:
            raise ValueError(
                f"人工核验记录 intrinsics_sha256 ({att['intrinsics_sha256'][:16]}...) "
                f"与 --base-profile 内参指纹 ({base_intr_sha[:16]}...) 不一致！"
            )
        _check_base_profile_known_mount(
            base_prof,
            expected_mount_id=att["mount_id"],
            expected_mount_revision=att["mount_revision"],
            expected_mount_mode=mount_mode,
        )
        sample_hist_mount_id = att["mount_id"]
        sample_hist_mount_rev = att["mount_revision"]
        verified_attestation = att
        binding_status = "bound_via_manual_attestation"
    else:
        binding_status = "unbound_legacy_samples"
        unbound_reason = (
            "历史样本文件缺少设备/安装/内参指纹溯源；单靠 --base-profile 或命令行标签不能证明样本来源，"
            "仅允许离线归档（请重新带溯源采样或提供经核验的 --attestation-file）"
        )

    res = solver.solve(
        min_samples=4,
        run_leave_one_out=True,
        attestation=verified_attestation,
    )
    print(res.message)
    if not res.ok or res.extrinsics is None:
        return 1

    ext = res.extrinsics
    out_dir = resolve_output_dir(args, mount_mode)
    profile = CameraProfile(
        camera=cam_meta,
        intrinsics=intr,
        extrinsics=ext,
        mount={
            "mount_id": ext.mount_id,
            "mount_mode": mount_mode,
            "mount_revision": ext.mount_revision,
            "sample_historical_mount_id": sample_hist_mount_id,
            "sample_historical_mount_revision": sample_hist_mount_rev,
            "camera_serial_bound": ext.camera_serial_bound,
            "binding_status": binding_status,
            "unbound_reason": unbound_reason,
        },
        stream=stream_meta,
        depth=depth_meta,
        health_metrics=health,
        notes=f"Solved from {Path(args.from_json).name} ({mount_mode}, binding={binding_status})",
    )
    out_path = save_camera_profile(profile, out_dir / "camera_profile.yaml")
    file_sha = compute_profile_file_sha256(out_path)
    sem_sha = compute_profile_semantic_sha256(profile)

    rgbd_ready, rgbd_reasons = validate_profile_for_capture(profile, require_depth=True)
    mono_ready, mono_reasons = validate_profile_for_capture(profile, require_depth=False)
    active_reasons = rgbd_reasons if args.task_mode == "rgbd" else mono_reasons

    print(
        f"[Hand-Eye] 已输出标准契约 1 (v1.1): {out_path}\n"
        f"           file_sha256={file_sha[:16]}... | semantic_sha256={sem_sha[:16]}..."
    )
    print(
        f"[Hand-Eye] M2 准入判定: RGB-D={'READY' if rgbd_ready else 'BLOCKED'} | "
        f"Mono={'READY' if mono_ready else 'BLOCKED'} (当前任务={args.task_mode})"
    )
    for r in active_reasons:
        print(f"  - [M2-{args.task_mode.upper()}-BLOCK] {r}")

    if args.sync_workbench:
        wb_target = Path(args.workbench_yaml) if args.workbench_yaml else CALIB_YAML_PATH
        try:
            wb_path = sync_profile_to_workbench(
                profile,
                wb_target,
                allow_replace_identity=bool(args.allow_replace_identity),
            )
            print(f"[Hand-Eye] 已安全核验身份并原子写回 {wb_path}")
        except Exception as exc:
            print(f"[Hand-Eye][SYNC REFUSED] 写回 workbench 被拒绝（目标文件未修改）：{exc}", file=sys.stderr)
            return 3
    else:
        print("[Hand-Eye] 提示：未指定 --sync-workbench，未修改 hardware/calibration/workbench_sim2real.yaml。")
    return 0


def build_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="auto_real2sim Phase 1 (v1.1/M1.2): 统一相机内参 / 手眼标定 CLI")
    p.add_argument("--config", type=str, default=str(DEFAULT_CFG_PATH), help="默认标定配置 YAML")
    p.add_argument("--task-mode", type=str, default="rgbd", choices=["rgbd", "mono"], help="下游任务深度要求（默认 rgbd）")
    p.add_argument(
        "--mode",
        type=str,
        required=True,
        choices=["intrinsic", "eye-in-hand", "eye-to-hand"],
        help="标定模式：内参 / 眼在手上 / 眼在手外",
    )
    p.add_argument("--adapter", type=str, default="", help="指定相机适配器 (realsense / uvc / mock)")
    p.add_argument("--device", type=str, default="", help="指定 device_id 或序列号")
    p.add_argument("--camera-serial", type=str, default="", help="核对用相机序列号（仅核对 V2 溯源，不可替代溯源）")
    p.add_argument("--mount-id", type=str, default="", help="核对用安装位标识")
    p.add_argument("--mount-revision", type=str, default="", help="核对用安装支架版本")
    p.add_argument("--include-mock", action="store_true", help="允许选择虚拟 MockCameraAdapter")
    p.add_argument("--from-json", type=str, default="", help="离线从 V2 溯源封包或历史样本 JSON 求解")
    p.add_argument("--base-profile", type=str, default="", help="用于独立核验设备序列号与内参指纹的基准 camera_profile.yaml")
    p.add_argument("--attestation-file", type=str, default="", help="历史无身份样本的独立人工核验记录 YAML/JSON")
    p.add_argument("--square-mm", type=float, default=0.0, help="实测 ChArUco 棋盘方格边长(mm)，覆盖默认 30.0")
    p.add_argument("--marker-mm", type=float, default=0.0, help="实测 ChArUco 标签边长(mm)，覆盖默认 22.0")
    p.add_argument("--width", type=int, default=0, help="请求图像宽度")
    p.add_argument("--height", type=int, default=0, help="请求图像高度")
    p.add_argument("--fps", type=int, default=0, help="请求帧率")
    p.add_argument("--run-id", type=str, default="", help="自定义 workspace_runs/<run_id>")
    p.add_argument("--out-dir", type=str, default="", help="自定义输出目录")
    p.add_argument("--workbench-yaml", type=str, default="", help="覆盖默认 workbench_sim2real.yaml 路径（用于测试）")
    p.add_argument("--sync-workbench", action="store_true", help="显式按字段原子合并回 workbench_sim2real.yaml")
    p.add_argument("--allow-replace-identity", action="store_true", help="允许携带完整新身份替换历史不同身份记录")
    return p


def main() -> int:
    require_env("msdk", task_name="auto_real2sim Phase 1 统一相机标定")
    prepare_runtime_logs_dir()
    args = build_argparser().parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8")) if Path(args.config).exists() else {}

    if args.mode == "intrinsic":
        return run_intrinsic_interactive(args, cfg)

    if args.from_json:
        return run_hand_eye_from_json(args, cfg)

    print(
        "[Hand-Eye] 实时采集模式请通过带 V2 溯源的采样流程保存样本后传入 `--from-json`，\n"
        "或等待 Phase 2 安全门禁就绪后执行自动多姿态采样（Phase 1 严禁未经安全预演驱动机械臂自主运动）。"
    )
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
