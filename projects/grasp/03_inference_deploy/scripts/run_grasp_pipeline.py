"""
run_grasp_pipeline.py — Stage 5 视觉抓取离线回放/合成预览入口（真机执行已硬阻断）

安全边界说明（060/061 入口整改）：
    1. **禁止直发原厂 SDK 与隐式连接设备**：旧版 Stage 5 绕过统一控制器直接调用
       `alicia_m_sdk` / `pyrealsense2`，且在真机尚未完成控制器接入与独立验收前存在
       越权执行与中断自动张爪/回零风险。本文件已彻底移除原厂 SDK 与相机直连代码；
    2. **`--execute` 硬阻断（退出码 4）**：任何 `--execute` 请求在硬件、模型或数据
       初始化前立即明确拒绝，不扫描/不连接串口与相机，不下发任何运动或夹爪指令；
    3. **严格参数防护**：禁用 `argparse` 缩写（`allow_abbrev=False`），`--dry-run` 与
       `--execute` 互斥，拒绝 `--port` / `--onnx` 误用与 `--replay-trial` / `--synthetic-case` 冲突；
    4. **中断零动作**：信号处理仅置中止标志并在 `finally` 恢复原处理器，严禁在异常或
       退出路径触发张爪、回零或任何自动机械臂运动；
    5. **诚实离线预览**：默认 `--dry-run` 仅复用已验收的 P1 只读回放链（`ReplayBackend` +
       `FrozenDetection` + `offline_location.locate` + `estimate_grasp_from_mask`），支持
       内置合成样本（`--synthetic-case`）或已提交的 P1 离线试验目录（`--replay-trial`），
       不代表真机实测通过。

运行方式：
    - 1. 默认内置 P1 合成样本离线预览（零硬件、无头安全）：
         python projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py --dry-run
    - 2. 回放已提交的 P1 离线试验目录并保存可视化预览图：
         python projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py --dry-run --replay-trial runtime_logs/runs/<exp>/normal --save-vis runtime_logs/preview.png
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[4]
DEPLOY_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = Path(__file__).resolve().parent
ROBOT_CORE_DIR = REPO_ROOT / "packages" / "robot_core"
for _p in (str(REPO_ROOT), str(ROBOT_CORE_DIR), str(DEPLOY_ROOT), str(SCRIPTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from grasp_pose_estimator import (
    GraspCandidate,
    build_topdown_tool0_pose,
    estimate_grasp_from_mask,
    load_calibration_context,
    tool0_to_link6,
)

DEPLOY_CFG_PATH = DEPLOY_ROOT / "configs" / "grasp_deploy_config.yaml"
SAFETY_YAML_PATH = REPO_ROOT / "hardware" / "configs" / "safety_limits.yaml"

EXIT_OK = 0
EXIT_ARG_ERROR = 2
EXIT_PREVIEW_FAILED = 3
EXIT_EXECUTE_BLOCKED = 4

SYNTHETIC_CASES = ("normal", "no_depth", "no_pose", "no_target", "operator", "stale")


def letterbox_rgb(img: np.ndarray, new_shape: int = 640) -> Tuple[np.ndarray, float, Tuple[int, int]]:
    h, w = img.shape[:2]
    r = min(new_shape / h, new_shape / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    dw, dh = (new_shape - nw) // 2, (new_shape - nh) // 2
    out = np.full((new_shape, new_shape, 3), 114, dtype=np.uint8)
    out[dh : dh + nh, dw : dw + nw] = resized
    return out, r, (dw, dh)


class Yolo11SegOnnxRunner:
    """轻量级 YOLO11-Seg ONNX 推理辅助类（保留供离线/独立推理复用，不在 Stage 5 入口隐式启用）。"""

    def __init__(self, onnx_path: Path, meta_path: Optional[Path] = None, conf_th: float = 0.45, iou_th: float = 0.45) -> None:
        if not onnx_path.exists():
            raise FileNotFoundError(
                f"未找到训练导出的 ONNX 模型: {onnx_path}\n"
                "请先完成 Stage 1~4（数据采集 -> 标注 -> 划分 -> 运行 train_yolo11_seg.py）！"
            )
        import os
        import onnxruntime as ort

        avail = set(ort.get_available_providers())
        preferred = ("CUDAExecutionProvider", "DmlExecutionProvider", "CPUExecutionProvider")
        providers = [p for p in preferred if p in avail] or ["CPUExecutionProvider"]

        sess_opts = ort.SessionOptions()
        cpu_budget = min(4, max(2, (os.cpu_count() or 4) // 2))
        sess_opts.intra_op_num_threads = cpu_budget
        sess_opts.inter_op_num_threads = 1
        sess_opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        if "DmlExecutionProvider" in providers:
            sess_opts.enable_mem_pattern = False

        self.session = ort.InferenceSession(str(onnx_path), sess_options=sess_opts, providers=providers)
        self.input_name = self.session.get_inputs()[0].name
        self.imgsz = int(self.session.get_inputs()[0].shape[2])
        self.conf_th = float(conf_th)
        self.iou_th = float(iou_th)

        self.names: Dict[int, str] = {}
        if meta_path and meta_path.exists():
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            self.names = {int(k): str(v) for k, v in (meta.get("names") or {}).items()}

    def predict(self, rgb: np.ndarray) -> List[Dict[str, Any]]:
        orig_h, orig_w = rgb.shape[:2]
        lb, ratio, (dw, dh) = letterbox_rgb(rgb, self.imgsz)
        blob = lb.astype(np.float32).transpose(2, 0, 1)[None] / 255.0

        # YOLO11-Seg ONNX 标准输出：output0=(1, 4+nc+32, N), output1=(1, 32, mh, mw)
        out0, proto = self.session.run(None, {self.input_name: blob})
        preds = out0[0].T  # (N, 4 + nc + 32)
        proto = proto[0]   # (32, mh, mw)
        nm = proto.shape[0]
        nc = preds.shape[1] - 4 - nm

        boxes_xywh = preds[:, :4]
        cls_scores = preds[:, 4 : 4 + nc]
        mask_coeffs = preds[:, 4 + nc :]

        cls_ids = np.argmax(cls_scores, axis=1)
        confs = cls_scores[np.arange(len(preds)), cls_ids]
        keep = confs >= self.conf_th
        if not np.any(keep):
            return []

        boxes_xywh = boxes_xywh[keep]
        confs = confs[keep]
        cls_ids = cls_ids[keep]
        mask_coeffs = mask_coeffs[keep]

        # xywh -> xyxy (letterbox 像素坐标)
        x1 = boxes_xywh[:, 0] - boxes_xywh[:, 2] * 0.5
        y1 = boxes_xywh[:, 1] - boxes_xywh[:, 3] * 0.5
        x2 = boxes_xywh[:, 0] + boxes_xywh[:, 2] * 0.5
        y2 = boxes_xywh[:, 1] + boxes_xywh[:, 3] * 0.5

        nms_boxes = np.column_stack([x1, y1, x2 - x1, y2 - y1]).tolist()
        idxs = cv2.dnn.NMSBoxes(nms_boxes, confs.tolist(), self.conf_th, self.iou_th)
        if len(idxs) == 0:
            return []

        mh, mw = proto.shape[1], proto.shape[2]
        proto_flat = proto.reshape(nm, -1)
        results: List[Dict[str, Any]] = []
        for i in np.asarray(idxs).ravel():
            m_logits = (mask_coeffs[i] @ proto_flat).reshape(mh, mw)
            m_prob = 1.0 / (1.0 + np.exp(-np.clip(m_logits, -30.0, 30.0)))
            m_lb = cv2.resize(m_prob, (self.imgsz, self.imgsz), interpolation=cv2.INTER_LINEAR)

            bx1, by1 = int(max(0, np.floor(x1[i]))), int(max(0, np.floor(y1[i])))
            bx2, by2 = int(min(self.imgsz, np.ceil(x2[i]))), int(min(self.imgsz, np.ceil(y2[i])))
            crop_mask = np.zeros_like(m_lb, dtype=np.uint8)
            crop_mask[by1:by2, bx1:bx2] = (m_lb[by1:by2, bx1:bx2] >= 0.5).astype(np.uint8)

            unpad = crop_mask[dh : self.imgsz - dh, dw : self.imgsz - dw]
            full_mask = cv2.resize(unpad, (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)

            cid = int(cls_ids[i])
            results.append(
                {
                    "class_id": cid,
                    "class_name": self.names.get(cid, f"cls_{cid}"),
                    "confidence": float(confs[i]),
                    "bbox_xyxy": [
                        int(round((x1[i] - dw) / ratio)),
                        int(round((y1[i] - dh) / ratio)),
                        int(round((x2[i] - dw) / ratio)),
                        int(round((y2[i] - dh) / ratio)),
                    ],
                    "mask": full_mask,
                }
            )
        results.sort(key=lambda d: d["confidence"], reverse=True)
        return results


def draw_candidates(rgb: np.ndarray, detections: List[Dict[str, Any]], candidates: List[GraspCandidate]) -> np.ndarray:
    vis = rgb.copy()
    for det, cand in zip(detections, candidates):
        color = (40, 235, 130) if cand.is_feasible else (255, 90, 90)
        mask = det["mask"] > 0
        vis[mask] = (vis[mask].astype(np.float32) * 0.55 + np.array(color, dtype=np.float32) * 0.45).astype(np.uint8)
        x1, y1, x2, y2 = det["bbox_xyxy"]
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        tag = (
            f"{cand.class_name} {cand.confidence:.2f} | "
            f"({cand.x_m*1000:.0f},{cand.y_m*1000:.0f},{cand.z_grasp_m*1000:.0f})mm "
            f"w={cand.width_mm:.0f}mm yaw={np.rad2deg(cand.yaw_rad):.0f}deg"
        )
        if not cand.is_feasible:
            tag += f" [REJECT: {cand.reject_reason}]"
        cv2.putText(vis, tag, (max(4, x1), max(18, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.44, color, 1, cv2.LINE_AA)
    return vis


def build_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 5: 视觉抓取离线回放/合成预览入口（默认 --dry-run 严格离线，不连接相机或串口；"
            "--execute 真机执行已硬阻断，退出码 4）"
        ),
        allow_abbrev=False,
    )
    mode_group = parser.add_mutually_exclusive_group()
    mode_group.add_argument(
        "--dry-run",
        action="store_true",
        help="严格离线只读预览/回放模式（默认；严禁连接相机或串口，不下发任何硬件指令）",
    )
    mode_group.add_argument(
        "--execute",
        action="store_true",
        help="真机执行请求（Stage 5 绕过控制器且真机未验收，将在任何硬件初始化前明确拒绝，退出码 4）",
    )
    parser.add_argument(
        "--replay-trial",
        type=str,
        default="",
        help="已提交的 P1 离线回放试验目录（需含 COMMITTED 标记及 SHA-256 校验通过）",
    )
    parser.add_argument(
        "--synthetic-case",
        type=str,
        default=None,
        choices=SYNTHETIC_CASES,
        help="内置 P1 合成离线样本名（未指定 --replay-trial 时生效，默认 normal）",
    )
    parser.add_argument("--target", type=str, default="", help="过滤指定目标类别名（如 block）")
    parser.add_argument("--save-vis", type=str, default="", help="可选：保存离线预览标注图到指定路径")
    parser.add_argument("--show", action="store_true", help="可选：交互弹窗显示离线预览图（默认无头不弹窗）")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出结构化离线预览结果")
    parser.add_argument("--port", type=str, default="", help="已禁用：离线预览不允许指定真机串口")
    parser.add_argument("--onnx", type=str, default="", help="已禁用：当前离线预览使用 P1 冻结掩码回放，不虚报在线 ONNX 推理")
    parser.add_argument("--config", type=str, default=str(DEPLOY_CFG_PATH), help="保留配置路径参数（不触发硬件初始化）")
    return parser


def validate_stage5_args(args: argparse.Namespace) -> Tuple[int, Optional[str]]:
    """
    在任何硬件、相机、模型或数据加载前完成参数互斥与真机执行硬阻断校验。
    返回 `(exit_code, error_message)`；`exit_code == 0` 表示通过校验。
    """
    dry_run = bool(getattr(args, "dry_run", False))
    execute = bool(getattr(args, "execute", False))
    if dry_run and execute:
        return (
            EXIT_ARG_ERROR,
            "[STAGE5 ARG ERROR] 参数冲突：--dry-run 与 --execute 严格互斥，已拒绝启动。",
        )
    if execute:
        return (
            EXIT_EXECUTE_BLOCKED,
            "[STAGE5 EXECUTE BLOCKED] 已在任何硬件初始化前拒绝 --execute 真机执行请求：\n"
            "  - 旧版 Stage 5 绕过统一控制器直发 SDK 指令，且真机抓取尚未通过独立验收；\n"
            "  - 禁止隐式设备连接、禁止直发运动/夹爪命令、禁止中断/退出自动张爪回零；\n"
            "  - 当前入口仅允许使用默认 --dry-run 离线回放或内置合成预览。",
        )

    port = str(getattr(args, "port", "") or "").strip()
    if port:
        return (
            EXIT_ARG_ERROR,
            f"[STAGE5 ARG ERROR] 当前入口仅支持严格离线预览，禁止指定真机串口 --port={port!r}，不会连接任何设备。",
        )

    onnx = str(getattr(args, "onnx", "") or "").strip()
    if onnx:
        return (
            EXIT_ARG_ERROR,
            "[STAGE5 ARG ERROR] 当前 Stage 5 离线预览接入现有 P1 冻结掩码回放，"
            "未启用实时 ONNX 推理预览，拒绝 --onnx 以避免虚报功能。",
        )

    replay_trial = str(getattr(args, "replay_trial", "") or "").strip()
    synthetic_case = getattr(args, "synthetic_case", None)
    if replay_trial and synthetic_case is not None:
        return (
            EXIT_ARG_ERROR,
            "[STAGE5 ARG ERROR] 参数冲突：--replay-trial 与 --synthetic-case 不能同时指定。",
        )
    if synthetic_case is not None and synthetic_case not in SYNTHETIC_CASES:
        return (
            EXIT_ARG_ERROR,
            f"[STAGE5 ARG ERROR] 未知合成样本 --synthetic-case={synthetic_case!r}，可选: {SYNTHETIC_CASES}",
        )
    return EXIT_OK, None


def _candidate_to_summary(cand: GraspCandidate) -> Dict[str, Any]:
    return {
        "class_name": cand.class_name,
        "confidence": round(float(cand.confidence), 4),
        "x_m": round(float(cand.x_m), 6),
        "y_m": round(float(cand.y_m), 6),
        "z_top_m": round(float(cand.z_top_m), 6),
        "z_grasp_m": round(float(cand.z_grasp_m), 6),
        "width_mm": round(float(cand.width_mm), 3),
        "length_mm": round(float(cand.length_mm), 3),
        "yaw_deg": round(float(np.rad2deg(cand.yaw_rad)), 3),
        "n_points": int(cand.n_points),
        "is_feasible": bool(cand.is_feasible),
        "reject_reason": str(cand.reject_reason),
    }


def evaluate_offline_preview(
    args: argparse.Namespace,
    *,
    abort_event: Optional[threading.Event] = None,
) -> Tuple[int, Dict[str, Any]]:
    """
    执行严格离线预览/回放（零硬件、零串口、零相机、零自动运动）。
    返回 `(exit_code, result_dict)`。
    """
    code, err_msg = validate_stage5_args(args)
    if code != EXIT_OK:
        return code, {
            "mode": "execute_blocked" if code == EXIT_EXECUTE_BLOCKED else "arg_error",
            "status": "rejected",
            "step": "admission",
            "reason": err_msg or "rejected",
            "hardware_touched": False,
            "real_execution_allowed": False,
        }

    abort_flag = {"triggered": False}
    prev_handlers: Dict[int, Any] = {}
    is_main = threading.current_thread() is threading.main_thread()

    def _on_signal(signum, frame):
        abort_flag["triggered"] = True

    def _aborted() -> bool:
        return bool(abort_flag["triggered"] or (abort_event is not None and abort_event.is_set()))

    if is_main:
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                prev_handlers[sig] = signal.getsignal(sig)
                signal.signal(sig, _on_signal)
            except (ValueError, OSError):
                pass

    try:
        if _aborted():
            return EXIT_PREVIEW_FAILED, {
                "mode": "dry_run_offline",
                "source": "aborted_before_load",
                "status": "interrupted",
                "step": "before_preview",
                "reason": "operator_interrupt",
                "hardware_touched": False,
                "real_execution_allowed": False,
                "candidates": [],
                "feasible_count": 0,
            }

        from location_record import read_trial
        from offline_location import TimingPolicy, locate
        from replay_backend import FrozenDetection, ReplayBackend
        from verify_location_records import sample as sample_p1_case

        replay_trial_raw = str(getattr(args, "replay_trial", "") or "").strip()
        if replay_trial_raw:
            trial_dir = Path(replay_trial_raw).resolve()
            source_label = f"p1_committed_trial:{trial_dir}"
            try:
                _, cfg, arrays, _, _ = read_trial(trial_dir)
            except Exception as exc:
                return EXIT_PREVIEW_FAILED, {
                    "mode": "dry_run_offline",
                    "source": source_label,
                    "status": "failed",
                    "step": "load_replay_trial",
                    "reason": f"离线回放目录校验失败: {exc}",
                    "hardware_touched": False,
                    "real_execution_allowed": False,
                    "candidates": [],
                    "feasible_count": 0,
                }
        else:
            case_name = getattr(args, "synthetic_case", None) or "normal"
            source_label = f"p1_synthetic:{case_name}"
            cfg, arrays = sample_p1_case(case_name)

        if _aborted() or cfg.get("interrupt"):
            return EXIT_PREVIEW_FAILED, {
                "mode": "dry_run_offline",
                "source": source_label,
                "status": "interrupted",
                "step": "before_location",
                "reason": "operator_interrupt",
                "hardware_touched": False,
                "real_execution_allowed": False,
                "candidates": [],
                "feasible_count": 0,
            }

        backend = ReplayBackend(cfg, arrays)
        snap = backend.get_snapshot()
        binding = cfg["binding"]
        cam_key = str(binding.get("camera") or "wrist")
        cam = snap.cameras.get(cam_key)
        if cam is None:
            return EXIT_PREVIEW_FAILED, {
                "mode": "dry_run_offline",
                "source": source_label,
                "status": "failed",
                "step": "observation",
                "reason": f"missing_camera:{cam_key}",
                "hardware_touched": False,
                "real_execution_allowed": False,
                "candidates": [],
                "feasible_count": 0,
            }

        intr = cam.intrinsics.to_dict()
        detections = FrozenDetection(cfg, arrays["mask"]).predict(cam.rgb, cam.depth_m, intr)
        target_filter = str(getattr(args, "target", "") or "").strip()
        if target_filter:
            detections = [d for d in detections if d.class_name == target_filter]
        if not detections:
            return EXIT_PREVIEW_FAILED, {
                "mode": "dry_run_offline",
                "source": source_label,
                "status": "failed",
                "step": "detection",
                "reason": "no_target",
                "hardware_touched": False,
                "real_execution_allowed": False,
                "candidates": [],
                "feasible_count": 0,
            }

        try:
            surface_pt = locate(
                snap,
                binding,
                cfg["frame"],
                TimingPolicy(**cfg["policy"]),
                cfg["now_s"],
                cfg["pixel"],
            )
        except ValueError as exc:
            return EXIT_PREVIEW_FAILED, {
                "mode": "dry_run_offline",
                "source": source_label,
                "status": "failed",
                "step": "geometry_gate",
                "reason": str(exc),
                "hardware_touched": False,
                "real_execution_allowed": False,
                "candidates": [],
                "feasible_count": 0,
            }

        T_base_link6 = np.asarray(cfg["frame"]["T_base_link6"], dtype=np.float64)
        calib_ctx = dict(
            cfg["calibration"],
            T_link6_cam_cv=np.asarray(binding["T_link6_cam_cv"], dtype=np.float64),
        )
        geom_cfg = dict(cfg["geometry"])

        det_dicts: List[Dict[str, Any]] = []
        candidates: List[GraspCandidate] = []
        for d in detections:
            det_dicts.append(
                {
                    "class_id": int(d.class_id),
                    "class_name": str(d.class_name),
                    "confidence": float(d.confidence),
                    "bbox_xyxy": [int(v) for v in d.bbox_xyxy],
                    "mask": d.mask,
                }
            )
            candidates.append(
                estimate_grasp_from_mask(
                    d.mask,
                    cam.depth_m,
                    intr,
                    T_base_link6,
                    calib_ctx,
                    geom_cfg,
                    class_name=d.class_name,
                    confidence=d.confidence,
                )
            )

        vis = draw_candidates(cam.rgb, det_dicts, candidates)
        saved_vis_path = ""
        save_vis_raw = str(getattr(args, "save_vis", "") or "").strip()
        if save_vis_raw and not _aborted():
            out_path = Path(save_vis_raw)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            ext = out_path.suffix if out_path.suffix else ".png"
            ok_enc, enc_buf = cv2.imencode(ext, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            if not ok_enc:
                raise RuntimeError(f"编码离线预览图失败: {out_path}")
            out_path.write_bytes(enc_buf.tobytes())
            saved_vis_path = str(out_path)

        if bool(getattr(args, "show", False)) and not _aborted():
            win = "Stage 5 Offline Replay Preview (Read-Only, No Hardware)"
            cv2.namedWindow(win, cv2.WINDOW_NORMAL)
            cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            cv2.waitKey(0)
            cv2.destroyAllWindows()

        if _aborted():
            return EXIT_PREVIEW_FAILED, {
                "mode": "dry_run_offline",
                "source": source_label,
                "status": "interrupted",
                "step": "after_preview",
                "reason": "operator_interrupt",
                "hardware_touched": False,
                "real_execution_allowed": False,
                "surface_m": [round(float(x), 6) for x in surface_pt],
                "candidates": [_candidate_to_summary(c) for c in candidates],
                "feasible_count": sum(1 for c in candidates if c.is_feasible),
                "saved_vis_path": saved_vis_path,
            }

        feasible = [c for c in candidates if c.is_feasible]
        status = "success" if feasible else "abstained"
        exit_code = EXIT_OK if feasible else EXIT_PREVIEW_FAILED
        return exit_code, {
            "mode": "dry_run_offline",
            "source": source_label,
            "status": status,
            "step": "offline_grasp_preview",
            "reason": None if feasible else "no_feasible_candidate",
            "hardware_touched": False,
            "real_execution_allowed": False,
            "surface_m": [round(float(x), 6) for x in surface_pt],
            "candidates": [_candidate_to_summary(c) for c in candidates],
            "feasible_count": len(feasible),
            "saved_vis_path": saved_vis_path,
        }
    finally:
        # 严格禁止在退出或异常路径触发任何张爪、回零或设备控制；仅恢复信号处理器。
        if is_main:
            for sig, prev in prev_handlers.items():
                try:
                    signal.signal(sig, prev)
                except (ValueError, OSError):
                    pass


def run_pipeline(
    args: argparse.Namespace,
    *,
    abort_event: Optional[threading.Event] = None,
) -> int:
    exit_code, result = evaluate_offline_preview(args, abort_event=abort_event)
    if bool(getattr(args, "json", False)):
        stream = sys.stdout if exit_code == EXIT_OK else sys.stderr
        print(json.dumps(result, ensure_ascii=False, sort_keys=True), file=stream)
        return exit_code

    if exit_code in (EXIT_ARG_ERROR, EXIT_EXECUTE_BLOCKED):
        print(result["reason"], file=sys.stderr)
        return exit_code

    print("=== Stage 5 严格离线预览/回放模式（零硬件连接，不替代真机验收）===")
    print(f"数据源        : {result.get('source')}")
    print(f"状态          : {result.get('status')} (step={result.get('step')}, reason={result.get('reason')})")
    if "surface_m" in result:
        print(f"表面定位 (m)  : {result['surface_m']}")
    for idx, c in enumerate(result.get("candidates") or [], start=1):
        flag = "OK" if c["is_feasible"] else f"REJECT({c['reject_reason']})"
        print(
            f"  [{idx}] {c['class_name']} conf={c['confidence']:.2f} "
            f"pos=({c['x_m']*1000:.1f},{c['y_m']*1000:.1f},{c['z_grasp_m']*1000:.1f})mm "
            f"w={c['width_mm']:.1f}mm yaw={c['yaw_deg']:.1f}deg -> {flag}"
        )
    if result.get("saved_vis_path"):
        print(f"预览图已保存  : {result['saved_vis_path']}")
    return exit_code


def main(argv: Optional[Sequence[str]] = None) -> int:
    import os
    from shared.env_guard import prepare_runtime_logs_dir, require_env

    require_env("msdk", task_name="Stage 5 视觉抓取离线回放/合成预览")
    os.chdir(prepare_runtime_logs_dir())

    parser = build_argparser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    return run_pipeline(args)


if __name__ == "__main__":
    raise SystemExit(main())
