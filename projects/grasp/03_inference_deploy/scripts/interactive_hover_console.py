"""
interactive_hover_console.py — 模块化 HD 720p 视觉与 6-DoF 抓取控制台 V6 (基于 robot_core)

V6 架构全面升级：
    1. **全面对接 Layer-1 `robot_core.RobotPlatform`**：
       - 机械臂 / 夹爪 / D405 高清相机 / 60 点压触电子皮肤全部通过 `RobotPlatform.from_profile(...)` 统一管理；
       - 自动 `pick` 的柔触抓取、滑移补力与柔顺松爪完全委托给底层 `bot.adaptive_grasp()` / `bot.release()`
         （压触力控策略统一由底层 `robot_core` / 上位机维护，本层零重复力控代码！）；
       - 原生支持 `--mock`（加载 `mock_robot_dev.yaml`）实现零硬件全流程联调。
    2. **可插拔视觉识别接口 (`BasePerceptionModel`)**：
       - 自动扫描 `03_inference_deploy/models/*.onnx` 并读取 `configs/perception_profiles.yaml`；
       - 控制台动态识别当前模型的所有类别与中英文别名（不再写死 block/pen/cap/stone）；
       - 支持启动前手动选择 (`--select` / `--model`) 与终端实时热切换 (`model list` / `model use <名>` / `model conf <阈值>`)。
    3. **独立 6-DoF 抓取姿态预测接口 (`BaseGraspPredictor` / `GraspPose6D`)**：
       - 默认内置 `mask_depth_topdown`（现有 Mask + 深度俯抓，自动封装为标准 4×4 `T_base_grasp`）；
       - 支持多候选排序与通用 6-DoF IK（俯抓 / 斜抓 / 点云抓取预测器均可通过 `--predictor` 或 `predictor use` 热切换）。
    4. **更贴心的操控指令**：
       - 新增 `move space`（平滑回固定安全区正中心 + 安全高度 12 cm）与 `move park`（安全停泊不退出）；
       - 保留 `move o/O x y z`（相对偏移）与 `move a/A x y [z]`（绝对坐标）；
       - 手动夹爪速度 `sg` 下限放宽至 `5~300`（默认温和速度 `40`），手动 `close [val]` 更平缓可控。
"""

from __future__ import annotations

import argparse
import queue
import signal
import sys
import threading
from threading import RLock
import time
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml

DEPLOY_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEPLOY_DIR.parents[2]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "apps"), str(DEPLOY_DIR), str(Path(__file__).resolve().parent)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import prepare_runtime_logs_dir, require_env

if __name__ == "__main__":
    require_env("msdk", task_name="模块化 HD 720p 视觉与 6-DoF 抓取控制台 V6")
    prepare_runtime_logs_dir()

from grasp_pose_estimator import (
    CALIB_YAML_PATH,
    build_topdown_tool0_pose,
    load_calibration_context,
    tool0_to_link6,
)
from hover_above_target import solve_hover_ik
from perception import BasePerceptionModel, DetectionResult, PerceptionManager
from predictors import BaseGraspPredictor, GraspObservation, GraspPose6D, GraspPredictorRegistry
from robot_core import RobotPlatform
from robot_core.requirements import (
    CameraRequirement, TactileRequirement, TaskDeviceRequirements, validate_camera_frame,
)
from robot_core.platform import PROFILES_DIR as ROBOT_PROFILES_DIR
from robot_core.shutdown_policy import ExitReason
from robot_core.types import CameraFrame, GripperState, TactileFrame
from v6_task_runner import (
    CommandProgress,
    StepOutcome,
    TaskExecutionRecord,
    evaluate_action_result,
    evaluate_grasp_outcome,
    evaluate_pick_admission,
    evaluate_release_outcome,
    record_task_result,
    verify_tactile_hold_proof,
)

DEPLOY_CFG_PATH = DEPLOY_DIR / "configs" / "grasp_deploy_config.yaml"
FRAME_MAX_AGE_S = 0.5  # host perf_counter, measured from capture rather than inference


class TaskUnavailable(RuntimeError):
    """Reject the current command without consuming further waypoints."""


def cleanup_v6_console(
    *,
    state: Dict[str, Any],
    interrupted: threading.Event,
    inhibit_exit_motion: threading.Event,
    exit_reason: ExitReason,
    park_requested: bool,
    dry_run: bool,
    bot: RobotPlatform,
    preview_req: TaskDeviceRequirements,
    hub: Any,
    cv2_mod: Any = None,
    cmd_worker_thread: Any = None,
    worker_join_timeout_s: float = 2.0,
) -> Dict[str, Any]:
    """
    V6 控制台统一退出清理路径（P0-03C）：
      - 先停止接收业务命令并有界等待 cmd_worker 线程收尾；
      - 视觉线程、检测模型、预测器、OpenCV 窗口与底层平台彼此独立容错清理，不因前序抛错跳过后续释放；
      - 彻底移除基于夹爪开度 `< 600` 的退出自动松爪；
      - 经 robot_core 统一退出策略把关停泊许可，并仅在确认停泊与清理成功时打印成功横幅。
    """
    state["quit"] = True
    interrupted.set()

    cleanup_errors: List[str] = []
    incomplete_handles: List[str] = []

    if cmd_worker_thread is not None:
        try:
            join_fn = getattr(cmd_worker_thread, "join", None)
            if callable(join_fn) and cmd_worker_thread is not threading.current_thread():
                join_fn(timeout=max(0.0, float(worker_join_timeout_s)))
            is_alive_fn = getattr(cmd_worker_thread, "is_alive", None)
            alive = is_alive_fn() if callable(is_alive_fn) else False
            if isinstance(alive, bool) and alive:
                inhibit_exit_motion.set()
                incomplete_handles.append("v6.cmd_worker")
        except Exception as exc:
            inhibit_exit_motion.set()
            cleanup_errors.append(f"v6.cmd_worker.join: {type(exc).__name__}: {exc}")

    vision_still_alive = False
    if hub is not None:
        try:
            stop_ret = hub.stop()
            if stop_ret is False:
                vision_still_alive = True
        except Exception as exc:
            cleanup_errors.append(f"v6.hub.stop: {type(exc).__name__}: {exc}")
        hub_thr = getattr(hub, "_thread", None)
        if hub_thr is not None:
            is_alive_fn = getattr(hub_thr, "is_alive", None)
            alive_v = is_alive_fn() if callable(is_alive_fn) else False
            if isinstance(alive_v, bool) and alive_v:
                vision_still_alive = True

    if vision_still_alive:
        inhibit_exit_motion.set()
        incomplete_handles.append("v6.vision_worker")
    else:
        closed_set = getattr(hub, "_closed_plugins", None)
        if not isinstance(closed_set, set):
            closed_set = set()
            if hub is not None:
                try:
                    setattr(hub, "_closed_plugins", closed_set)
                except Exception:
                    pass
        for step_name, attr_name in (
            ("v6.perception.close", "perception"),
            ("v6.predictor.close", "predictor"),
        ):
            if step_name in closed_set:
                continue
            plugin_obj = getattr(hub, attr_name, None) if hub is not None else None
            if plugin_obj is None:
                continue
            try:
                plugin_obj.close()
                closed_set.add(step_name)
            except Exception as exc:
                cleanup_errors.append(f"{step_name}: {type(exc).__name__}: {exc}")

    try:
        if cv2_mod is not None:
            cv2_mod.destroyAllWindows()
    except Exception as exc:
        cleanup_errors.append(f"v6.cv2.destroyAllWindows: {type(exc).__name__}: {exc}")

    allow_park = False
    if not dry_run and bot.arm is not None and not inhibit_exit_motion.is_set() and park_requested:
        try:
            readiness_ok = bool(bot.check_readiness(preview_req).ok)
        except Exception as exc:
            readiness_ok = False
            cleanup_errors.append(f"v6.check_readiness: {type(exc).__name__}: {exc}")
        if readiness_ok:
            try:
                decision = bot.evaluate_exit_decision(
                    exit_reason=exit_reason,
                    park_requested=True,
                    readiness_ok=True,
                )
                allow_park = bool(decision.allow_park)
            except Exception as exc:
                allow_park = False
                cleanup_errors.append(f"v6.evaluate_exit_decision: {type(exc).__name__}: {exc}")

    if allow_park:
        print("\n正在按安全策略平滑停泊并断开底层 RobotPlatform...", flush=True)

    try:
        if hasattr(bot, "_pending_exit_reason"):
            bot._pending_exit_reason = exit_reason
        bot.disconnect(park_first=allow_park)
    except Exception as exc:
        cleanup_errors.append(f"v6.bot.disconnect: {type(exc).__name__}: {exc}")

    report = getattr(bot, "last_shutdown_result", None)
    if report is not None:
        for h in report.incomplete_resources:
            if h not in incomplete_handles:
                incomplete_handles.append(h)
        for e in report.errors:
            cleanup_errors.append(e)

    confirmed_park_and_exit = bool(
        allow_park
        and report is not None
        and report.ok
        and report.park_confirmed
        and not cleanup_errors
        and not incomplete_handles
    )
    if confirmed_park_and_exit:
        print("✓ 已安全停泊并退出。", flush=True)
    elif cleanup_errors or incomplete_handles or (report is not None and report.manual_intervention_required):
        print(
            f"! 退出清理存在未确认/异常项（reason={exit_reason.value}, park_allowed={allow_park}, "
            f"incomplete={incomplete_handles}, errors={len(cleanup_errors)}），请人工核查现场状态。",
            flush=True,
        )
    elif allow_park:
        print("! 已执行断开，但未确认安全停泊到位，请人工核查机械臂位置。", flush=True)
    else:
        print("✓ 已断开连接并退出（未执行自动停泊/松爪）。", flush=True)

    return {
        "exit_reason": exit_reason.value,
        "park_requested": bool(park_requested),
        "park_allowed": bool(allow_park),
        "confirmed_park_and_exit": confirmed_park_and_exit,
        "cleanup_errors": cleanup_errors,
        "incomplete_handles": incomplete_handles,
        "shutdown_report": report,
    }


def vision_requirements(camera: str, *, dry_run: bool, tactile_enabled: bool,
                        force: bool = False) -> TaskDeviceRequirements:
    """Visual preview needs RGB-D. Physical pick additionally needs both fingers."""
    tactile = None
    if tactile_enabled or force:
        tactile = TactileRequirement(required=force, require_both_fingers=True,
                                       max_frame_age_s=FRAME_MAX_AGE_S)
    return TaskDeviceRequirements(
        require_arm=not dry_run, require_gripper=not dry_run,
        cameras=(CameraRequirement(camera, require_depth=True, max_frame_age_s=FRAME_MAX_AGE_S),),
        tactile=tactile,
    )

OBS_JOINTS_DEG = [0.0, -55.0, -45.0, 0.0, -45.0, 0.0]


# ==============================================================================
# 1. 通用工具函数：排序、指令解析、安全区投影、底层 Profile 组装
# ==============================================================================
def rank_grasps_near_to_far(
    detections: List[DetectionResult],
    poses: List[GraspPose6D],
    max_pick_width_mm: float = 68.0,
) -> List[Dict[str, Any]]:
    """
    将预测器输出的 6-DoF 抓取候选按对象归组，并按距基座从近到远为同类编号 (#1, #2...)。
    若某 6-DoF 预测器对同一物体输出多个候选姿态（Top-K），会按 score 降序保留在 `candidates` 列表中供 IK 逐一优选。
    """
    grouped: Dict[Any, List[GraspPose6D]] = defaultdict(list)
    for idx, pose in enumerate(poses):
        key = ("det", pose.detection_index) if pose.detection_index is not None else ("free", idx)
        grouped[key].append(pose)

    items: List[Dict[str, Any]] = []
    for key, cand_list in grouped.items():
        cand_list.sort(key=lambda p: (bool(p.is_feasible), float(p.score)), reverse=True)
        best = cand_list[0]
        det: Optional[DetectionResult] = None
        if key[0] == "det":
            di = int(key[1])
            if 0 <= di < len(detections):
                det = detections[di]
        dist_mm = float(np.hypot(best.x_m, best.y_m) * 1000.0) if (best.n_points > 0 or best.x_m != 0.0 or best.y_m != 0.0) else 9999.0
        pick_ok = bool(best.is_feasible and 5.0 <= best.width_mm <= max_pick_width_mm)
        items.append(
            {
                "det": det,
                "pose": best,
                "candidates": cand_list,
                "class_name": best.class_name,
                "dist_mm": dist_mm,
                "pick_feasible": pick_ok,
                "rank": 0,
            }
        )

    items.sort(key=lambda x: (x["dist_mm"], x["pose"].y_m))
    per_cls: Dict[str, int] = defaultdict(int)
    for it in items:
        per_cls[it["class_name"]] += 1
        it["rank"] = per_cls[it["class_name"]]
    return items


def parse_target_and_rank(
    tokens: List[str],
    perception: Optional[BasePerceptionModel] = None,
) -> Tuple[str, int]:
    """解析目标类别与同类编号（动态调用当前识别模型的别名与词表，支持任意新训练类别）。"""
    if not tokens:
        return "", 1

    def _resolve(raw: str) -> str:
        if perception is not None:
            return perception.resolve_class_name(raw)
        return str(raw or "").strip().lower()

    first = tokens[0].strip()
    rank = 1
    if "#" in first:
        name_part, idx_part = first.split("#", 1)
        tgt = _resolve(name_part)
        if idx_part.isdigit() and int(idx_part) >= 1:
            rank = int(idx_part)
        return tgt, rank
    tgt = _resolve(first)
    if len(tokens) >= 2:
        sec = tokens[1].lstrip("#")
        if sec.isdigit() and int(sec) >= 1:
            rank = int(sec)
    return tgt, rank


def compute_scan_view_work_bounds(
    depth_m: np.ndarray,
    intr: Dict[str, Any],
    T_base_link6_scan: np.ndarray,
    T_link6_cam_cv: np.ndarray,
    z_table_m: float,
    margin_ratio: float = 0.12,
) -> Optional[Dict[str, float]]:
    h, w = depth_m.shape[:2]
    stride = max(4, w // 160)
    x0, x1 = int(w * margin_ratio), int(w * (1.0 - margin_ratio))
    y0, y1 = int(h * margin_ratio), int(h * (1.0 - margin_ratio))
    sub = depth_m[y0:y1:stride, x0:x1:stride]
    vs, us = np.mgrid[y0:y1:stride, x0:x1:stride]
    valid = np.isfinite(sub) & (sub >= 0.08) & (sub <= 0.90)
    if np.count_nonzero(valid) < 80:
        return None

    z = sub[valid].astype(np.float64)
    x = (us[valid].astype(np.float64) - float(intr["cx"])) * z / float(intr["fx"])
    y = (vs[valid].astype(np.float64) - float(intr["cy"])) * z / float(intr["fy"])
    pts_cam = np.column_stack([x, y, z])

    T_base_cam = np.asarray(T_base_link6_scan, dtype=np.float64) @ np.asarray(T_link6_cam_cv, dtype=np.float64)
    pts_base = (T_base_cam[:3, :3] @ pts_cam.T).T + T_base_cam[:3, 3]
    on_table = np.abs(pts_base[:, 2] - z_table_m) <= 0.06
    pts_use = pts_base[on_table] if np.count_nonzero(on_table) >= 50 else pts_base

    x_lo = float(np.clip(np.percentile(pts_use[:, 0], 3), 0.12, 0.44))
    x_hi = float(np.clip(np.percentile(pts_use[:, 0], 97), x_lo + 0.08, 0.48))
    y_lo = float(np.clip(np.percentile(pts_use[:, 1], 3), -0.24, 0.18))
    y_hi = float(np.clip(np.percentile(pts_use[:, 1], 97), y_lo + 0.08, 0.24))
    return {
        "x_min": round(x_lo, 4),
        "x_max": round(x_hi, 4),
        "y_min": round(y_lo, 4),
        "y_max": round(y_hi, 4),
    }


def project_base_zone_to_image(
    bounds: Dict[str, float],
    z_table_m: float,
    T_base_link6: np.ndarray,
    T_link6_cam_cv: np.ndarray,
    intr: Dict[str, Any],
) -> Optional[np.ndarray]:
    corners_base = np.array(
        [
            [bounds["x_min"], bounds["y_min"], z_table_m],
            [bounds["x_max"], bounds["y_min"], z_table_m],
            [bounds["x_max"], bounds["y_max"], z_table_m],
            [bounds["x_min"], bounds["y_max"], z_table_m],
        ],
        dtype=np.float64,
    )
    T_base_cam = np.asarray(T_base_link6, dtype=np.float64) @ np.asarray(T_link6_cam_cv, dtype=np.float64)
    T_cam_base = np.linalg.inv(T_base_cam)
    pts_cam = (T_cam_base[:3, :3] @ corners_base.T).T + T_cam_base[:3, 3]
    if np.any(pts_cam[:, 2] <= 0.04):
        return None
    us = pts_cam[:, 0] * float(intr["fx"]) / pts_cam[:, 2] + float(intr["cx"])
    vs = pts_cam[:, 1] * float(intr["fy"]) / pts_cam[:, 2] + float(intr["cy"])
    return np.column_stack([us, vs]).astype(np.int32)


def save_scan_zone_to_yaml(bounds: Dict[str, float], z_table_m: float, yaml_path: Path = CALIB_YAML_PATH) -> None:
    cfg: Dict[str, Any] = {}
    if yaml_path.exists():
        loaded = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            cfg = loaded
    ws_map = cfg.setdefault("workspaces", {})
    ws_map["scan_safe_zone"] = {
        "label": "Scan 视角锚定安全区",
        "x_min": float(bounds["x_min"]),
        "x_max": float(bounds["x_max"]),
        "y_min": float(bounds["y_min"]),
        "y_max": float(bounds["y_max"]),
        "z_table_m": round(float(z_table_m), 4),
        "z_clearance_m": 0.015,
        "source": "scan_view_anchor",
        "scan_joints_deg": list(OBS_JOINTS_DEG),
    }
    cfg["active_workspace"] = "scan_safe_zone"
    yaml_path.write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False), encoding="utf-8")


def _try_float(tok: str) -> Optional[float]:
    try:
        return float(tok)
    except Exception:
        return None


def parse_move_command(
    args_tokens: List[str],
    cur_xyz_m: np.ndarray,
    safe_move_z_m: float,
    work_bounds: Optional[Dict[str, float]] = None,
) -> Tuple[bool, str, Optional[np.ndarray], str]:
    """
    解析移动指令（单位 cm）：
      - move space       : 回到固定安全区 (work_bounds) 正中心 + 安全高度 (默认 12 cm)
      - move park        : 触发安全停泊指令（返回 mode_tag="PARK"，由主循环调用 bot.safe_park()）
      - move scan / home : 回到高空扫描观察位（返回 mode_tag="SCAN"）
      - move o/O x y z   : 相对当前 grasp_center 偏移量（不动轴填 -，支持单轴简写如 move o z -2）
      - move a/A x y [z] : base_link / zone 世界系绝对坐标（缺 z 自动走安全高度，支持 move a z 10）
    返回: (ok, mode_tag, target_xyz_m, desc_msg)
    """
    if not args_tokens:
        return False, "", None, "用法: move space | move park | move o x y z (相对cm) | move a x y [z] (绝对cm)"

    head = args_tokens[0].strip().lower()

    if head in ("space", "safe", "center", "zone", "安全区"):
        wb = work_bounds or {"x_min": 0.14, "x_max": 0.44, "y_min": -0.20, "y_max": 0.20}
        cx = 0.5 * (float(wb["x_min"]) + float(wb["x_max"]))
        cy = 0.5 * (float(wb["y_min"]) + float(wb["y_max"]))
        cz = float(safe_move_z_m)
        if len(args_tokens) >= 2 and _try_float(args_tokens[1]) is not None:
            cz = float(args_tokens[1]) / 100.0
        return True, "SPACE", np.array([cx, cy, cz], dtype=np.float64), "安全区正中心"

    if head in ("park", "停泊"):
        return True, "PARK", None, "安全停泊位"

    if head in ("scan", "home", "观察位"):
        return True, "SCAN", None, "高空观察位"

    if head in ("o", "offset", "rel"):
        mode = "offset"
        rest = args_tokens[1:]
    elif head in ("a", "abs", "absolute"):
        mode = "absolute"
        rest = args_tokens[1:]
    else:
        mode = "absolute"
        rest = args_tokens

    if not rest:
        return False, mode, None, "缺少坐标参数（例: move space | move o - - -2 | move a 25 -5 10）"

    cx, cy, cz = float(cur_xyz_m[0]), float(cur_xyz_m[1]), float(cur_xyz_m[2])
    tx, ty, tz = cx, cy, cz

    if len(rest) == 2 and rest[0].lower() in ("x", "y", "z") and _try_float(rest[1]) is not None:
        axis = rest[0].lower()
        val_m = float(rest[1]) / 100.0
        if mode == "offset":
            if axis == "x":
                tx += val_m
            elif axis == "y":
                ty += val_m
            else:
                tz += val_m
            return True, "O", np.array([tx, ty, tz], dtype=np.float64), f"相对偏移 {axis.upper()}{float(rest[1]):+.1f}cm"
        if axis == "x":
            tx = val_m
        elif axis == "y":
            ty = val_m
        else:
            tz = val_m
        return True, "A", np.array([tx, ty, tz], dtype=np.float64), f"绝对单轴 {axis.upper()}={float(rest[1]):.1f}cm"

    if mode == "offset":
        if len(rest) != 3:
            return False, "O", None, "相对偏移需传 3 个槽位（不动轴填 -），例如: move o - - -2 或 move o 2 -1 -"
        vx, vy, vz = _try_float(rest[0]), _try_float(rest[1]), _try_float(rest[2])
        if vx is None and vy is None and vz is None:
            return False, "O", None, "至少需要一个数字偏移量（例: move o - - -2）"
        moved = []
        if vx is not None:
            tx += vx / 100.0
            moved.append(f"dX={vx:+.1f}cm")
        if vy is not None:
            ty += vy / 100.0
            moved.append(f"dY={vy:+.1f}cm")
        if vz is not None:
            tz += vz / 100.0
            moved.append(f"dZ={vz:+.1f}cm")
        return True, "O", np.array([tx, ty, tz], dtype=np.float64), "相对偏移 " + " ".join(moved)

    if len(rest) == 2:
        vx, vy, vz = _try_float(rest[0]), _try_float(rest[1]), None
    elif len(rest) == 3:
        vx, vy, vz = _try_float(rest[0]), _try_float(rest[1]), _try_float(rest[2])
    else:
        return False, "A", None, "绝对移动用法: move a x y [z]（例: move a 25 -5 或 move a - - 8）"

    if vx is None and vy is None and vz is None:
        return False, "A", None, "至少需要一个数字坐标（例: move a 25 -5 或 move a - - 8）"

    used_default_z = False
    if vx is not None:
        tx = vx / 100.0
    if vy is not None:
        ty = vy / 100.0
    if vz is not None:
        tz = vz / 100.0
    elif vx is not None or vy is not None:
        tz = float(safe_move_z_m)
        used_default_z = True

    note = "绝对坐标(Z默认安全高)" if used_default_z else "绝对坐标"
    return True, "A", np.array([tx, ty, tz], dtype=np.float64), note


def build_robot_profile_dict(
    profile_name: str,
    cam_cfg: Dict[str, Any],
    port_override: Optional[str] = None,
    dry_run: bool = False,
    tactile_enabled: bool = True,
) -> Dict[str, Any]:
    """加载 Layer-1 robot_core YAML 档案，并注入本项目的 HD 720p 分辨率与串口配置。"""
    p = Path(profile_name)
    if not p.exists():
        p = ROBOT_PROFILES_DIR / profile_name
    if not p.exists():
        raise FileNotFoundError(f"找不到 robot_core 档案: {profile_name}")
    cfg = yaml.safe_load(p.read_text(encoding="utf-8")) or {}

    if dry_run:
        # DRY-RUN 模式绝不使能真机电机：去掉 arm/gripper 适配器，仅通过 robot_core 连接相机与压触！
        cfg.pop("arm", None)
        cfg.pop("gripper", None)
    elif port_override and isinstance(cfg.get("arm"), dict):
        if str(cfg["arm"].get("adapter", "")).lower() == "alicia_m":
            cfg["arm"].setdefault("params", {})["port"] = str(port_override)

    if not tactile_enabled:
        cfg.pop("tactile", None)

    cams = cfg.get("cameras")
    if isinstance(cams, dict):
        for _cname, cspec in cams.items():
            if isinstance(cspec, dict) and str(cspec.get("adapter", "")).lower() == "realsense_d405":
                cparams = cspec.setdefault("params", {})
                cparams["width"] = int(cam_cfg.get("width", 640))
                cparams["height"] = int(cam_cfg.get("height", 480))
                cparams["fps"] = int(cam_cfg.get("fps", 30))
    return cfg


def calibrated_camera(profile: Dict[str, Any], camera_cfg: Dict[str, Any],
                      ctx: Dict[str, Any], *, mock: bool) -> str:
    """Select the calibrated logical camera, never the first entry in a mapping."""
    cameras = profile.get("cameras") or {}
    name = "wrist" if mock else camera_cfg.get("name", "wrist_d405")
    if not isinstance(name, str) or not name or name not in cameras:
        raise ValueError(f"缺少指定腕部相机 {name!r}")
    if ctx.get("calibrated") is not True or ctx.get("mount_link") != "link6":
        raise ValueError("需要有效的 link6 腕部手眼标定")
    if not mock:
        binding = ctx.get("camera_name")
        # The original lab YAML predates logical camera IDs. Only accept its original profile.
        if binding is None and ctx.get("camera_model") == "Intel RealSense D405":
            if cameras[name].get("adapter") == "realsense_d405":
                binding = "wrist_d405"
        if binding != name:
            raise ValueError(f"标定绑定 {binding!r} 与指定相机 {name!r} 不匹配")
    transform = np.asarray(ctx.get("T_link6_cam_cv"), dtype=float)
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6)):
        raise ValueError("无效手眼变换矩阵")
    rotation = transform[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4) or np.linalg.det(rotation) <= 0:
        raise ValueError("无效手眼旋转矩阵")
    return name


def interactive_prelaunch_selector(
    perception_mgr: PerceptionManager,
    default_model: str,
    default_predictor: str,
    extra_predictors: Optional[List[str]] = None,
) -> Tuple[str, str]:
    """启动前手动选择识别模型与抓取姿态预测器（回车直接沿用默认）。"""
    profiles = perception_mgr.list_profiles()
    print("\n================ 启动前插件配置（回车使用默认） ================", flush=True)
    print("  [可选视觉识别模型 (BasePerceptionModel)]", flush=True)
    for idx, prof in enumerate(profiles, 1):
        mark = " *默认" if prof.name == default_model else ""
        print(f"    {idx}. {prof.name:<22} [{prof.adapter}] {prof.description}{mark}", flush=True)
    print("    (也可直接输入 .onnx 绝对路径 或 外部 module:ClassName)", flush=True)
    raw_m = input(f"  请选择识别模型 [默认 {default_model}]: ").strip()
    chosen_model = default_model
    if raw_m:
        if raw_m.isdigit() and 1 <= int(raw_m) <= len(profiles):
            chosen_model = profiles[int(raw_m) - 1].name
        else:
            chosen_model = raw_m

    pred_list = list(GraspPredictorRegistry.list_predictors())
    for ep in (extra_predictors or []):
        if ep not in pred_list:
            pred_list.append(ep)
    print("\n  [可选抓取姿态预测器 (BaseGraspPredictor)]", flush=True)
    for idx, pname in enumerate(pred_list, 1):
        mark = " *默认" if pname == default_predictor else ""
        print(f"    {idx}. {pname}{mark}", flush=True)
    print("    (也可直接输入外部 module:ClassName 或 path/to/file.py:ClassName)", flush=True)
    raw_p = input(f"  请选择抓取预测器 [默认 {default_predictor}]: ").strip()
    chosen_pred = default_predictor
    if raw_p:
        if raw_p.isdigit() and 1 <= int(raw_p) <= len(pred_list):
            chosen_pred = pred_list[int(raw_p) - 1]
        else:
            chosen_pred = raw_p
    print("=================================================================\n", flush=True)
    return chosen_model, chosen_pred


# ==============================================================================
# 2. 高清 HD 720p 双栏可视化渲染 (PIL TrueType 超清右侧栏)
# ==============================================================================
def _render_tactile_patch(vals_60: np.ndarray, out_w: int = 190, out_h: int = 80, vmax_mn: float = 500.0) -> np.ndarray:
    arr = np.asarray(vals_60, dtype=np.float32).ravel()
    if arr.size < 60:
        arr = np.pad(arr, (0, 60 - arr.size))
    grid = arr[:60].reshape(6, 10)
    norm = np.clip(grid / max(50.0, vmax_mn), 0.0, 1.0)
    u8 = (norm * 255.0).astype(np.uint8)
    bgr = cv2.applyColorMap(u8, cv2.COLORMAP_INFERNO)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    img = cv2.resize(rgb, (out_w, out_h), interpolation=cv2.INTER_CUBIC)
    for r in range(1, 6):
        y = int(round(r * out_h / 6))
        cv2.line(img, (0, y), (out_w, y), (35, 42, 54), 1)
    for c in range(1, 10):
        x = int(round(c * out_w / 10))
        cv2.line(img, (x, 0), (x, out_h), (35, 42, 54), 1)
    cv2.rectangle(img, (0, 0), (out_w - 1, out_h - 1), (65, 80, 98), 1)
    return img


_UI_FONTS_CACHE: Optional[Dict[str, Any]] = None


def _get_ui_fonts() -> Dict[str, Any]:
    global _UI_FONTS_CACHE
    if _UI_FONTS_CACHE is not None:
        return _UI_FONTS_CACHE

    def _load(candidates: List[str], size: int):
        for fp in candidates:
            if Path(fp).exists():
                try:
                    return ImageFont.truetype(fp, size)
                except Exception:
                    pass
        return ImageFont.load_default()

    mono_bold = [r"C:\Windows\Fonts\consolab.ttf", r"C:\Windows\Fonts\segoeuib.ttf", r"C:\Windows\Fonts\msyhbd.ttc"]
    mono_reg = [r"C:\Windows\Fonts\consola.ttf", r"C:\Windows\Fonts\segoeui.ttf", r"C:\Windows\Fonts\msyh.ttc"]
    _UI_FONTS_CACHE = {
        "hdr": _load(mono_bold, 17),
        "body": _load(mono_reg, 15),
        "body_b": _load(mono_bold, 15),
        "small": _load(mono_reg, 13),
        "cmd": _load(mono_reg, 13),
    }
    return _UI_FONTS_CACHE


def extract_tactile_display_data(tf: TactileFrame, grip_st: GripperState) -> Dict[str, Any]:
    l_arr = np.maximum(0.0, np.asarray(tf.left_mn, dtype=np.float32).ravel())
    r_arr = np.maximum(0.0, np.asarray(tf.right_mn, dtype=np.float32).ravel())
    l_arr[l_arr < 15.0] = 0.0
    r_arr[r_arr < 15.0] = 0.0
    l_sum = float(np.sum(l_arr))
    r_sum = float(np.sum(r_arr))
    return {
        "online": bool(tf.connected),
        "left_60": l_arr,
        "right_60": r_arr,
        "left_sum": l_sum,
        "right_sum": r_sum,
        "total_sum": l_sum + r_sum,
        "left_peak": float(np.max(l_arr)) if l_arr.size else 0.0,
        "right_peak": float(np.max(r_arr)) if r_arr.size else 0.0,
        "fps": float(tf.fps),
        "force_state": str(grip_st.force_ctrl_state),
        "force_mn": float(grip_st.force_mn),
        "target_force_mn": float(grip_st.target_force_mn),
        "slip_events": int(grip_st.slip_events),
    }


def render_hd_v6_canvas(
    rgb: np.ndarray,
    ranked: List[Dict[str, Any]],
    zone_poly: Optional[np.ndarray],
    ui_state: Dict[str, Any],
    tactile_data: Dict[str, Any],
    infer_ms: float,
) -> np.ndarray:
    """渲染纯净高清摄像头画面 (4:3 960x720 RGB) + 顶部极简状态条（已移除冗余右侧栏）。"""
    target_h = 720
    if rgb.shape[0] != target_h:
        scale_f = target_h / float(rgb.shape[0])
        cam_vis = cv2.resize(rgb, (int(round(rgb.shape[1] * scale_f)), target_h), interpolation=cv2.INTER_LINEAR)
    else:
        cam_vis = rgb.copy()
        scale_f = 1.0
    ch, cw = cam_vis.shape[:2]

    if zone_poly is not None and len(zone_poly) == 4:
        zp = np.round(zone_poly.astype(np.float64) * scale_f).astype(np.int32)
        cv2.polylines(cam_vis, [zp.reshape((-1, 1, 2))], isClosed=True, color=(55, 220, 245), thickness=2, lineType=cv2.LINE_AA)
        lx = int(np.clip(np.min(zp[:, 0]) + 10, 10, cw - 180))
        ly = int(np.clip(np.min(zp[:, 1]) + 26, 56, ch - 14))
        cv2.putText(cam_vis, "SAFE ZONE (BASE)", (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (55, 220, 245), 2, cv2.LINE_AA)

    for it in ranked:
        det: Optional[DetectionResult] = it["det"]
        p: GraspPose6D = it["pose"]
        rank = it["rank"]
        if it["pick_feasible"]:
            color = (50, 235, 135)
        elif p.is_feasible:
            color = (255, 195, 55)
        else:
            color = (255, 85, 85)

        if det is not None and det.mask is not None:
            m_raw = det.mask
            mask_rs = cv2.resize(m_raw, (cw, ch), interpolation=cv2.INTER_NEAREST) > 0 if m_raw.shape[:2] != (ch, cw) else (m_raw > 0)
            cam_vis[mask_rs] = (cam_vis[mask_rs].astype(np.float32) * 0.65 + np.array(color, dtype=np.float32) * 0.35).astype(np.uint8)

        if det is not None and len(det.bbox_xyxy) == 4:
            x1, y1, x2, y2 = [int(round(v * scale_f)) for v in det.bbox_xyxy]
            cv2.rectangle(cam_vis, (x1, y1), (x2, y2), color, 2, cv2.LINE_AA)
            cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
            cv2.circle(cam_vis, (cx, cy), 13, (16, 20, 26), -1, cv2.LINE_AA)
            cv2.circle(cam_vis, (cx, cy), 13, color, 2, cv2.LINE_AA)
            cv2.putText(cam_vis, str(rank), (cx - 6, cy + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.58, color, 2, cv2.LINE_AA)

            short_lbl = f"{p.class_name}#{rank} w={p.width_mm:.0f}mm"
            (tw, th), _ = cv2.getTextSize(short_lbl, cv2.FONT_HERSHEY_SIMPLEX, 0.56, 2)
            ty = max(th + 10, y1 - 6)
            cv2.rectangle(cam_vis, (x1, ty - th - 8), (x1 + tw + 12, ty + 4), (16, 20, 26), -1)
            cv2.putText(cam_vis, short_lbl, (x1 + 6, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.56, color, 2, cv2.LINE_AA)

    # 顶部极简状态条（状态 + ONNX 耗时 + 压触合力）
    cv2.rectangle(cam_vis, (0, 0), (cw, 36), (15, 19, 25), -1)
    cv2.putText(cam_vis, ui_state["banner"][:48], (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (90, 245, 180), 2, cv2.LINE_AA)
    tac_txt = f"F:{tactile_data['total_sum']:.0f}mN" if tactile_data.get("online") else "F:OFF"
    right_txt = f"{rgb.shape[1]}x{rgb.shape[0]} | {infer_ms:.0f}ms | {tac_txt}"
    (rtw, _), _ = cv2.getTextSize(right_txt, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1)
    cv2.putText(cam_vis, right_txt, (max(12, cw - rtw - 14), 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (175, 198, 220), 1, cv2.LINE_AA)
    return cam_vis


# ==============================================================================
# 3. 异步视觉与抓取预测中心（解耦 robot_core 相机流 + 热插拔 Perception / Predictor）
# ==============================================================================
class VisionGraspHub:
    """从 `robot_core` 相机适配器拉取对齐 RGB-D 帧，并异步驱动可热切换的 Perception + Predictor。"""

    def __init__(
        self,
        cam_getter,
        perception: BasePerceptionModel,
        predictor: BaseGraspPredictor,
        calib_ctx: Dict[str, Any],
        geom_cfg: Dict[str, Any],
        get_link6_T_fn,
        camera_requirement: Optional[CameraRequirement] = None,
    ) -> None:
        self._camera_requirement = camera_requirement
        self._cam_getter = cam_getter
        self._perception: BasePerceptionModel = perception
        self._predictor: BaseGraspPredictor = predictor
        self.calib_ctx = dict(calib_ctx)
        self.geom_cfg = dict(geom_cfg)
        self.max_pick_width_mm = float(geom_cfg.get("max_grasp_width_mm", 68.0))
        self.get_link6_T_fn = get_link6_T_fn

        self._stop = threading.Event()
        self._infer_paused = threading.Event()
        self._lock = threading.Lock()
        self._plugin_lock = threading.Lock()
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth_m: Optional[np.ndarray] = None
        self._latest_intr: Optional[Dict[str, Any]] = None
        self._latest_ranked: List[Dict[str, Any]] = []
        self._latest_infer_ms: float = 0.0
        self._frame_seq: int = 0
        self._infer_seq: int = 0
        self._last_cam_ts: float = -1.0
        self._infer_ts: float = -1.0
        self._infer_done_ts: float = -1.0
        self._thread: Optional[threading.Thread] = None

    @property
    def perception(self) -> BasePerceptionModel:
        with self._plugin_lock:
            return self._perception

    @property
    def predictor(self) -> BaseGraspPredictor:
        with self._plugin_lock:
            return self._predictor

    def swap_perception(self, new_model: BasePerceptionModel) -> None:
        with self._plugin_lock:
            old = self._perception
            self._perception = new_model
        try:
            old.close()
        except Exception:
            pass

    def swap_predictor(self, new_pred: BaseGraspPredictor) -> None:
        with self._plugin_lock:
            old = self._predictor
            self._predictor = new_pred
        try:
            old.close()
        except Exception:
            pass

    def update_work_bounds(self, new_bounds: Dict[str, float]) -> None:
        with self._lock:
            self.calib_ctx["work_bounds"] = dict(new_bounds)

    def get_latest_depth_and_intr(self) -> Tuple[Optional[np.ndarray], Optional[Dict[str, Any]]]:
        with self._lock:
            if not 0 <= time.perf_counter() - self._last_cam_ts <= FRAME_MAX_AGE_S:
                return None, None
            d = self._latest_depth_m.copy() if self._latest_depth_m is not None else None
            intr = dict(self._latest_intr) if self._latest_intr is not None else None
            return d, intr

    def start(self) -> None:
        self._thread = threading.Thread(target=self._loop, daemon=True, name="vision_grasp_hub")
        self._thread.start()

    @property
    def is_gpu_accelerated(self) -> bool:
        """当前识别模型是否运行在 GPU 后端（DirectML / CUDA）；GPU 模式下运动期间保持实时识别不暂停。"""
        with self._plugin_lock:
            provs = getattr(self._perception, "active_providers", ()) or ()
        return any(p in ("DmlExecutionProvider", "CUDAExecutionProvider") for p in provs)

    def set_infer_paused(self, paused: bool) -> None:
        """纯 CPU ONNX 推理时可在机械臂 100 Hz MIT 运动期间暂停，避免抢占 GIL/CPU 导致运动卡顿。"""
        if paused:
            self._infer_paused.set()
        else:
            self._infer_paused.clear()

    def stop(self, timeout_s: float = 2.0) -> bool:
        self._stop.set()
        thr = self._thread
        if thr is not None:
            if thr is not threading.current_thread():
                thr.join(timeout=max(0.0, float(timeout_s)))
            alive = thr.is_alive()
            if isinstance(alive, bool) and alive:
                return False
            self._thread = None
        return True

    def _poll_live_camera(self) -> bool:
        """从底层相机拉取最新帧用于低延迟预览（与重型推理线程解耦，避免预览被推理卡成 1 FPS）。"""
        if self._cam_getter is None:
            return False
        try:
            cf: CameraFrame = self._cam_getter()
            if self._camera_requirement and not validate_camera_frame(cf, self._camera_requirement)[0]:
                return False
        except Exception:
            return False
        if not cf.connected or cf.rgb is None or cf.depth_m is None:
            return False
        ts = float(cf.timestamp)
        with self._lock:
            if ts == self._last_cam_ts and ts > 0:
                return True
            self._last_cam_ts = ts
            self._latest_rgb = cf.rgb.copy()
            self._latest_depth_m = cf.depth_m.copy()
            self._latest_intr = cf.intrinsics.to_dict()
            self._frame_seq += 1
        return True

    def _loop(self) -> None:
        last_infer_cam_ts = -1.0
        while not self._stop.is_set():
            if self._infer_paused.is_set():
                time.sleep(0.03)
                continue
            if not self._poll_live_camera():
                time.sleep(0.025)
                continue
            with self._lock:
                if self._latest_rgb is None or self._latest_depth_m is None or self._latest_intr is None:
                    continue
                cam_ts = self._last_cam_ts
                if cam_ts == last_infer_cam_ts and cam_ts > 0:
                    rgb = None
                else:
                    rgb = self._latest_rgb.copy()
                    depth_m = self._latest_depth_m.copy()
                    intr = dict(self._latest_intr)
                    ctx_snap = dict(self.calib_ctx)
            if rgb is None:
                time.sleep(0.015)
                continue
            last_infer_cam_ts = cam_ts

            try:
                t0 = time.perf_counter()
                T_l6 = self.get_link6_T_fn()
                with self._plugin_lock:
                    perc = self._perception
                    pred = self._predictor

                dets = perc.predict(rgb, depth_m=depth_m, intrinsics=intr) if pred.requires_detections else []
                obs = GraspObservation(
                    rgb=rgb,
                    depth_m=depth_m,
                    intrinsics=intr,
                    T_base_link6=T_l6,
                    calib_ctx=ctx_snap,
                    geom_cfg=self.geom_cfg,
                    detections=dets,
                )
                poses = pred.predict(obs)
                ranked = rank_grasps_near_to_far(dets, poses, max_pick_width_mm=self.max_pick_width_mm)
                done_ts = time.perf_counter()
                dt_ms = (done_ts - t0) * 1000.0
                with self._lock:
                    self._latest_ranked = ranked
                    self._latest_infer_ms = dt_ms
                    self._infer_seq += 1
                    self._infer_ts = cam_ts
                    self._infer_done_ts = done_ts
            except Exception as exc:
                print(f"\n  [视觉/预测推理告警] {exc}", flush=True)
                time.sleep(0.2)

    def get_render_frame(self, ui_state: Dict[str, Any], tactile_data: Dict[str, Any]) -> Optional[np.ndarray]:
        self._poll_live_camera()
        with self._lock:
            if self._latest_rgb is None or self._latest_intr is None:
                return None
            rgb = self._latest_rgb.copy()
            intr = dict(self._latest_intr)
            ranked = list(self._latest_ranked)
            ms = self._latest_infer_ms
            bounds = dict(self.calib_ctx["work_bounds"])

        T_l6 = self.get_link6_T_fn()
        zone_poly = project_base_zone_to_image(
            bounds, self.calib_ctx["z_table_m"], T_l6, self.calib_ctx["T_link6_cam_cv"], intr
        )
        return render_hd_v6_canvas(rgb, ranked, zone_poly, ui_state, tactile_data, ms)

    def wait_fresh_ranked(self, timeout_s: float = 2.0) -> List[Dict[str, Any]]:
        with self._lock:
            base_infer_seq = self._infer_seq
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            now = time.perf_counter()
            with self._lock:
                # 推理入队前已校验相机帧 <= FRAME_MAX_AGE_S；这里按推理完成新鲜度 + 有界总延迟窗口判定，
                # 避免 CPU ONNX 推理 (>500ms) 把刚算完的新结果误判为过期导致永远报“未找到”
                max_total_age = min(2.5, max(FRAME_MAX_AGE_S, self._latest_infer_ms / 1000.0 + FRAME_MAX_AGE_S))
                if (
                    self._infer_seq > base_infer_seq
                    and 0 <= now - self._infer_done_ts <= FRAME_MAX_AGE_S
                    and 0 <= now - self._infer_ts <= max_total_age
                ):
                    return list(self._latest_ranked)
            time.sleep(0.03)
        return []  # A timeout must not bring back a previous target.


# ==============================================================================
# 4. 控制台帮助菜单 & 主流程
# ==============================================================================
def print_concise_menu(state: Dict[str, Any], mode_tag: str, classes: List[str]) -> None:
    wb = state["work_bounds"]
    cls_hint = ", ".join(classes) if classes else "(任意开放类别)"
    print(
        f"\n================ 模块化视觉 & 6-DoF 抓取控制台 V6 [{mode_tag}] ================\n"
        f"  [当前插件]  识别={state['perception_name']} (类别: {cls_hint})\n"
        f"              预测={state['predictor_name']} | 底层={state['robot_id']}\n"
        f"  [插件切换]  model list / model use <名|路径> / model conf <0.1~0.9>\n"
        f"              predictor list / predictor use <名|module:Class>\n"
        f"  [物体操作]  <类名> 1 (悬停) | pick <类名> 1 (调用底层 robot_core.adaptive_grasp 抓放)\n"
        f"  [移动控制]  move space (回安全区正中心) | move park (停泊) | scan (高空观察位)\n"
        f"              move o x y z (相对偏移cm, 不动填-) | move a x y [z] (绝对坐标cm, 缺z走安全高)\n"
        f"  [速度/安全] sa <5~50> (臂速) | sg <5~300> (慢速合爪, 当前={state['gripper_speed']:.0f}) | h <1~20> | zone scan (X:{wb['x_min']*100:.0f}~{wb['x_max']*100:.0f}cm)\n"
        f"  [单步/压触] touch / close [开度] (慢速手动合爪) / auto_close (L1压触抓) / lift / open / tare / list\n"
        f"  [安全/恢复] back [park] (人工核查后张爪退回安全位并解除运动锁) | stop (Esc) | q\n"
        "================================================================================\n",
        flush=True,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="控制台 V6：robot_core 统一底座 + 可插拔视觉识别 + 可插拔 6-DoF 抓取预测")
    parser.add_argument("--dry-run", action="store_true", help="离线预演模式（仅允许与 --mock 联用；非 --mock 将直接 L1 BLOCKED 阻断，零设备 I/O）")
    parser.add_argument("--mock", action="store_true", help="零硬件虚拟整机联调模式 (mock_robot_dev.yaml)")
    parser.add_argument("--profile", type=str, default="", help="覆盖底层 robot_core 整机 YAML 档案")
    parser.add_argument("--port", type=str, default="", help="覆盖机械臂串口号（默认读配置 COM9）")
    parser.add_argument("--model", type=str, default="", help="指定初始视觉识别模型名 / .onnx 路径 / module:Class")
    parser.add_argument("--predictor", type=str, default="", help="指定初始抓取姿态预测器名 / module:Class")
    parser.add_argument("--select", action="store_true", help="启动前弹出交互式编号菜单手动选择模型与预测器")
    parser.add_argument("--hover-height-cm", type=float, default=5.0, help="默认悬停高度（1~20 cm）")
    parser.add_argument("--speed-arm", type=float, default=20.0, help="初始机械臂速度（5~50）")
    parser.add_argument("--speed-gripper", type=float, default=0.0, help="初始手动夹爪速度（5~300，0 表示用配置文件默认值 40）")
    parser.add_argument("--conf", type=float, default=0.0, help="覆盖识别置信度阈值（0 表示使用模型档案默认值）")
    args = parser.parse_args()
    if args.dry_run and not args.mock:
        print(
            "[L1 BLOCKED] 非 --mock 的 --dry-run 已阻断："
            "真机链路不支持只读预演，请改用 --mock --dry-run 进行离线预演。\n"
            "L1 BLOCKED | DEVICE_IO=NONE | CONNECT=BLOCKED",
            flush=True,
        )
        return 2

    deploy_cfg = yaml.safe_load(DEPLOY_CFG_PATH.read_text(encoding="utf-8")) or {}
    calib_ctx = load_calibration_context()
    geom_cfg = deploy_cfg["grasp_geometry"]
    robot_cfg = deploy_cfg["robot"]
    cam_cfg = deploy_cfg.get("camera", {"width": 640, "height": 480, "fps": 30})
    tac_cfg = deploy_cfg.get("tactile_grasp", {})
    plug_cfg = deploy_cfg.get("plugins", {})

    # 1. 初始化识别模型管理器 & 可选启动前交互选择
    profiles_yaml = Path(plug_cfg.get("perception_profiles_yaml", DEPLOY_DIR / "configs" / "perception_profiles.yaml"))
    perception_mgr = PerceptionManager(profiles_yaml=profiles_yaml)
    default_model_name = args.model or str(plug_cfg.get("default_perception", "grasp_v1_yolo11s"))
    default_pred_name = args.predictor or str(plug_cfg.get("default_predictor", "mask_depth_topdown"))
    extra_predictors = list(plug_cfg.get("extra_predictors") or [])

    if args.select:
        default_model_name, default_pred_name = interactive_prelaunch_selector(
            perception_mgr, default_model_name, default_pred_name, extra_predictors
        )

    conf_override = float(args.conf) if args.conf > 0.0 else None
    perception_model = perception_mgr.build(default_model_name, conf_threshold=conf_override)
    grasp_predictor = GraspPredictorRegistry.create(default_pred_name)
    print(f"[视觉识别插件] 已加载: {perception_model.name} | 类别={perception_model.class_names}", flush=True)
    print(f"[抓取预测插件] 已加载: {grasp_predictor.name} (requires_detections={grasp_predictor.requires_detections})", flush=True)

    # 2. 加载运动学模型与安全护栏（用于通用 6-DoF IK 与碰撞预检）
    import robocore as rc
    from robocore.kinematics import forward_kinematics
    from robocore.modeling import RobotModel
    from robocore.utils.backend import to_numpy
    from robot_core.alicia_workspace import load_safety
    from robot_core.alicia_workspace import build_workbench_model
    from synriard import get_model_path

    try:
        rc.set_backend("cpp")
    except Exception:
        pass

    safety = load_safety()
    urdf_path = get_model_path("Alicia_M", version="v1_2", variant="follower", model_format="urdf")
    rm_tool0 = RobotModel(str(urdf_path), base_link="base_link", end_link="tool0")
    fk_m, fk_d = build_workbench_model()

    # 3. 装配并连接 Layer-1 robot_core.RobotPlatform
    profile_name = "mock_robot_dev.yaml" if args.mock else (args.profile or str(robot_cfg.get("profile", "alicia_m_d405_synria.yaml")))
    port_use = args.port or str(robot_cfg.get("port", "COM9"))
    profile_dict = build_robot_profile_dict(
        profile_name=profile_name,
        cam_cfg=cam_cfg,
        port_override=port_use,
        dry_run=args.dry_run,
        tactile_enabled=bool(tac_cfg.get("enabled", True)),
    )
    primary_cam_name = calibrated_camera(profile_dict, cam_cfg, calib_ctx, mock=args.mock)
    bot = RobotPlatform.from_profile(profile_dict)
    tactile_enabled = bool(tac_cfg.get("enabled", True))
    preview = vision_requirements(primary_cam_name, dry_run=args.dry_run, tactile_enabled=tactile_enabled)
    grasp = vision_requirements(primary_cam_name, dry_run=args.dry_run, tactile_enabled=tactile_enabled, force=True)
    connected = bot.connect_with_requirements(preview)
    for k, v in connected.to_message_report().items():
        print(f"  [robot_core/{k}] {v}", flush=True)
    if not connected.ok:
        print("[错误] 底层 RobotPlatform 连接失败，安全退出。", flush=True)
        if connected.cleanup_errors:
            print("连接回收异常", connected.cleanup_errors, flush=True)
        return 1

    needs_tactile = False
    inhibit_exit_motion = threading.Event()
    interrupted = threading.Event()

    def _check_active() -> None:
        if state["quit"] or interrupted.is_set():
            raise TaskUnavailable("已停止，请检查设备后重新启动")

    def require_ready(step: Optional[str] = None) -> None:
        if step:
            progress.step = step
        _check_active()
        required = grasp if needs_tactile and not args.dry_run else preview
        report = bot.check_readiness(required)
        _check_active()
        if not report.ok:
            # A missing optional feature must not disable independent preview commands.
            inhibit_exit_motion.set()
            if report.failed_required != ("tactile",) or state.get("pick_started"):
                interrupted.set()
            raise TaskUnavailable(str(report.reasons))

    # 离线/Mock 预演默认观察关节角（不触碰任何真机串口或 SDK）
    dry_q_deg = list(OBS_JOINTS_DEG)

    z_table_m = float(calib_ctx["z_table_m"])
    z_floor_m = max(z_table_m + 0.015, float(geom_cfg.get("min_grasp_center_z_m", 0.015)))
    max_pick_width_mm = float(geom_cfg.get("max_grasp_width_mm", 68.0))
    default_close_val = float(geom_cfg.get("gripper_close_val", 180.0))
    default_open_val = float(geom_cfg.get("gripper_open_val", 950.0))
    safe_move_z_m = max(z_table_m + float(geom_cfg.get("safe_move_default_z_m", 0.12)), z_floor_m + 0.08)
    l6_to_t0 = float(geom_cfg.get("link6_to_tool0_z_m", 0.150))
    l6_to_gc = float(geom_cfg.get("link6_to_grasp_center_z_m", calib_ctx["grasp_center_z_m"]))

    init_gspd = float(args.speed_gripper) if args.speed_gripper > 0 else float(robot_cfg.get("manual_gripper_speed", 40.0))
    mode_tag = (
        "MOCK 零硬件离线预演 (DRY-RUN)"
        if (args.mock and args.dry_run)
        else ("MOCK 零硬件联调" if args.mock else "LIVE V6 robot_core")
    )

    state: Dict[str, Any] = {
        "robot_id": bot.robot_id,
        "perception_name": perception_model.name,
        "predictor_name": grasp_predictor.name,
        "arm_speed": float(np.clip(args.speed_arm, 5.0, safety.real_max_speed)),
        "speed_band": "16-20",
        "gripper_speed": float(np.clip(init_gspd, 5.0, 300.0)),
        "hover_cm": float(np.clip(args.hover_height_cm, 1.0, 20.0)),
        "max_width_mm": max_pick_width_mm,
        "refine": True,
        "banner": f"{mode_tag} READY",
        "gripper": default_open_val,
        "last_pose": None,
        "work_bounds": dict(calib_ctx["work_bounds"]),
        "place_xyz": list(robot_cfg.get("place_xyz_m", [0.22, 0.18, 0.06])),
        "place_lift_z": float(robot_cfg.get("place_lift_z_m", 0.16)),
        "quit": False,
    }

    def apply_arm_speed(val: float, silent: bool = False) -> None:
        safe_spd = float(np.clip(val, 5.0, safety.real_max_speed))
        if bot.arm is not None and bot.arm.is_connected:
            spd, band = bot.set_speed(safe_spd)
            state["arm_speed"] = spd
            state["speed_band"] = band
            if not silent:
                print(f"  ✓ speed arm={spd:.0f} -> 底层 MIT 档位 [{band}]", flush=True)
        else:
            bkey, _, _, _, _, _ = safety.lookup_mit_gains_for_speed(safe_spd)
            state["arm_speed"] = safe_spd
            state["speed_band"] = bkey
            if not silent:
                print(f"  ✓ [DRY-RUN] speed arm={safe_spd:.0f} -> [{bkey}]", flush=True)

    def apply_gripper_speed(val: float, silent: bool = False) -> None:
        gspd = bot.set_gripper_speed(val) if bot.gripper is not None else float(np.clip(val, 5.0, 300.0))
        state["gripper_speed"] = gspd
        if not silent:
            print(f"  ✓ speed gripper={gspd:.0f} (范围 5~300，数值越小手动合爪越慢越轻柔)", flush=True)

    apply_arm_speed(state["arm_speed"], silent=True)
    apply_gripper_speed(state["gripper_speed"], silent=True)

    def get_current_q_deg() -> List[float]:
        if bot.arm is not None and bot.arm.is_connected:
            return list(bot.arm.get_state().joint_positions_deg[:6])
        return list(dry_q_deg)

    def get_current_link6_T() -> np.ndarray:
        q_rad = np.deg2rad(get_current_q_deg())
        return tool0_to_link6(to_numpy(forward_kinematics(rm_tool0, q_rad, return_end=True)), link6_to_tool0_z_m=l6_to_t0)

    def get_current_grasp_xyz_and_yaw() -> Tuple[np.ndarray, float]:
        T_l6 = get_current_link6_T()
        gc_xyz = T_l6[:3, 3] + T_l6[:3, 2] * l6_to_gc
        yaw = float(np.arctan2(T_l6[1, 0], T_l6[0, 0]))
        return gc_xyz, yaw

    def _exec_move_sync(
        q_target_deg: List[float],
        speed_scale: float = 1.0,
        gripper: Optional[float] = None,
        *,
        step: str = "move_joints",
        epoch: Optional[int] = None,
    ) -> StepOutcome:
        progress.step = step
        if state["quit"] or interrupted.is_set() or (epoch is not None and cmd_epoch[0] != epoch):
            return StepOutcome(ok=False, step=step, reason="动作执行前已中断或退出", action_status="cancelled", error_code="cancelled")
        require_ready()
        eff_speed = float(np.clip(state["arm_speed"] * speed_scale, 5.0, safety.real_max_speed))
        if args.dry_run or bot.arm is None:
            dry_q_deg[:] = list(q_target_deg)
            if gripper is not None:
                state["gripper"] = float(gripper)
            return StepOutcome(ok=True, step=step, reason="dry_run", action_status="succeeded", error_code="none")
        _check_active()
        pause_fn = getattr(hub, "set_infer_paused", None)
        should_pause_cpu_infer = callable(pause_fn) and not bool(getattr(hub, "is_gpu_accelerated", False))
        if should_pause_cpu_infer:
            pause_fn(True)
        try:
            if "move_joints" in getattr(bot, "__dict__", {}):
                ok = bool(bot.move_joints(q_target_deg, gripper=gripper, speed=eff_speed, wait=True, timeout_s=18.0))
                out = evaluate_action_result(step, None, fallback_ok=ok)
            else:
                res = bot.move_joints_result(q_target_deg, gripper=gripper, speed=eff_speed, wait=True, timeout_s=18.0)
                out = evaluate_action_result(step, res)
        finally:
            if should_pause_cpu_infer:
                pause_fn(False)
        if state["quit"] or interrupted.is_set() or (epoch is not None and cmd_epoch[0] != epoch):
            return StepOutcome(
                ok=False,
                step=step,
                reason="动作执行期间收到急停或退出中断",
                action_id=out.action_id,
                action_status="cancelled",
                error_code="cancelled",
                result=out.result,
            )
        if out.ok and gripper is not None:
            if bot.gripper is not None:
                try:
                    gs_live = bot.gripper.get_state()
                    if gs_live.connected:
                        state["gripper"] = float(gs_live.position)
                except Exception:
                    pass
            else:
                state["gripper"] = float(gripper)
        _check_active()
        return out

    def _exec_gripper_manual(
        gripper_val: float,
        *,
        step: str = "manual_close",
        epoch: Optional[int] = None,
    ) -> StepOutcome:
        progress.step = step
        if state["quit"] or interrupted.is_set() or (epoch is not None and cmd_epoch[0] != epoch):
            return StepOutcome(ok=False, step=step, reason="夹爪动作前已中断或退出", action_status="cancelled", error_code="cancelled")
        require_ready()
        g_val = float(np.clip(gripper_val, 0.0, 1000.0))
        if args.dry_run or bot.gripper is None:
            state["gripper"] = g_val
            return StepOutcome(ok=True, step=step, reason="dry_run", action_status="succeeded", error_code="none")
        bot.set_gripper_speed(state["gripper_speed"])
        _check_active()
        if "set_gripper_position" in getattr(bot, "__dict__", {}):
            ok = bool(bot.set_gripper_position(g_val, speed=state["arm_speed"], wait=True))
            out = evaluate_action_result(step, None, fallback_ok=ok)
        else:
            res = bot.set_gripper_position_result(g_val, speed=state["arm_speed"], wait=True)
            out = evaluate_action_result(step, res)
        if state["quit"] or interrupted.is_set() or (epoch is not None and cmd_epoch[0] != epoch):
            return StepOutcome(
                ok=False,
                step=step,
                reason="夹爪动作期间收到急停或退出中断",
                action_id=out.action_id,
                action_status="cancelled",
                error_code="cancelled",
                result=out.result,
            )
        if out.ok:
            try:
                gs_live = bot.gripper.get_state()
                if gs_live.connected:
                    state["gripper"] = float(gs_live.position)
            except Exception:
                pass
        _check_active()
        return out

    def _solve_6dof_pick_plan(
        candidates: List[GraspPose6D],
        q_cur_rad: np.ndarray,
    ) -> Tuple[bool, Optional[GraspPose6D], Optional[Dict[str, List[float]]], str]:
        """对单物体的 Top-K 6-DoF 候选逐一做 IK + SafetyGuard 预检，自动挑选首个全段可行的抓取方案。"""
        px, py, pz = state["place_xyz"]
        p_lift_z = float(state["place_lift_z"])
        last_err = "无可行的 6-DoF 抓取候选"

        for pose in candidates:
            if not pose.is_feasible:
                last_err = pose.reject_reason or "候选不可行"
                continue
            if pose.width_mm > max_pick_width_mm:
                last_err = f"物体宽度 {pose.width_mm:.1f}mm > 最大允许 {max_pick_width_mm:.0f}mm"
                continue

            safe_pose = pose.with_z_floor(z_floor_m)
            T_pre = safe_pose.to_pre_grasp_tool0_pose(link6_to_tool0_z_m=l6_to_t0, link6_to_grasp_center_z_m=l6_to_gc)
            T_grp = safe_pose.to_tool0_pose(link6_to_tool0_z_m=l6_to_t0, link6_to_grasp_center_z_m=l6_to_gc)
            z_lift = max(safe_pose.z_top_m + 0.14, safe_pose.z_grasp_m + 0.14, z_table_m + 0.16)
            T_lft = build_topdown_tool0_pose(safe_pose.x_m, safe_pose.y_m, z_lift, safe_pose.yaw_rad, l6_to_t0, l6_to_gc)
            T_pl_hi = build_topdown_tool0_pose(px, py, p_lift_z, 0.0, l6_to_t0, l6_to_gc)
            T_pl_lo = build_topdown_tool0_pose(px, py, max(pz, z_floor_m), 0.0, l6_to_t0, l6_to_gc)

            ok1, q_pre, m1 = solve_hover_ik(rm_tool0, T_pre, q_cur_rad, safety, fk_m, fk_d)
            if not ok1 or q_pre is None:
                last_err = f"pre-grasp: {m1}"
                continue
            ok2, q_grp, m2 = solve_hover_ik(rm_tool0, T_grp, np.deg2rad(q_pre), safety, fk_m, fk_d)
            if not ok2 or q_grp is None:
                last_err = f"grasp: {m2}"
                continue
            ok3, q_lft, m3 = solve_hover_ik(rm_tool0, T_lft, np.deg2rad(q_grp), safety, fk_m, fk_d)
            if not ok3 or q_lft is None:
                last_err = f"lift: {m3}"
                continue
            ok4, q_pl_hi, m4 = solve_hover_ik(rm_tool0, T_pl_hi, np.deg2rad(q_lft), safety, fk_m, fk_d)
            ok5, q_pl_lo, m5 = solve_hover_ik(rm_tool0, T_pl_lo, np.deg2rad(q_pl_hi) if ok4 and q_pl_hi else np.deg2rad(q_lft), safety, fk_m, fk_d)
            if not (ok4 and ok5 and q_pl_hi and q_pl_lo):
                last_err = f"place: {m4}/{m5}"
                continue

            return (
                True,
                safe_pose,
                {
                    "q_pre": q_pre,
                    "q_grp": q_grp,
                    "q_lft": q_lft,
                    "q_pl_hi": q_pl_hi,
                    "q_pl_lo": q_pl_lo,
                },
                "OK",
            )
        return False, None, None, last_err

    cmd_q: "queue.Queue[str]" = queue.Queue()
    cmd_epoch: List[int] = [0]
    progress = CommandProgress("startup", time.monotonic())
    exit_ctx = {"reason": ExitReason.NORMAL, "park_requested": False}
    stop_lock = RLock()
    estop_requested = False
    stop_commands = {"stop", "estop", "急停"}

    def _request_estop() -> None:
        # Never wait for the command worker or hold this lock during driver I/O.
        nonlocal estop_requested
        with stop_lock:
            if estop_requested:
                return
            estop_requested = True
            interrupted.set()
            inhibit_exit_motion.set()
            cmd_epoch[0] += 1
            exit_ctx.update(reason=ExitReason.ESTOP, park_requested=False)
            state["banner"] = "E-STOP REQUESTED"
        try:
            bot.estop()
            errors = bot.last_estop_errors
        except Exception as exc:
            errors = [str(exc)]
        if errors:
            print(f"  ✗ 急停调用异常，运动仍被禁用：{errors}", flush=True)
        else:
            print("  ! 已请求软件急停，未确认物理停止。", flush=True)

    def _request_quit() -> None:
        with stop_lock:
            if not estop_requested:
                exit_ctx.update(reason=ExitReason.USER_QUIT,
                                park_requested=not inhibit_exit_motion.is_set())
            state["quit"] = True

    def _is_aborted(my_epoch: int) -> bool:
        return bool(state["quit"] or interrupted.is_set() or cmd_epoch[0] != my_epoch)

    def _fail_task(
        task_name: str,
        started_at: float,
        outcome: StepOutcome,
        *,
        steps_completed: Optional[List[str]] = None,
        capture_feedback: bool = True,
    ) -> TaskExecutionRecord:
        inhibit_exit_motion.set()
        if outcome.blocks_motion:
            interrupted.set()
        rec = record_task_result(
            state,
            bot,
            task_name=task_name,
            started_at=started_at,
            succeeded=False,
            dry_run=bool(args.dry_run),
            steps_completed=steps_completed,
            failed_outcome=outcome,
            capture_feedback=capture_feedback,
        )
        with stop_lock:
            if not estop_requested:
                state["banner"] = f"FAILED {task_name}: {outcome.step}"
        aid = f" id={outcome.action_id}" if outcome.action_id else ""
        print(
            f"  ✗ [{task_name}] 步骤 {outcome.step} 失败 ({outcome.action_status or 'failed'}/{outcome.error_code or 'unknown'}{aid}): {outcome.reason}",
            flush=True,
        )
        return rec

    def _on_sig(s, _f):
        state["quit"] = True
        _request_estop()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    hub = VisionGraspHub(
        cam_getter=lambda: bot.cameras[primary_cam_name].get_frame(),
        camera_requirement=preview.cameras[0],
        perception=perception_model,
        predictor=grasp_predictor,
        calib_ctx=calib_ctx,
        geom_cfg=geom_cfg,
        get_link6_T_fn=get_current_link6_T,
    )
    hub.start()

    def _pick_by_rank(
        ranked: List[Dict[str, Any]],
        tgt: str,
        rank: int,
        near_xy: Optional[Tuple[float, float]] = None,
    ) -> Optional[Dict[str, Any]]:
        same_cls = [it for it in ranked if it["class_name"].lower() == tgt.lower()]
        if not same_cls:
            return None
        if near_xy is not None:
            nx, ny = near_xy
            close = [it for it in same_cls if np.hypot(it["pose"].x_m - nx, it["pose"].y_m - ny) <= 0.08]
            if close:
                close.sort(key=lambda it: np.hypot(it["pose"].x_m - nx, it["pose"].y_m - ny))
                return close[0]
            return None
        for it in same_cls:
            if it["rank"] == rank:
                return it
        return None

    def _locate_and_refine(tgt: str, rank: int, *, epoch: int) -> Tuple[Optional[Dict[str, Any]], Optional[StepOutcome]]:
        require_ready()
        cur_l6 = get_current_link6_T()
        if cur_l6[2, 3] < 0.23 and not args.dry_run:
            state["banner"] = f"LIFTING TO SCAN ({tgt}#{rank})..."
            out_lift = _exec_move_sync(
                OBS_JOINTS_DEG,
                speed_scale=1.0,
                gripper=default_open_val,
                step="locate_lift_scan",
                epoch=epoch,
            )
            if not out_lift.ok:
                return None, out_lift
            time.sleep(0.35)

        if _is_aborted(epoch):
            return None, StepOutcome(ok=False, step="locate_wait_frame", reason="定位前已中断", action_status="cancelled", error_code="cancelled")

        progress.step = "look1_detect"
        state["banner"] = f"LOOK-1: {tgt}#{rank}..."
        ranked1 = hub.wait_fresh_ranked(timeout_s=2.0)
        _check_active()
        it1 = _pick_by_rank(ranked1, tgt, rank)
        if it1 is None:
            avail = [f"{x['class_name']}#{x['rank']}" for x in ranked1]
            print(f"  ✗ 未找到 {tgt}#{rank}（当前可见: {avail}）", flush=True)
            state["banner"] = f"NOT FOUND: {tgt}#{rank}"
            return None, StepOutcome(ok=False, step="look1_detect", reason=f"未找到 {tgt}#{rank}", action_status="failed", error_code="execution_failed")

        p1: GraspPose6D = it1["pose"]
        if not p1.is_feasible:
            print(f"  ✗ {tgt}#{rank} 不在固定安全区内 ({p1.reject_reason})！可输入 `zone scan` 重新标定。", flush=True)
            state["banner"] = f"OUT OF ZONE: {tgt}#{rank}"
            return None, StepOutcome(ok=False, step="look1_zone_check", reason=f"不在安全区内: {p1.reject_reason}", action_status="rejected", error_code="safety_rejected")

        print(
            f"  [Look-1 {tgt}#{rank}] d={it1['dist_mm']/10:.1f}cm | XY=({p1.x_m*100:.1f},{p1.y_m*100:+.1f})cm "
            f"z_top={p1.z_top_m*100:.1f}cm w={p1.width_mm:.0f}mm yaw={np.rad2deg(p1.yaw_rad):.0f}° (候选={len(it1['candidates'])})",
            flush=True,
        )

        final_item = it1
        if state["refine"] and not args.dry_run:
            la_z = max(p1.z_top_m + 0.14, z_table_m + 0.15)
            ok_la, q_la, _ = solve_hover_ik(
                rm_tool0,
                build_topdown_tool0_pose(p1.x_m, p1.y_m, la_z, p1.yaw_rad, l6_to_t0, l6_to_gc),
                np.deg2rad(get_current_q_deg()),
                safety,
                fk_m,
                fk_d,
            )
            if ok_la and q_la is not None and not _is_aborted(epoch):
                state["banner"] = f"LOOK-2 REFINE ({tgt}#{rank})..."
                out_la = _exec_move_sync(
                    q_la,
                    speed_scale=1.0,
                    gripper=default_open_val,
                    step="look2_refine_move",
                    epoch=epoch,
                )
                if not out_la.ok:
                    return None, out_la
                time.sleep(0.35)
                if _is_aborted(epoch):
                    return None, StepOutcome(ok=False, step="look2_detect", reason="二次定位采样前已中断", action_status="cancelled", error_code="cancelled")
                progress.step = "look2_detect"
                ranked2 = hub.wait_fresh_ranked(timeout_s=1.8)
                _check_active()
                it2 = _pick_by_rank(ranked2, tgt, rank, near_xy=(p1.x_m, p1.y_m))
                if it2 is None:
                    return None, StepOutcome(ok=False, step="look2_detect", reason=f"二次定位未找到 {tgt}#{rank}", action_status="failed", error_code="execution_failed")
                if it2 is not None and it2["pose"].is_feasible:
                    p2: GraspPose6D = it2["pose"]
                    print(
                        f"  ✓ [Look-2 精修] ΔX={(p2.x_m-p1.x_m)*1000:+.1f}mm ΔY={(p2.y_m-p1.y_m)*1000:+.1f}mm ΔZ={(p2.z_top_m-p1.z_top_m)*1000:+.1f}mm",
                        flush=True,
                    )
                    final_item = it2
        return final_item, None

    def _stdin_loop() -> None:
        while not state["quit"]:
            try:
                line = input("指令 > ").strip()
            except (EOFError, Exception):
                state["quit"] = True
                break
            if state["quit"]:
                break
            if line.lower() in stop_commands:
                _request_estop()
            elif line:
                cmd_q.put(line)

    def _cmd_worker() -> None:
        while not state["quit"]:
            try:
                _consume_commands()
            except Exception as exc:
                unavailable = isinstance(exc, TaskUnavailable)
                cancelled = unavailable and (estop_requested or state["quit"])
                outcome = StepOutcome(
                    ok=False,
                    step=progress.step,
                    reason=f"{type(exc).__name__}: {exc}",
                    action_status="cancelled" if cancelled else ("rejected" if unavailable else "failed"),
                    error_code="cancelled" if cancelled else ("device_unavailable" if unavailable else "internal_error"),
                )
                _fail_task(progress.name, progress.started_at, outcome, steps_completed=progress.completed)

    def _consume_commands() -> None:
        nonlocal needs_tactile, progress
        while not state["quit"]:
            try:
                raw_cmd = cmd_q.get(timeout=0.1)
            except queue.Empty:
                continue
            if state["quit"]:
                break

            parts = raw_cmd.strip().split()
            if not parts:
                continue
            low = raw_cmd.strip().lower()
            cmd0 = parts[0].lower()
            t_cmd = time.monotonic()
            state["pick_started"] = False
            needs_tactile = cmd0 in ("auto_close", "ac", "自适应抓", "pick", "grasp", "抓", "抓取", "tare", "zero", "归零")

            if low in ("q", "quit", "exit"):
                _request_quit()
                break
            if low in stop_commands:
                _request_estop()
                continue
            # 只读查询指令不受运动锁止影响，随时可用
            if low in ("help", "?"):
                print_concise_menu(state, mode_tag, hub.perception.class_names)
                continue
            if low in ("list", "ls"):
                ranked = hub.wait_fresh_ranked(timeout_s=1.0)
                if not ranked:
                    print("  (当前视野未检测到目标)", flush=True)
                for it in ranked:
                    p = it["pose"]
                    st_tag = "OK" if it["pick_feasible"] else ("WIDE" if p.is_feasible else "OUT")
                    print(
                        f"  {it['class_name']}#{it['rank']} | d={it['dist_mm']/10:.1f}cm | "
                        f"XY=({p.x_m*100:.1f},{p.y_m*100:+.1f})cm | w={p.width_mm:.0f}mm | score={p.score:.2f} [{st_tag}]",
                        flush=True,
                    )
                continue

            # 人工核查后的安全复位解锁指令：back [park] / recover / 复位
            if cmd0 in ("back", "recover", "复位"):
                want_park = len(parts) >= 2 and parts[1].lower() in ("park", "停泊")
                task_bk = "back:park" if want_park else "back"
                with stop_lock:
                    estop_requested = False
                    interrupted.clear()
                    inhibit_exit_motion.clear()
                    cmd_epoch[0] += 1
                    my_epoch = cmd_epoch[0]
                progress = CommandProgress(task_bk, t_cmd)
                if args.dry_run:
                    state["banner"] = "DRY-RUN BACK SAFE POSE"
                    record_task_result(state, bot, task_name=task_bk, started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=[task_bk])
                    print("  ✓ [DRY-RUN] 已解除锁止并模拟退回安全位", flush=True)
                    continue
                state["banner"] = "RECOVERING -> OPEN & BACK SAFE..."
                if bot.gripper is not None:
                    try:
                        bot.gripper.stop_force_control()
                    except Exception:
                        pass
                    gst_bk = bot.release(g_open=default_open_val, wait=True)
                    if gst_bk is not None and gst_bk.connected:
                        state["gripper"] = float(gst_bk.position)
                if want_park:
                    require_ready("back_safe_park")
                    ok_bp = bool(bot.safe_park())
                    if not ok_bp or _is_aborted(my_epoch):
                        _fail_task(
                            task_bk,
                            t_cmd,
                            StepOutcome(ok=False, step="back_safe_park", reason="back park 停泊未成功或被中断", action_status="failed", error_code="execution_failed"),
                        )
                        continue
                    state["banner"] = "RECOVERED AT PARK"
                    record_task_result(state, bot, task_name=task_bk, started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=["release", "back_safe_park"])
                    print("  ✓ 已张爪并平滑退回安全停泊位，运动锁已解除！", flush=True)
                else:
                    out_bk = _exec_move_sync(
                        OBS_JOINTS_DEG,
                        speed_scale=0.75,
                        gripper=default_open_val,
                        step="back_safe_pose",
                        epoch=my_epoch,
                    )
                    if not out_bk.ok:
                        _fail_task(task_bk, t_cmd, out_bk)
                        continue
                    state["banner"] = "RECOVERED AT SCAN SAFE POSE"
                    record_task_result(state, bot, task_name=task_bk, started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=["release", "back_safe_pose"])
                    print("  ✓ 已张爪并平滑退回高空安全观察位，运动锁已解除！", flush=True)
                continue

            # Drain rejected business commands individually so quit/estop stay reachable.
            label = cmd0
            if cmd0 == "move" and len(parts) > 1:
                label = f"move:{parts[1].upper()}"
            elif cmd0 == "zone" and len(parts) > 1:
                label = f"zone:{parts[1].lower()}"
            if interrupted.is_set():
                print(
                    f"  ✗ [{label}] 运动已锁定，未执行 '{raw_cmd}'。"
                    "请人工核查现场后输入 `back`（张爪并平滑退回安全位解锁）或 `q` 退出。",
                    flush=True,
                )
                continue
            progress = CommandProgress(label, t_cmd)
            my_epoch = cmd_epoch[0]

            # === 插件管理：识别模型热切换 (model list | use | conf) ===
            if cmd0 in ("model", "perception", "模型"):
                sub = parts[1].lower() if len(parts) >= 2 else "list"
                if sub in ("list", "ls"):
                    perception_mgr.refresh()
                    print(f"  当前激活识别模型: {hub.perception.name} | 类别={hub.perception.class_names} | conf={hub.perception.conf_threshold:.2f}", flush=True)
                    for prof in perception_mgr.list_profiles():
                        mark = "*" if prof.name == hub.perception.name else " "
                        print(f"   {mark} {prof.name:<22} [{prof.adapter}] {prof.description}", flush=True)
                elif sub == "use" and len(parts) >= 3:
                    target_spec = " ".join(parts[2:]).strip()
                    try:
                        new_m = perception_mgr.build(target_spec)
                        hub.swap_perception(new_m)
                        state["perception_name"] = new_m.name
                        state["banner"] = f"MODEL: {new_m.name}"
                        print(f"  ✓ 已热切换识别模型 -> {new_m.name} | 类别={new_m.class_names}", flush=True)
                    except Exception as exc:
                        print(f"  ✗ 切换识别模型失败: {exc}", flush=True)
                elif sub == "conf" and len(parts) >= 3:
                    try:
                        nv = float(np.clip(float(parts[2]), 0.05, 0.95))
                        hub.perception.conf_threshold = nv
                        print(f"  ✓ 当前模型置信度阈值已设为 {nv:.2f}", flush=True)
                    except Exception:
                        print("  ! 用法: model conf 0.35", flush=True)
                else:
                    print("  ! 用法: model list | model use <模型名或.onnx路径> | model conf 0.35", flush=True)
                continue

            # === 插件管理：6-DoF 抓取姿态预测器热切换 (predictor list | use) ===
            if cmd0 in ("predictor", "grasp_model", "预测器"):
                sub = parts[1].lower() if len(parts) >= 2 else "list"
                if sub in ("list", "ls"):
                    avail = list(GraspPredictorRegistry.list_predictors())
                    for ep in extra_predictors:
                        if ep not in avail:
                            avail.append(ep)
                    print(f"  当前激活预测器: {hub.predictor.name} (requires_detections={hub.predictor.requires_detections})", flush=True)
                    for pn in avail:
                        mark = "*" if pn == hub.predictor.name else " "
                        print(f"   {mark} {pn}", flush=True)
                    print("  提示: 也可直接 `predictor use module.path:ClassName` 或 `predictor use C:/.../my_pred.py:MyClass`", flush=True)
                elif sub == "use" and len(parts) >= 3:
                    target_spec = " ".join(parts[2:]).strip()
                    try:
                        new_p = GraspPredictorRegistry.create(target_spec)
                        hub.swap_predictor(new_p)
                        state["predictor_name"] = new_p.name
                        state["banner"] = f"PRED: {new_p.name}"
                        print(f"  ✓ 已热切换抓取预测器 -> {new_p.name}", flush=True)
                    except Exception as exc:
                        print(f"  ✗ 切换抓取预测器失败: {exc}", flush=True)
                else:
                    print("  ! 用法: predictor list | predictor use <预测器名或module:Class>", flush=True)
                continue

            # === 压触归零（委托 Layer-1）===
            if low in ("tare", "zero", "归零"):
                if args.dry_run:
                    print("  [DRY-RUN] 跳过压触归零", flush=True)
                    continue
                require_ready("zero_tactile")
                bot.zero_tactile(wait_s=0.35)
                _check_active()
                print("  ✓ 已通过底层 robot_core 完成压触电子皮肤空载归零！", flush=True)
                continue

            # === 速度控制 ===
            if cmd0 in ("sa", "speed_arm") and len(parts) >= 2:
                try:
                    apply_arm_speed(float(parts[1]))
                except Exception:
                    print("  ! 用法: sa 20", flush=True)
                continue
            if cmd0 in ("sg", "speed_gripper") and len(parts) >= 2:
                try:
                    apply_gripper_speed(float(parts[1]))
                except Exception:
                    print("  ! 用法: sg 30 (范围 5~300)", flush=True)
                continue
            if cmd0 == "speed" and len(parts) >= 3:
                try:
                    if parts[1].lower() in ("arm", "a"):
                        apply_arm_speed(float(parts[2]))
                    elif parts[1].lower() in ("gripper", "grip", "g"):
                        apply_gripper_speed(float(parts[2]))
                except Exception:
                    print("  ! 用法: speed arm 20  或  speed gripper 30", flush=True)
                continue

            # === 固定 scan 视角安全区 ===
            if cmd0 == "zone":
                if len(parts) == 1:
                    wb = state["work_bounds"]
                    print(f"  固定安全区: X=[{wb['x_min']*100:.1f}, {wb['x_max']*100:.1f}]cm, Y=[{wb['y_min']*100:+.1f}, {wb['y_max']*100:+.1f}]cm", flush=True)
                elif parts[1].lower() == "scan":
                    state["banner"] = "CALIBRATING SCAN SAFE ZONE..."
                    if not args.dry_run:
                        out_zs = _exec_move_sync(
                            OBS_JOINTS_DEG,
                            speed_scale=1.0,
                            gripper=default_open_val,
                            step="zone_scan_move",
                            epoch=my_epoch,
                        )
                        if not out_zs.ok:
                            _fail_task("zone:scan", t_cmd, out_zs)
                            continue
                        time.sleep(0.45)
                    _check_active()
                    progress.step = "zone_scan_depth"
                    depth_snap, intr_snap = hub.get_latest_depth_and_intr()
                    if depth_snap is None or intr_snap is None:
                        _fail_task(
                            "zone:scan",
                            t_cmd,
                            StepOutcome(ok=False, step="zone_scan_depth", reason="未获取到深度帧", action_status="failed", error_code="feedback_unavailable"),
                        )
                        continue
                    T_scan_l6 = tool0_to_link6(to_numpy(forward_kinematics(rm_tool0, np.deg2rad(OBS_JOINTS_DEG), return_end=True)), l6_to_t0)
                    new_b = compute_scan_view_work_bounds(depth_snap, intr_snap, T_scan_l6, calib_ctx["T_link6_cam_cv"], z_table_m)
                    if new_b is None:
                        _fail_task(
                            "zone:scan",
                            t_cmd,
                            StepOutcome(ok=False, step="zone_scan_bounds", reason="scan 视角桌面有效深度点不足", action_status="failed", error_code="execution_failed"),
                        )
                        continue
                    _check_active()
                    progress.step = "zone_scan_save"
                    state["work_bounds"] = new_b
                    hub.update_work_bounds(new_b)
                    save_scan_zone_to_yaml(new_b, z_table_m)
                    _check_active()
                    state["banner"] = "SCAN SAFE ZONE SAVED"
                    record_task_result(
                        state,
                        bot,
                        task_name="zone:scan",
                        started_at=t_cmd,
                        succeeded=True,
                        dry_run=bool(args.dry_run),
                        steps_completed=["zone_scan_move", "zone_scan_save"],
                    )
                    print(f"  ✓ 已按 scan 视角锚定固定安全区: X=[{new_b['x_min']*100:.1f},{new_b['x_max']*100:.1f}]cm, Y=[{new_b['y_min']*100:+.1f},{new_b['y_max']*100:+.1f}]cm", flush=True)
                elif parts[1].lower() == "reset":
                    new_b = {"x_min": 0.12, "x_max": 0.48, "y_min": -0.24, "y_max": 0.24}
                    state["work_bounds"] = new_b
                    hub.update_work_bounds(new_b)
                    print("  ✓ 安全区已重置为 X=[12,48]cm, Y=[-24,+24]cm", flush=True)
                elif len(parts) == 5:
                    try:
                        x1, x2, y1, y2 = [float(v) / 100.0 for v in parts[1:5]]
                        new_b = {
                            "x_min": round(max(0.10, min(x1, x2)), 4),
                            "x_max": round(min(0.50, max(x1, x2)), 4),
                            "y_min": round(max(-0.30, min(y1, y2)), 4),
                            "y_max": round(min(0.30, max(y1, y2)), 4),
                        }
                        state["work_bounds"] = new_b
                        hub.update_work_bounds(new_b)
                        save_scan_zone_to_yaml(new_b, z_table_m)
                        print(f"  ✓ 安全区已更新保存: X=[{new_b['x_min']*100:.1f},{new_b['x_max']*100:.1f}]cm, Y=[{new_b['y_min']*100:+.1f},{new_b['y_max']*100:+.1f}]cm", flush=True)
                    except Exception:
                        print("  ! 用法: zone scan 或 zone 14 45 -22 22", flush=True)
                continue

            # === 快捷安全位与自由移动：space / park / scan / move ... ===
            if low in ("space", "safe", "回安全区"):
                parts = ["move", "space"]
                cmd0 = "move"
            elif low in ("park", "停泊"):
                parts = ["move", "park"]
                cmd0 = "move"

            if cmd0 in ("move", "mv", "移动"):
                cur_gc_xyz, cur_yaw = get_current_grasp_xyz_and_yaw()
                ok_p, mtag, tgt_xyz, desc = parse_move_command(parts[1:], cur_gc_xyz, safe_move_z_m, state["work_bounds"])
                if not ok_p:
                    print(f"  ! {desc}", flush=True)
                    continue
                if mtag == "PARK":
                    if args.dry_run:
                        state["banner"] = "DRY-RUN SAFE PARK"
                        record_task_result(state, bot, task_name="move:PARK", started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=["safe_park"])
                        print("  ✓ [DRY-RUN] move park OK (模拟)", flush=True)
                    else:
                        require_ready("safe_park")
                        state["banner"] = "SAFE PARKING..."
                        ok_pk = bool(bot.safe_park())
                        if not ok_pk or _is_aborted(my_epoch):
                            _fail_task(
                                "move:PARK",
                                t_cmd,
                                StepOutcome(
                                    ok=False,
                                    step="safe_park",
                                    reason="安全停泊未成功或被中断",
                                    action_status="cancelled" if _is_aborted(my_epoch) else "failed",
                                    error_code="cancelled" if _is_aborted(my_epoch) else "execution_failed",
                                ),
                            )
                            continue
                        state["banner"] = "SAFE PARK (STAYING ONLINE)"
                        record_task_result(state, bot, task_name="move:PARK", started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=["safe_park"])
                        print("  ✓ 已平滑回到安全停泊位（继续保持在线）。", flush=True)
                    continue
                if mtag == "SCAN":
                    state["banner"] = "MOVING TO SCAN..."
                    out_sc = _exec_move_sync(OBS_JOINTS_DEG, speed_scale=1.0, step="move_scan", epoch=my_epoch)
                    if not out_sc.ok:
                        _fail_task("move:SCAN", t_cmd, out_sc)
                        continue
                    state["banner"] = "AT SCAN POSE"
                    record_task_result(state, bot, task_name="move:SCAN", started_at=t_cmd, succeeded=True, dry_run=bool(args.dry_run), steps_completed=["move_scan"])
                    print("  ✓ [DRY-RUN] 已回高空观察位 (模拟)" if args.dry_run else "  ✓ 已回高空观察位", flush=True)
                    continue

                assert tgt_xyz is not None
                mx, my, mz = float(tgt_xyz[0]), float(tgt_xyz[1]), float(tgt_xyz[2])
                wb = state["work_bounds"]
                if not (wb["x_min"] <= mx <= wb["x_max"] and wb["y_min"] <= my <= wb["y_max"]):
                    print(
                        f"  ✗ 越界拦截: 目标 ({mx*100:.1f},{my*100:+.1f})cm 超出固定安全区 "
                        f"X[{wb['x_min']*100:.1f}..{wb['x_max']*100:.1f}], Y[{wb['y_min']*100:+.1f}..{wb['y_max']*100:+.1f}]cm",
                        flush=True,
                    )
                    continue
                if mz < z_floor_m:
                    print(f"  ! Z={mz*100:.1f}cm 低于硬安全底线 {z_floor_m*100:.1f}cm，已自动抬升。", flush=True)
                    mz = z_floor_m
                target_yaw = 0.0 if mtag == "SPACE" else cur_yaw
                ok_m, q_m, msg_m = solve_hover_ik(
                    rm_tool0,
                    build_topdown_tool0_pose(mx, my, mz, target_yaw, l6_to_t0, l6_to_gc),
                    np.deg2rad(get_current_q_deg()),
                    safety,
                    fk_m,
                    fk_d,
                )
                if not ok_m or q_m is None:
                    print(f"  ✗ move {mtag} -> ({mx*100:.1f},{my*100:+.1f},{mz*100:.1f})cm 拦截: {msg_m}", flush=True)
                    continue
                if args.dry_run:
                    record_task_result(state, bot, task_name=f"move:{mtag}", started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=[f"move_{mtag.lower()}"])
                    print(f"  ✓ [DRY-RUN] move {mtag} ({desc}) -> ({mx*100:.1f},{my*100:+.1f},{mz*100:.1f})cm OK (模拟)", flush=True)
                    continue
                state["banner"] = f"MOVING {mtag}..."
                out_mv = _exec_move_sync(q_m, speed_scale=0.80, step=f"move_{mtag.lower()}", epoch=my_epoch)
                if not out_mv.ok:
                    _fail_task(f"move:{mtag}", t_cmd, out_mv)
                    continue
                state["banner"] = f"MOVE {mtag} ({mx*100:.1f},{my*100:+.1f},{mz*100:.1f})cm"
                record_task_result(state, bot, task_name=f"move:{mtag}", started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=[f"move_{mtag.lower()}"])
                print(f"  ✓ [{desc}] 已平滑移至 ({mx*100:.1f},{my*100:+.1f},{mz*100:.1f})cm", flush=True)
                continue

            if cmd0 in ("h", "height") and len(parts) >= 2:
                try:
                    state["hover_cm"] = float(np.clip(float(parts[1]), 1.0, 20.0))
                    print(f"  ✓ 悬停高度 h = {state['hover_cm']:.1f} cm", flush=True)
                except Exception:
                    print("  ! 示例: h 5", flush=True)
                continue
            if cmd0 == "refine" and len(parts) >= 2:
                state["refine"] = parts[1].lower() in ("on", "1", "true")
                print(f"  ✓ Look-Again: {'ON' if state['refine'] else 'OFF'}", flush=True)
                continue
            if cmd0 == "place" and len(parts) >= 3:
                try:
                    state["place_xyz"][0] = float(parts[1]) / 100.0
                    state["place_xyz"][1] = float(parts[2]) / 100.0
                    print(f"  ✓ 放置区: ({state['place_xyz'][0]*100:.0f}, {state['place_xyz'][1]*100:+.0f})cm", flush=True)
                except Exception:
                    print("  ! 示例: place 22 18", flush=True)
                continue
            if low in ("open", "张爪"):
                progress.name = "open"
                require_ready("release")
                if args.dry_run:
                    state["gripper"] = default_open_val
                    state["banner"] = "DRY-RUN GRIPPER OPEN"
                    record_task_result(state, bot, task_name="open", started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=["release"])
                    print(f"  ✓ [DRY-RUN] 模拟夹爪张开 ({default_open_val:.0f})", flush=True)
                else:
                    state["banner"] = "RELEASING..."
                    gst_op = bot.release(g_open=default_open_val, wait=True)
                    out_op = evaluate_release_outcome("release", gst_op)
                    if not out_op.ok or _is_aborted(my_epoch):
                        if _is_aborted(my_epoch):
                            out_op = StepOutcome(ok=False, step="release", reason="松爪期间收到中断", action_status="cancelled", error_code="cancelled", gripper_state=gst_op)
                        _fail_task("open", t_cmd, out_op)
                        continue
                    state["gripper"] = float(gst_op.position)
                    state["banner"] = "GRIPPER OPEN"
                    record_task_result(state, bot, task_name="open", started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=["release"])
                    print(f"  ✓ 夹爪已张开 ({gst_op.position:.0f})", flush=True)
                continue
            if cmd0 in ("auto_close", "ac", "自适应抓"):
                progress.name = "auto_close"
                require_ready("adaptive_grasp")
                if args.dry_run:
                    state["banner"] = "DRY-RUN ADAPTIVE GRASP"
                    record_task_result(state, bot, task_name="auto_close", started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=["adaptive_grasp"])
                    print("  ✓ [DRY-RUN] 模拟调用底层 robot_core.adaptive_grasp()", flush=True)
                else:
                    state["banner"] = "L1 ADAPTIVE GRASP..."
                    t_grasp_perf = time.perf_counter()
                    gst = bot.adaptive_grasp(timeout_s=15.0)
                    if gst is not None and gst.connected:
                        state["gripper"] = float(gst.position)
                    hold_proof = verify_tactile_hold_proof(bot, task_started_perf=t_grasp_perf, gst=gst)
                    out_ag = evaluate_grasp_outcome("adaptive_grasp", gst, tactile_proof=hold_proof)
                    if not out_ag.ok or _is_aborted(my_epoch):
                        if _is_aborted(my_epoch):
                            out_ag = StepOutcome(ok=False, step="adaptive_grasp", reason="自适应抓取期间收到中断", action_status="cancelled", error_code="cancelled", gripper_state=gst)
                        _fail_task("auto_close", t_cmd, out_ag)
                        continue
                    state["banner"] = f"L1 {gst.force_ctrl_state} ({hold_proof.total_force_mn:.0f}mN)"
                    record_task_result(state, bot, task_name="auto_close", started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=["adaptive_grasp"])
                    print(f"  ✓ [底层 L1 adaptive_grasp] 状态={gst.force_ctrl_state} | 开度={gst.position:.0f} | 独立压触={hold_proof.summary} | {gst.force_ctrl_msg}", flush=True)
                continue
            if cmd0 in ("close", "合爪"):
                target_g = default_close_val
                if len(parts) >= 2:
                    v = _try_float(parts[1])
                    if v is None:
                        print("  ! 用法: close [0~1000] (按 sg 慢速手动合爪)  或  auto_close (调用底层 L1 压触抓)", flush=True)
                        continue
                    target_g = float(np.clip(v, 0.0, 1000.0))
                state["banner"] = f"CLOSING -> {target_g:.0f}..."
                out_cl = _exec_gripper_manual(target_g, step="manual_close", epoch=my_epoch)
                if not out_cl.ok:
                    _fail_task("close", t_cmd, out_cl)
                    continue
                state["banner"] = f"SLOW CLOSE -> {target_g:.0f} (sg={state['gripper_speed']:.0f})"
                record_task_result(state, bot, task_name="close", started_at=t_cmd, succeeded=True, dry_run=bool(args.dry_run), steps_completed=["manual_close"])
                if args.dry_run:
                    print(f"  ✓ [DRY-RUN] 模拟手动慢速合爪 -> {target_g:.0f}", flush=True)
                else:
                    print(f"  ✓ 手动慢速合爪 -> {target_g:.0f} (速度 sg={state['gripper_speed']:.0f}，可用 `sg 10` 调更慢)", flush=True)
                continue
            if low in ("scan", "home", "回观察位"):
                state["banner"] = "MOVING TO SCAN..."
                out_sc2 = _exec_move_sync(OBS_JOINTS_DEG, speed_scale=1.0, step="move_scan", epoch=my_epoch)
                if not out_sc2.ok:
                    _fail_task("scan", t_cmd, out_sc2)
                    continue
                state["banner"] = "AT SCAN POSE"
                record_task_result(state, bot, task_name="scan", started_at=t_cmd, succeeded=True, dry_run=bool(args.dry_run), steps_completed=["move_scan"])
                print("  ✓ [DRY-RUN] 已回高空观察位 (模拟)" if args.dry_run else "  ✓ 已回高空观察位", flush=True)
                continue
            if low in ("touch", "预夹"):
                p_last: Optional[GraspPose6D] = state.get("last_pose")
                if p_last is None:
                    print("  ! 请先悬停定位一个目标再输 touch", flush=True)
                    continue
                safe_p = p_last.with_z_floor(z_floor_m)
                ok_tk, q_tk, msg_tk = solve_hover_ik(
                    rm_tool0,
                    safe_p.to_tool0_pose(l6_to_t0, l6_to_gc),
                    np.deg2rad(get_current_q_deg()),
                    safety,
                    fk_m,
                    fk_d,
                )
                if not ok_tk or q_tk is None:
                    print(f"  ✗ touch 拦截: {msg_tk}", flush=True)
                    continue
                state["banner"] = f"TOUCHING Z={safe_p.z_grasp_m*100:.1f}cm..."
                out_tk = _exec_move_sync(q_tk, speed_scale=0.60, gripper=default_open_val, step="touch", epoch=my_epoch)
                if not out_tk.ok:
                    _fail_task("touch", t_cmd, out_tk)
                    continue
                state["banner"] = f"TOUCH Z={safe_p.z_grasp_m*100:.1f}cm"
                record_task_result(state, bot, task_name="touch", started_at=t_cmd, succeeded=True, dry_run=bool(args.dry_run), steps_completed=["touch"])
                print(
                    f"  ✓ [DRY-RUN] 已模拟张爪降至 Z={safe_p.z_grasp_m*100:.1f}cm"
                    if args.dry_run
                    else f"  ✓ 已张爪慢降至目标抓取位 Z={safe_p.z_grasp_m*100:.1f}cm（输 `close` 慢速手动合爪 或 `auto_close` 底层压触抓）",
                    flush=True,
                )
                continue
            if low in ("lift", "抬起"):
                p_last = state.get("last_pose")
                if p_last is None:
                    out_lf0 = _exec_move_sync(OBS_JOINTS_DEG, speed_scale=1.0, step="lift", epoch=my_epoch)
                    if not out_lf0.ok:
                        _fail_task("lift", t_cmd, out_lf0)
                        continue
                    state["banner"] = "LIFTED TO SCAN"
                    record_task_result(state, bot, task_name="lift", started_at=t_cmd, succeeded=True, dry_run=bool(args.dry_run), steps_completed=["lift"])
                    print("  ✓ [DRY-RUN] 已抬起至观察位 (模拟)" if args.dry_run else "  ✓ 已抬起至观察位", flush=True)
                    continue
                zl = max(p_last.z_top_m + 0.14, z_table_m + 0.16)
                ok_lf, q_lf, _ = solve_hover_ik(
                    rm_tool0,
                    build_topdown_tool0_pose(p_last.x_m, p_last.y_m, zl, p_last.yaw_rad, l6_to_t0, l6_to_gc),
                    np.deg2rad(get_current_q_deg()),
                    safety,
                    fk_m,
                    fk_d,
                )
                out_lf = _exec_move_sync(q_lf if ok_lf and q_lf else OBS_JOINTS_DEG, speed_scale=0.80, step="lift", epoch=my_epoch)
                if not out_lf.ok:
                    _fail_task("lift", t_cmd, out_lf)
                    continue
                state["banner"] = f"LIFTED Z={zl*100:.0f}cm"
                record_task_result(state, bot, task_name="lift", started_at=t_cmd, succeeded=True, dry_run=bool(args.dry_run), steps_completed=["lift"])
                print(f"  ✓ [DRY-RUN] 已抬起 Z={zl*100:.0f}cm (模拟)" if args.dry_run else f"  ✓ 已抬起至 Z={zl*100:.0f}cm", flush=True)
                continue

            # === 一键抓放：pick <target> [rank]（6-DoF 规划 + Layer-1 robot_core.adaptive_grasp）===
            if cmd0 in ("pick", "grasp", "抓", "抓取"):
                if not args.dry_run:
                    raw_tgt, raw_rank = parse_target_and_rank(parts[1:], None)
                    task_label = f"pick:{raw_tgt}#{raw_rank}" if raw_tgt else f"pick:{cmd0}"
                    progress.name = task_label
                    progress.step = "grip_verification_admission"
                    out_admit = evaluate_pick_admission(
                        step="grip_verification_admission",
                        task_name=task_label,
                        bot=bot,
                    )
                    if not out_admit.ok:
                        _fail_task(task_label, t_cmd, out_admit, capture_feedback=False)
                        continue
                tgt, rank = parse_target_and_rank(parts[1:], hub.perception)
                if not tgt:
                    print(f"  ! 用法: pick <类别> [序号]（当前模型类别: {hub.perception.class_names}）", flush=True)
                    continue
                task_label = f"pick:{tgt}#{rank}"
                progress.name = task_label
                require_ready("readiness_check")
                state["pick_started"] = True
                it_fin, err_loc = _locate_and_refine(tgt, rank, epoch=my_epoch)
                if it_fin is None:
                    if err_loc is not None:
                        _fail_task(task_label, t_cmd, err_loc)
                    continue

                _check_active()
                progress.step = "plan_6dof"
                ok_plan, chosen_pose, plan_q, err_plan = _solve_6dof_pick_plan(it_fin["candidates"], np.deg2rad(get_current_q_deg()))
                _check_active()
                if not ok_plan or chosen_pose is None or plan_q is None:
                    _fail_task(
                        task_label,
                        t_cmd,
                        StepOutcome(ok=False, step="plan_6dof", reason=str(err_plan), action_status="rejected", error_code="safety_rejected"),
                    )
                    continue

                state["last_pose"] = chosen_pose
                if args.dry_run:
                    record_task_result(state, bot, task_name=task_label, started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=["locate", "plan_6dof"])
                    print(f"  ✓ [DRY-RUN] pick {tgt}#{rank} (w={chosen_pose.width_mm:.0f}mm) 6-DoF 路径与安全护栏全部通过 (模拟)！", flush=True)
                    continue

                steps_done = progress.completed
                state["banner"] = f"PICKING {tgt}#{rank} (L1 FORCE)..."

                # Step 1: 预抓取位
                out_s = _exec_move_sync(plan_q["q_pre"], speed_scale=0.85, gripper=default_open_val, step="pre_grasp", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("pre_grasp")

                # Step 2: 下降至抓取位
                out_s = _exec_move_sync(plan_q["q_grp"], speed_scale=0.60, gripper=default_open_val, step="grasp_descend", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("grasp_descend")

                # Step 3: 压触自适应抓取（须通过独立、当前任务且新鲜的夹稳实证判定才允许搬运）
                state["banner"] = f"L1 ADAPTIVE GRASP {tgt}#{rank}..."
                require_ready("adaptive_grasp")
                t_grasp_perf = time.perf_counter()
                gst = bot.adaptive_grasp(timeout_s=15.0)
                if gst is not None and gst.connected:
                    state["gripper"] = float(gst.position)
                hold_proof = verify_tactile_hold_proof(bot, task_started_perf=t_grasp_perf, gst=gst)
                out_g = evaluate_grasp_outcome("adaptive_grasp", gst, tactile_proof=hold_proof)
                if not out_g.ok or _is_aborted(my_epoch):
                    if _is_aborted(my_epoch):
                        out_g = StepOutcome(ok=False, step="adaptive_grasp", reason="抓取期间收到中断", action_status="cancelled", error_code="cancelled", gripper_state=gst)
                    _fail_task(task_label, t_cmd, out_g, steps_completed=steps_done)
                    continue
                print(f"  [L1 底层抓持] 状态={gst.force_ctrl_state} | 开度={gst.position:.0f} | 独立压触={hold_proof.summary} | {gst.force_ctrl_msg}", flush=True)
                steps_done.append("adaptive_grasp")
                time.sleep(0.20)

                # Step 4: 抬升（保持 gripper=None 让 50Hz 压触保力防滑器接管）
                out_s = _exec_move_sync(plan_q["q_lft"], speed_scale=0.80, gripper=None, step="lift", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("lift")

                # Step 4b: 抬升后独立压触多帧中值留存复核（免疫单帧抖动，可靠防起吊滑脱空运）
                gst_post_lift = bot.gripper.get_state() if bot.gripper is not None else gst
                lift_proof = verify_tactile_hold_proof(
                    bot,
                    task_started_perf=t_grasp_perf,
                    gst=gst_post_lift,
                    min_hold_floor_mn=25.0,
                    min_hold_ceil_mn=55.0,
                    target_force_ratio=0.18,
                    sample_count=5,
                    sample_interval_s=0.025,
                )
                if not lift_proof.verified:
                    out_drop = StepOutcome(
                        ok=False,
                        step="post_lift_retention",
                        reason=f"grip_unverified: 抬升后独立压触留存复核未通过 ({lift_proof.reason})，中止搬运防空运",
                        action_status="failed",
                        error_code="grip_unverified",
                        gripper_state=gst_post_lift,
                    )
                    _fail_task(task_label, t_cmd, out_drop, steps_completed=steps_done)
                    continue
                print(f"  ✓ [抬升留存复核] {lift_proof.summary}", flush=True)

                # Step 5: 转移至放置上方
                state["banner"] = f"PLACING {tgt}#{rank}..."
                out_s = _exec_move_sync(plan_q["q_pl_hi"], speed_scale=1.0, gripper=None, step="transfer", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("transfer")

                # Step 6: 下降至放置位
                out_s = _exec_move_sync(plan_q["q_pl_lo"], speed_scale=0.65, gripper=None, step="place_descend", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("place_descend")

                # Step 7: 松爪释放（仅 connected + IDLE 确认完成！）
                require_ready("release")
                gst_rel = bot.release(g_open=default_open_val, wait=True)
                out_r = evaluate_release_outcome("release", gst_rel)
                if not out_r.ok or _is_aborted(my_epoch):
                    if _is_aborted(my_epoch):
                        out_r = StepOutcome(ok=False, step="release", reason="释放期间收到中断", action_status="cancelled", error_code="cancelled", gripper_state=gst_rel)
                    _fail_task(task_label, t_cmd, out_r, steps_completed=steps_done)
                    continue
                state["gripper"] = float(gst_rel.position)
                steps_done.append("release")
                time.sleep(0.25)

                # Step 8: 放置后撤离
                out_s = _exec_move_sync(plan_q["q_pl_hi"], speed_scale=0.90, gripper=default_open_val, step="retract", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("retract")

                # Step 9: 返回观察位
                out_s = _exec_move_sync(OBS_JOINTS_DEG, speed_scale=1.0, gripper=default_open_val, step="return_scan", epoch=my_epoch)
                if not out_s.ok:
                    _fail_task(task_label, t_cmd, out_s, steps_completed=steps_done)
                    continue
                steps_done.append("return_scan")

                state["banner"] = f"PICKED {tgt}#{rank} OK"
                record_task_result(state, bot, task_name=task_label, started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=steps_done)
                print(f"  ✓ [{tgt}#{rank}] 全流程抓放完成！", flush=True)
                continue

            # === 安全悬停：<target> [rank]（动态支持当前识别模型所有类别）===
            tgt, rank = parse_target_and_rank(parts, hub.perception)
            if not tgt or (hub.predictor.requires_detections and not hub.perception.supports_class(tgt)):
                print(
                    f"  ! 未识别指令 '{raw_cmd}'（当前模型支持类别: {hub.perception.class_names}；输入 help 查看指令）",
                    flush=True,
                )
                continue

            hover_label = f"hover:{tgt}#{rank}"
            progress.name = hover_label
            it_fin, err_loc_h = _locate_and_refine(tgt, rank, epoch=my_epoch)
            if it_fin is None:
                if err_loc_h is not None:
                    _fail_task(hover_label, t_cmd, err_loc_h)
                continue
            _check_active()
            progress.step = "hover_ik"
            p_fin: GraspPose6D = it_fin["pose"]
            final_z = max(p_fin.z_top_m + state["hover_cm"] / 100.0, z_floor_m)
            ok_f, q_f, msg_f = solve_hover_ik(
                rm_tool0,
                build_topdown_tool0_pose(p_fin.x_m, p_fin.y_m, final_z, p_fin.yaw_rad, l6_to_t0, l6_to_gc),
                np.deg2rad(get_current_q_deg()),
                safety,
                fk_m,
                fk_d,
            )
            if not ok_f or q_f is None:
                _fail_task(
                    hover_label,
                    t_cmd,
                    StepOutcome(ok=False, step="hover_ik", reason=str(msg_f), action_status="rejected", error_code="safety_rejected"),
                )
                continue
            state["last_pose"] = p_fin
            if args.dry_run:
                record_task_result(state, bot, task_name=hover_label, started_at=t_cmd, succeeded=True, dry_run=True, steps_completed=["hover"])
                print(f"  ✓ [DRY-RUN] {tgt}#{rank} 悬停 OK (模拟)", flush=True)
                continue

            state["banner"] = f"HOVERING {tgt}#{rank}..."
            out_hv = _exec_move_sync(q_f, speed_scale=0.72, gripper=default_open_val, step="hover", epoch=my_epoch)
            if not out_hv.ok:
                _fail_task(hover_label, t_cmd, out_hv)
                continue
            state["banner"] = f"HOVER {tgt}#{rank} +{state['hover_cm']:.0f}cm"
            record_task_result(state, bot, task_name=hover_label, started_at=t_cmd, succeeded=True, dry_run=False, steps_completed=["hover"])
            print(f"  ✓ 已悬停在 [{tgt}#{rank}] 上方 {state['hover_cm']:.1f}cm", flush=True)

    cmd_worker_thread: Optional[threading.Thread] = None

    print_concise_menu(state, mode_tag, hub.perception.class_names)
    win = f"Alicia-M Modular Vision + 6-DoF Console V6 [{mode_tag}] (Esc=E-Stop)"
    try:
        stdin_thread = threading.Thread(target=_stdin_loop, daemon=True, name="stdin_cmd")
        cmd_worker_thread = threading.Thread(target=_cmd_worker, daemon=True, name="cmd_worker")
        stdin_thread.start()
        cmd_worker_thread.start()

        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win, 960, 720)
        while not state["quit"]:
            gc_xyz, _ = get_current_grasp_xyz_and_yaw()
            state["cur_xyz_cm"] = (float(gc_xyz[0] * 100.0), float(gc_xyz[1] * 100.0), float(gc_xyz[2] * 100.0))
            tf_cur = bot.tactile.get_frame() if bot.tactile is not None else TactileFrame()
            gs_cur = bot.gripper.get_state() if bot.gripper is not None else GripperState()
            tac_data = extract_tactile_display_data(tf_cur, gs_cur)
            ui_state = dict(state, banner="E-STOP REQUESTED") if estop_requested else state
            vis = hub.get_render_frame(ui_state, tac_data)
            if vis is not None:
                cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            key = cv2.waitKey(30) & 0xFF
            if key == 27:
                _request_estop()
            elif key == ord("q"):
                _request_quit()
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                with stop_lock:
                    if not estop_requested:
                        exit_ctx.update(reason=ExitReason.WINDOW_CLOSED, park_requested=False)
                    state["quit"] = True
                break
    except KeyboardInterrupt:
        interrupted.set()
        inhibit_exit_motion.set()
        exit_ctx["reason"] = ExitReason.KEYBOARD_INTERRUPT
        exit_ctx["park_requested"] = False
        raise
    except Exception:
        interrupted.set()
        inhibit_exit_motion.set()
        exit_ctx["reason"] = ExitReason.EXCEPTION
        exit_ctx["park_requested"] = False
        raise
    finally:
        cleanup_v6_console(
            state=state,
            interrupted=interrupted,
            inhibit_exit_motion=inhibit_exit_motion,
            exit_reason=exit_ctx["reason"],
            park_requested=bool(exit_ctx["park_requested"]),
            dry_run=bool(args.dry_run),
            bot=bot,
            preview_req=preview,
            hub=hub,
            cv2_mod=cv2,
            cmd_worker_thread=cmd_worker_thread,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
