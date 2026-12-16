"""
interactive_hover_console.py — 终端交互指令 + D405 实时画面「两段式精瞄悬停 & 单步试抓」控制台

核心特性（V2 升级版）：
    1. 180° 对称 J6 优选 IK：彻底根治 J6=-159.9° 撞限位导致的 IK 不收敛，1~20 cm 悬停与贴桌预抓高度全段丝滑收敛！
    2. 真实硬安全底线对齐 safety_limits.yaml（grasp_center >= 15 mm、指尖离桌 >= 2 mm），去掉人为 8.5 cm 高墙；
       默认悬停高度 h = 5.0 cm（可在 1~20 cm 自由调节），并完整打印深度链路（z_table / z_top / 厚度 / 安全余量）。
    3. 默认开启「两段式 Look-Again 精瞄」：高空锁目标 -> 14 cm 近距悬停二次拍图精修 (ΔX, ΔY, ΔZ) -> 慢降至 h cm！
    4. 新增「手动单步试抓」组合指令（完全由你一步步确认，绝不私自合爪）：
         - stone / pen / cap / block : 两段式 Look-Again 精瞄并悬停至物体顶面上方 h cm（夹爪全张）
         - touch                     : 保持张爪，垂直慢降至最近锁定目标的 z_grasp 预夹腰部高度，肉眼确认两指居中
         - close [值]                : 保持当前关节锁存防下坠，轻柔闭合夹爪（默认 220，可如 `close 300`）
         - lift                      : 垂直慢速抬升 +12 cm（配合 touch + close 即可现场完成一次试抓！）
         - open                      : 张开夹爪 (950)
         - scan                      : 平滑抬回高空全局俯视位
         - h <1~20>                  : 调整悬停高度（如 `h 3`、`h 5`、`h 12`）
         - refine on/off             : 开关 14 cm Look-Again 二次精瞄（默认 on）
         - stop / Esc                : 急停取消当前运动
         - q / quit                  : 安全张爪/停泊并断开 COM9
"""

from __future__ import annotations

import argparse
import queue
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROOT), str(ROOT / "apps"), str(Path(__file__).resolve().parent)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import prepare_runtime_logs_dir, require_env

if __name__ == "__main__":
    require_env("msdk", task_name="交互指令视觉悬停与试抓控制台")
    prepare_runtime_logs_dir()

from grasp_pose_estimator import (
    GraspCandidate,
    build_topdown_tool0_pose,
    estimate_grasp_from_mask,
    load_calibration_context,
    tool0_to_link6,
)
from hover_above_target import normalize_target_name, solve_hover_ik
from run_grasp_pipeline import Yolo11SegOnnxRunner, draw_candidates

DEPLOY_CFG_PATH = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\configs\grasp_deploy_config.yaml")
OBS_JOINTS_DEG = [0.0, -55.0, -45.0, 0.0, -45.0, 0.0]


class LiveD405InferenceHub:
    """独立双线程视觉中心：30 FPS 取流 + 异步 Latest-Frame-Wins ONNX 分割推理。"""

    def __init__(
        self,
        runner: Yolo11SegOnnxRunner,
        calib_ctx: Dict[str, Any],
        geom_cfg: Dict[str, Any],
        get_link6_T_fn,
    ) -> None:
        self.runner = runner
        self.calib_ctx = calib_ctx
        self.hover_geom = dict(geom_cfg)
        self.hover_geom["max_grasp_width_mm"] = 200.0
        self.hover_geom["min_grasp_width_mm"] = 3.0
        self.get_link6_T_fn = get_link6_T_fn

        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest_rgb: Optional[np.ndarray] = None
        self._latest_depth_m: Optional[np.ndarray] = None
        self._latest_intr: Optional[Dict[str, Any]] = None
        self._latest_dets: List[Dict[str, Any]] = []
        self._latest_cands: List[GraspCandidate] = []
        self._latest_infer_ms: float = 0.0
        self._frame_id: int = 0
        self._infer_frame_id: int = 0

        self._cam_thread: Optional[threading.Thread] = None
        self._infer_thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._cam_thread = threading.Thread(target=self._cam_loop, daemon=True, name="d405_cam")
        self._infer_thread = threading.Thread(target=self._infer_loop, daemon=True, name="onnx_infer")
        self._cam_thread.start()
        self._infer_thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._cam_thread is not None:
            self._cam_thread.join(timeout=2.0)
        if self._infer_thread is not None:
            self._infer_thread.join(timeout=2.0)

    def _cam_loop(self) -> None:
        import pyrealsense2 as rs

        pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
        cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        prof = pipe.start(cfg)
        align = rs.align(rs.stream.color)
        dscale = float(prof.get_device().first_depth_sensor().get_depth_scale())
        ri = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        intr = {"width": ri.width, "height": ri.height, "fx": ri.fx, "fy": ri.fy, "cx": ri.ppx, "cy": ri.ppy}
        try:
            while not self._stop.is_set():
                try:
                    frames = pipe.wait_for_frames(timeout_ms=1000)
                except Exception:
                    continue
                aligned = align.process(frames)
                c = aligned.get_color_frame()
                d = aligned.get_depth_frame()
                if not c or not d:
                    continue
                rgb = np.asanyarray(c.get_data()).copy()
                depth_m = np.asanyarray(d.get_data()).astype(np.float32) * dscale
                with self._lock:
                    self._latest_rgb = rgb
                    self._latest_depth_m = depth_m
                    self._latest_intr = intr
                    self._frame_id += 1
        finally:
            pipe.stop()

    def _infer_loop(self) -> None:
        last_seen = -1
        while not self._stop.is_set():
            with self._lock:
                fid = self._frame_id
                rgb = self._latest_rgb.copy() if self._latest_rgb is not None else None
                depth_m = self._latest_depth_m.copy() if self._latest_depth_m is not None else None
                intr = dict(self._latest_intr) if self._latest_intr is not None else None

            if rgb is None or depth_m is None or intr is None or fid == last_seen:
                time.sleep(0.02)
                continue
            last_seen = fid

            try:
                t0 = time.perf_counter()
                T_l6 = self.get_link6_T_fn()
                dets = self.runner.predict(rgb)
                cands = [
                    estimate_grasp_from_mask(
                        d["mask"], depth_m, intr, T_l6, self.calib_ctx, self.hover_geom, d["class_name"], d["confidence"]
                    )
                    for d in dets
                ]
                dt_ms = (time.perf_counter() - t0) * 1000.0
                with self._lock:
                    self._latest_dets = dets
                    self._latest_cands = cands
                    self._latest_infer_ms = dt_ms
                    self._infer_frame_id = fid
            except Exception as exc:
                print(f"\n  [视觉推理告警] {exc}", flush=True)
                time.sleep(0.2)

    def get_render_frame(self, banner_text: str, active_target: str, hover_cm: float, refine_on: bool) -> Optional[np.ndarray]:
        with self._lock:
            if self._latest_rgb is None:
                return None
            rgb = self._latest_rgb.copy()
            dets = list(self._latest_dets)
            cands = list(self._latest_cands)
            ms = self._latest_infer_ms

        vis = draw_candidates(rgb, dets, cands)
        h, w = vis.shape[:2]
        cv2.rectangle(vis, (0, 0), (w, 34), (18, 22, 28), -1)
        hud = f"{banner_text} | ONNX:{ms:.0f}ms | h={hover_cm:.0f}cm | LA:{'ON' if refine_on else 'OFF'} | Tgt:{active_target or '-'}"
        cv2.putText(vis, hud[:98], (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 245, 170), 1, cv2.LINE_AA)
        return vis

    def wait_fresh_candidates(self, timeout_s: float = 2.0) -> List[GraspCandidate]:
        with self._lock:
            base_fid = self._frame_id
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            with self._lock:
                if self._infer_frame_id > base_fid:
                    return list(self._latest_cands)
            time.sleep(0.03)
        with self._lock:
            return list(self._latest_cands)


def print_help(hover_cm: float, dry_run: bool, refine_on: bool) -> None:
    mode_str = "【只读预演 DRY-RUN】" if dry_run else "【真机交互控制】"
    print(
        f"\n================ 视觉悬停 & 单步试抓控制台 V2 {mode_str} ================\n"
        f"  1. 目标悬停（Look-Again={'ON' if refine_on else 'OFF'}, 默认顶面上方 {hover_cm:.1f} cm, 夹爪全张）：\n"
        "       block / 方块   |   pen / 笔   |   cap / 瓶盖   |   stone / 石头\n"
        "  2. 悬停验准后的【手动单步试抓】组合拳：\n"
        "       touch          -> 保持张爪，垂直慢降至物体腰部预夹高度 z_grasp（确认两指居中）\n"
        "       close [220]    -> 关节锁存防下坠，轻柔闭合夹爪（可指定数值，如 close 300）\n"
        "       lift           -> 垂直慢速抬升 +12 cm（试抓提起来！）\n"
        "       open           -> 张开夹爪 (950)\n"
        "  3. 常用调节与安全：\n"
        "       h <1~20>       -> 修改悬停高度（如 `h 3` / `h 5` / `h 10`）\n"
        "       refine on/off  -> 开关 14 cm Look-Again 二次精瞄\n"
        "       scan           -> 平滑抬回高空俯视位\n"
        "       stop / Esc     -> 急停取消当前运动 | q / quit -> 安全松爪停泊退出\n"
        "=========================================================================\n",
        flush=True,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="终端交互指令 + D405 实时画面视觉悬停与单步试抓控制台 V2")
    parser.add_argument("--dry-run", action="store_true", help="只读预演模式（不移动真机）")
    parser.add_argument("--port", type=str, default="COM9", help="真机串口号")
    parser.add_argument("--hover-height-cm", type=float, default=5.0, help="默认悬停高度（物体顶面上方 cm，范围 1~20，默认 5）")
    parser.add_argument("--speed", type=float, default=18.0, help="真机运动速度（默认 18，安全上限 28）")
    parser.add_argument("--conf", type=float, default=0.30, help="ONNX 检测置信度阈值（默认 0.30）")
    args = parser.parse_args()

    deploy_cfg = yaml.safe_load(DEPLOY_CFG_PATH.read_text(encoding="utf-8")) or {}
    calib_ctx = load_calibration_context()
    geom_cfg = deploy_cfg["grasp_geometry"]
    vm = deploy_cfg["vision_model"]
    move_speed = float(np.clip(args.speed, 8.0, 28.0))
    z_table_m = float(calib_ctx["z_table_m"])
    z_floor_m = max(z_table_m + 0.015, float(geom_cfg.get("min_grasp_center_z_m", 0.015)))

    runner = Yolo11SegOnnxRunner(
        onnx_path=Path(vm["onnx_path"]),
        meta_path=Path(vm["meta_path"]),
        conf_th=float(args.conf),
        iou_th=float(vm.get("iou_threshold", 0.45)),
    )

    import robocore as rc
    from robocore.kinematics import forward_kinematics
    from robocore.modeling import RobotModel
    from robocore.utils.backend import to_numpy
    from studio.core.safety_guard import SafetyGuard
    from studio.sim.scene_builder import build_workbench_model
    from synriard import get_model_path

    try:
        rc.set_backend("cpp")
    except Exception:
        pass

    safety = SafetyGuard.load()
    urdf_path = get_model_path("Alicia_M", version="v1_2", variant="follower", model_format="urdf")
    rm_tool0 = RobotModel(str(urdf_path), base_link="base_link", end_link="tool0")
    fk_m, fk_d = build_workbench_model()

    ctrl = None
    dry_q_deg = list(OBS_JOINTS_DEG)

    if args.dry_run:
        import alicia_m_sdk

        try:
            r_ro = alicia_m_sdk.create_robot(port=args.port, sync_control_mode=False)
            st = r_ro.get_robot_state("all")
            if st is not None:
                dry_q_deg = [float(x) for x in np.rad2deg(st.angles[:6])]
            r_ro.disconnect()
            print(f"[DRY-RUN] 已读取当前真机姿态: {[round(x, 1) for x in dry_q_deg]}")
        except Exception as exc:
            print(f"[DRY-RUN] 未连真机，使用默认观察姿态 ({exc})")
    else:
        from studio.drivers.real_robot_worker import RealRobotController

        ctrl = RealRobotController(safety)
        ok, msg = ctrl.connect(port=args.port, version="auto", timeout_sec=12.0)
        if not ok:
            print(f"[错误] 连接真机失败: {msg}")
            return 1
        print(f"[连接成功] {msg}", flush=True)
        ctrl.set_speed(move_speed, auto_schedule=True)

    def get_current_q_deg() -> List[float]:
        if ctrl is not None:
            return list(ctrl.get_telemetry().angles_deg[:6])
        return list(dry_q_deg)

    def get_current_link6_T() -> np.ndarray:
        q_rad = np.deg2rad(get_current_q_deg())
        T_t0 = to_numpy(forward_kinematics(rm_tool0, q_rad, return_end=True))
        return tool0_to_link6(T_t0)

    state: Dict[str, Any] = {
        "hover_cm": float(np.clip(args.hover_height_cm, 1.0, 20.0)),
        "refine": True,
        "banner": "DRY-RUN READY" if args.dry_run else "LIVE READY",
        "target": "",
        "gripper": 950.0,
        "last_cand": None,
        "quit": False,
    }
    cmd_q: "queue.Queue[str]" = queue.Queue()

    def _on_sig(s, _f):
        state["quit"] = True
        if ctrl is not None:
            ctrl.cancel_motion()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    hub = LiveD405InferenceHub(runner, calib_ctx, geom_cfg, get_current_link6_T)
    hub.start()

    def _stdin_loop() -> None:
        while not state["quit"]:
            try:
                line = input("任务指令 > ").strip()
            except EOFError:
                state["quit"] = True
                break
            except Exception:
                break
            if line:
                cmd_q.put(line)

    def _exec_move_sync(q_target_deg: List[float], speed: float, gripper: Optional[float] = None) -> bool:
        g_val = float(state["gripper"] if gripper is None else gripper)
        if args.dry_run or ctrl is None:
            dry_q_deg[:] = list(q_target_deg)
            state["gripper"] = g_val
            return True
        done = threading.Event()
        ok_box = {"ok": False}

        def _task(_robot, c):
            try:
                c._execute_firmware_move(q_target_deg, gripper=g_val, speed=speed, wait_done=True)
                ok_box["ok"] = True
            except Exception as exc:
                print(f"  [运动异常] {exc}", flush=True)
            finally:
                done.set()

        ctrl.run_custom_task(_task)
        while not done.is_set() and not state["quit"]:
            done.wait(timeout=0.1)
        if ok_box["ok"]:
            state["gripper"] = g_val
        return ok_box["ok"]

    def _exec_gripper_only(gripper_val: float) -> bool:
        g_val = float(np.clip(gripper_val, 0.0, 1000.0))
        if args.dry_run or ctrl is None:
            state["gripper"] = g_val
            return True
        done = threading.Event()
        ctrl.send_joint_target(joints_deg=None, gripper=g_val, speed=18.0, wait_done=True, on_done=lambda _ok: done.set())
        while not done.is_set() and not state["quit"]:
            done.wait(timeout=0.1)
        state["gripper"] = g_val
        return True

    def _pick_candidate(cands: List[GraspCandidate], tgt: str, near_xy: Optional[tuple] = None) -> Optional[GraspCandidate]:
        matched = [c for c in cands if c.class_name == tgt]
        feasible = [c for c in matched if c.is_feasible]
        pool = feasible if feasible else matched
        if not pool:
            return None
        if near_xy is not None:
            # Look-Again 近距精瞄优先匹配离初定位最近的同类别物体（防止多物跳选）
            nx, ny = near_xy
            close_pool = [c for c in pool if np.hypot(c.x_m - nx, c.y_m - ny) <= 0.08]
            if close_pool:
                close_pool.sort(key=lambda c: np.hypot(c.x_m - nx, c.y_m - ny))
                return close_pool[0]
        return pool[0]

    def _print_depth_chain(tag: str, c: GraspCandidate, target_z_m: float) -> None:
        obj_h_mm = (c.z_top_m - z_table_m) * 1000.0
        margin_mm = (target_z_m - z_floor_m) * 1000.0
        print(
            f"  [{tag}] {c.class_name} (conf={c.confidence:.2f}) | "
            f"XY=({c.x_m*1000:.1f}, {c.y_m*1000:.1f})mm | 宽={c.width_mm:.1f}mm yaw={np.rad2deg(c.yaw_rad):.1f}°\n"
            f"    深度链路: 桌面 z_table={z_table_m*1000:+.1f}mm -> 物体顶高 z_top={c.z_top_m*1000:+.1f}mm "
            f"(实测厚度={obj_h_mm:.1f}mm) -> 目标Z={target_z_m*1000:+.1f}mm | "
            f"预夹腰高 z_grasp={c.z_grasp_m*1000:+.1f}mm | 安全底线={z_floor_m*1000:+.1f}mm (余量 {margin_mm:+.1f}mm)",
            flush=True,
        )

    def _cmd_worker() -> None:
        while not state["quit"]:
            try:
                raw_cmd = cmd_q.get(timeout=0.1)
            except queue.Empty:
                continue

            low = raw_cmd.strip().lower()
            parts = low.split()

            if low in ("q", "quit", "exit"):
                state["banner"] = "EXITING (SAFE PARK)..."
                state["quit"] = True
                break

            if low in ("stop", "estop", "急停"):
                if ctrl is not None:
                    ctrl.cancel_motion()
                state["banner"] = "STOPPED BY USER"
                print("  ✓ 已下发停止指令！", flush=True)
                continue

            if low in ("help", "?"):
                print_help(state["hover_cm"], args.dry_run, state["refine"])
                continue

            if parts[0] in ("h", "height") and len(parts) >= 2:
                try:
                    val = float(parts[1])
                    state["hover_cm"] = float(np.clip(val, 1.0, 20.0))
                    print(f"  ✓ 悬停高度已设为物体顶面上方 {state['hover_cm']:.1f} cm（硬安全底线仍按 {z_floor_m*1000:.0f} mm 保护）", flush=True)
                except Exception:
                    print("  ! 格式示例: h 5", flush=True)
                continue

            if parts[0] == "refine" and len(parts) >= 2:
                state["refine"] = parts[1] in ("on", "1", "true")
                print(f"  ✓ Look-Again 14cm 二次精瞄已切换为: {'ON' if state['refine'] else 'OFF'}", flush=True)
                continue

            if low in ("open", "张爪"):
                state["banner"] = "OPENING GRIPPER..."
                _exec_gripper_only(950.0)
                state["banner"] = "GRIPPER OPEN (950)"
                print("  ✓ 夹爪已张开 (950)。", flush=True)
                continue

            if parts[0] in ("close", "合爪", "夹紧"):
                g_tgt = 220.0
                if len(parts) >= 2:
                    try:
                        g_tgt = float(parts[1])
                    except Exception:
                        pass
                state["banner"] = f"CLOSING GRIPPER ({g_tgt:.0f})..."
                _exec_gripper_only(g_tgt)
                state["banner"] = f"GRIPPER CLOSED ({g_tgt:.0f})"
                print(f"  ✓ 夹爪已轻柔闭合至 {g_tgt:.0f}（关节已锁存防下坠；提示：不要长时间硬夹硬物以防电机过热，验收后输入 lift 或 open）。", flush=True)
                continue

            if low in ("touch", "预夹", "贴近"):
                c: Optional[GraspCandidate] = state.get("last_cand")
                if c is None:
                    print("  ! 请先输入目标名（如 stone / block）完成定位悬停，再输入 touch 下探预夹！", flush=True)
                    continue
                z_touch = max(c.z_grasp_m, z_floor_m)
                T_touch = build_topdown_tool0_pose(c.x_m, c.y_m, z_touch, c.yaw_rad)
                ok_tk, q_tk, msg_tk = solve_hover_ik(rm_tool0, T_touch, np.deg2rad(get_current_q_deg()), safety, fk_m, fk_d)
                if not ok_tk or q_tk is None:
                    print(f"  ✗ 预夹高度 Z={z_touch*1000:.1f}mm IK/安全拦截: {msg_tk}", flush=True)
                    continue
                _print_depth_chain("TOUCH 预夹下探", c, z_touch)
                if args.dry_run:
                    print(f"  ✓ [DRY-RUN] {msg_tk} | 关节={q_tk}", flush=True)
                    continue
                state["banner"] = f"TOUCHING [{c.class_name}] Z={z_touch*1000:.0f}mm..."
                _exec_move_sync(q_tk, max(8.0, move_speed * 0.55), gripper=950.0)
                state["banner"] = f"AT GRASP Z ({z_touch*1000:.0f}mm) - TYPE close/open"
                print("  ✓ 已保持张爪慢降至物体腰部预夹高度！确认两指居中后可输入 `close` 试夹，或 `lift`/`scan` 撤回。", flush=True)
                continue

            if low in ("lift", "抬起"):
                c = state.get("last_cand")
                if c is None:
                    print("  >>> 未记录上次目标，改为平滑抬回观察位...", flush=True)
                    _exec_move_sync(OBS_JOINTS_DEG, move_speed)
                    continue
                z_lift = max(c.z_top_m + 0.14, z_table_m + 0.16)
                T_lift = build_topdown_tool0_pose(c.x_m, c.y_m, z_lift, c.yaw_rad)
                ok_lf, q_lf, msg_lf = solve_hover_ik(rm_tool0, T_lift, np.deg2rad(get_current_q_deg()), safety, fk_m, fk_d)
                if not ok_lf or q_lf is None:
                    print(f"  ! 垂直抬升 IK 失败 ({msg_lf})，平滑返回高空观察位...", flush=True)
                    _exec_move_sync(OBS_JOINTS_DEG, move_speed)
                    continue
                state["banner"] = f"LIFTING TO Z={z_lift*1000:.0f}mm..."
                _exec_move_sync(q_lf, max(10.0, move_speed * 0.75))
                state["banner"] = f"LIFTED Z={z_lift*1000:.0f}mm"
                print(f"  ✓ 已垂直抬升至 Z={z_lift*1000:.1f}mm！", flush=True)
                continue

            if low in ("scan", "home", "回观察位", "观察位"):
                state["target"] = "SCAN"
                state["banner"] = "MOVING TO SCAN POSE..."
                print("  >>> 正在平滑返回高空观察位...", flush=True)
                _exec_move_sync(OBS_JOINTS_DEG, move_speed)
                state["banner"] = "AT SCAN POSE"
                print("  ✓ 已回到高空观察位。", flush=True)
                continue

            # === 目标悬停指令 (block / pen / cap / stone) ===
            tgt = normalize_target_name(raw_cmd)
            if tgt not in ("block", "pen", "cap", "stone"):
                print(f"  ! 未识别指令 '{raw_cmd}'（输入 help 查看全部指令）", flush=True)
                continue

            state["target"] = tgt
            cur_l6 = get_current_link6_T()
            if cur_l6[2, 3] < 0.23 and not args.dry_run:
                state["banner"] = f"LIFTING TO SCAN FOR [{tgt}]..."
                print(f"  >>> 当前位置较低 (Z={cur_l6[2,3]*1000:.0f}mm)，先平滑抬回高空观察全桌...", flush=True)
                _exec_move_sync(OBS_JOINTS_DEG, move_speed, gripper=950.0)
                time.sleep(0.35)

            state["banner"] = f"LOOK-1 DETECTING [{tgt}]..."
            cands1 = hub.wait_fresh_candidates(timeout_s=2.0)
            c1 = _pick_candidate(cands1, tgt)
            if c1 is None:
                print(f"  ✗ 视野未检出 '{tgt}'（当前仅看到: {[x.class_name for x in cands1]}）。", flush=True)
                state["banner"] = f"NOT FOUND: {tgt}"
                continue

            hover_z1 = max(c1.z_top_m + state["hover_cm"] / 100.0, z_floor_m)
            _print_depth_chain("Look-1 高空初定位", c1, hover_z1)

            final_c = c1
            # === 两段式 Look-Again (14 cm 近距二次精瞄) ===
            look_again_z = max(c1.z_top_m + 0.14, z_table_m + 0.15)
            if state["refine"] and not args.dry_run:
                T_la = build_topdown_tool0_pose(c1.x_m, c1.y_m, look_again_z, c1.yaw_rad)
                ok_la, q_la, msg_la = solve_hover_ik(rm_tool0, T_la, np.deg2rad(get_current_q_deg()), safety, fk_m, fk_d)
                if ok_la and q_la is not None and not state["quit"]:
                    state["banner"] = f"LOOK-AGAIN HOVER ({look_again_z*1000:.0f}mm)..."
                    print(f"  >>> [1/2] 飞至正上方 14cm 悬停二次精瞄 (Z={look_again_z*1000:.0f}mm)...", flush=True)
                    _exec_move_sync(q_la, move_speed, gripper=950.0)
                    time.sleep(0.40)

                    cands2 = hub.wait_fresh_candidates(timeout_s=1.8)
                    c2 = _pick_candidate(cands2, tgt, near_xy=(c1.x_m, c1.y_m))
                    if c2 is not None:
                        dx = (c2.x_m - c1.x_m) * 1000.0
                        dy = (c2.y_m - c1.y_m) * 1000.0
                        dz = (c2.z_top_m - c1.z_top_m) * 1000.0
                        dyaw = np.rad2deg(c2.yaw_rad - c1.yaw_rad)
                        print(
                            f"  ✓ [Look-2 近距精修成功] ΔX={dx:+.1f}mm, ΔY={dy:+.1f}mm, ΔZ_top={dz:+.1f}mm, ΔYaw={dyaw:+.1f}°",
                            flush=True,
                        )
                        final_c = c2
                    else:
                        print("  ! 近距精瞄画面中物体部分出框，沿用 Look-1 高空精准坐标继续下降。", flush=True)
                else:
                    print(f"  ! 14cm 过点 IK 跳过 ({msg_la})，直接规划目标悬停位。", flush=True)

            final_hover_z = max(final_c.z_top_m + state["hover_cm"] / 100.0, z_floor_m)
            T_final = build_topdown_tool0_pose(final_c.x_m, final_c.y_m, final_hover_z, final_c.yaw_rad)
            ok_f, q_f, msg_f = solve_hover_ik(rm_tool0, T_final, np.deg2rad(get_current_q_deg()), safety, fk_m, fk_d)
            if not ok_f or q_f is None:
                print(f"  ✗ [{tgt}] 最终悬停位 (Z={final_hover_z*1000:.1f}mm) IK/安全拦截: {msg_f}", flush=True)
                state["banner"] = f"IK BLOCKED: {tgt}"
                continue

            state["last_cand"] = final_c
            if args.dry_run:
                print(f"  ✓ [DRY-RUN] {msg_f} | 目标关节={q_f}（未移动真机）", flush=True)
                state["banner"] = f"DRY-RUN OK: {tgt}"
                continue

            if not state["quit"]:
                state["banner"] = f"DESCENDING TO [{tgt}] (+{state['hover_cm']:.0f}cm)..."
                print(f"  >>> [2/2] 垂直慢速降至 [{tgt}] 顶面上方 {state['hover_cm']:.1f} cm (Z={final_hover_z*1000:.1f}mm)...", flush=True)
                _exec_move_sync(q_f, max(10.0, move_speed * 0.65), gripper=950.0)
                state["banner"] = f"HOVER [{tgt}] +{state['hover_cm']:.0f}cm (touch/close/scan)"
                print(
                    f"  ✓ 已精准悬停在 [{tgt}] 正上方 {state['hover_cm']:.1f} cm！"
                    "（可输入 `touch` 下探预夹高度核对两指，或 `h 2` 再调低，或输入下一个目标）",
                    flush=True,
                )

    print_help(state["hover_cm"], args.dry_run, state["refine"])
    threading.Thread(target=_stdin_loop, daemon=True, name="stdin_cmd").start()
    threading.Thread(target=_cmd_worker, daemon=True, name="cmd_worker").start()

    win = "Live D405 Vision Hover & Trial-Grasp Console V2 (Esc=E-Stop)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    try:
        while not state["quit"]:
            vis = hub.get_render_frame(state["banner"], state["target"], state["hover_cm"], state["refine"])
            if vis is not None:
                cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            key = cv2.waitKey(30) & 0xFF
            if key == 27:
                if ctrl is not None:
                    ctrl.cancel_motion()
                state["banner"] = "E-STOP (ESC PRESSED)"
                print("\n  ! 画面按 Esc 触发急停！", flush=True)
            elif key == ord("q"):
                state["quit"] = True
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                state["quit"] = True
                break
    finally:
        state["quit"] = True
        hub.stop()
        cv2.destroyAllWindows()
        if ctrl is not None:
            print("\n正在安全松爪、平滑停泊并断开 COM9...", flush=True)
            if state["gripper"] < 600.0:
                try:
                    _exec_gripper_only(950.0)
                except Exception:
                    pass
            ctrl.disconnect(park_first=True)
            print("✓ 已安全停泊并退出。", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
