"""
hover_above_target.py — 指令驱动「视觉定位 → 夹爪平滑悬停至目标正上方」（不下探、不合爪）

用途：
    桌面放 1~2 个物体（block / pen / cap / stone），给定目标指令后：
    1. 用 D405 + 已训练的 YOLO11s-Seg (ONNX) 识别目标掩码；
    2. 结合已标定的 4.03 mm 手眼外参算出目标 3D 中心 (x, y, z_top) 与窄边角度 yaw；
    3. 计算目标正上方安全悬停姿态（默认物体顶面上方 8 cm，夹爪保持全张不闭合），
       经 RoboCore IK 与 SafetyGuard 碰撞/限位预检全部通过后，
       使用 V5.2 S 曲线柔顺驱动机械臂移至目标正上方悬停验收！

安全铁律：
    - 默认 `--dry-run` 只读预览与 IK 预检，绝不移动真机；必须显式加 `--execute` 才驱动运动；
    - 全程夹爪保持打开 (900)，不下探接触物体；
    - 完整 try/finally + SIGINT/SIGTERM 保护，结束或中断必平滑返回安全停泊姿再断开。

用法：
    # 1. 只读预演（不移动真机，验证识别 + 3D 坐标 + IK + 安全护栏）
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\hover_above_target.py --target pen

    # 2. 真机执行：将夹爪平滑移到指定目标正上方 8 cm 悬停 5 秒验收后安全回位
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\hover_above_target.py --target pen --execute --hold-sec 5
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROOT), str(ROOT / "apps"), str(Path(__file__).resolve().parent)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import prepare_runtime_logs_dir, require_env

if __name__ == "__main__":
    require_env("msdk", task_name="视觉指令悬停定位 (hover_above_target)")
    prepare_runtime_logs_dir()

from grasp_pose_estimator import (
    GraspCandidate,
    build_topdown_tool0_pose,
    estimate_grasp_from_mask,
    load_calibration_context,
    tool0_to_link6,
)
from run_grasp_pipeline import Yolo11SegOnnxRunner, draw_candidates

DEPLOY_CFG_PATH = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\configs\grasp_deploy_config.yaml")
LOGS_DIR = Path(r"C:\Robotic\runtime_logs")

# 支持中英文目标别名
TARGET_ALIASES = {
    "block": "block",
    "方块": "block",
    "积木": "block",
    "pen": "pen",
    "笔": "pen",
    "马克笔": "pen",
    "cap": "cap",
    "瓶盖": "cap",
    "盖子": "cap",
    "stone": "stone",
    "石头": "stone",
    "石块": "stone",
}


def normalize_target_name(raw: str) -> str:
    key = str(raw or "").strip().lower()
    return TARGET_ALIASES.get(key, key)


def capture_d405_frame(warmup_frames: int = 10) -> Tuple[np.ndarray, np.ndarray, Dict[str, Any]]:
    import pyrealsense2 as rs

    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    prof = pipe.start(cfg)
    align = rs.align(rs.stream.color)
    dscale = float(prof.get_device().first_depth_sensor().get_depth_scale())
    ri = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    intr = {"width": ri.width, "height": ri.height, "fx": ri.fx, "fy": ri.fy, "cx": ri.ppx, "cy": ri.ppy, "coeffs": list(ri.coeffs)}
    try:
        aligned = None
        for _ in range(max(1, warmup_frames)):
            frames = pipe.wait_for_frames(timeout_ms=3000)
            aligned = align.process(frames)
        assert aligned is not None
        rgb = np.asanyarray(aligned.get_color_frame().get_data())
        depth_m = np.asanyarray(aligned.get_depth_frame().get_data()).astype(np.float32) * dscale
        return rgb, depth_m, intr
    finally:
        pipe.stop()


def solve_hover_ik(
    robot_model: Any,
    T_target_tool0: np.ndarray,
    q_init_rad: np.ndarray,
    safety: Any,
    fk_model: Any,
    fk_data: Any,
    allow_180_symmetry: bool = True,
) -> Tuple[bool, Optional[List[float]], str]:
    """
    调用 RoboCore 逆解（多初值 + 平行两指夹爪 180° 对称角自动优选）并通过 SafetyGuard 碰撞与软限位预检。
    关键修复：两指平行夹爪绕末端 Z 轴旋转 180° 物理抓取完全等价，同时尝试 0° 与 +180° 分支，
    自动选择 J6 离当前角最近且不撞限位的解，彻底根治 J6=-159.9° 撞限位导致 IK 不收敛！
    """
    import robocore as rc
    from robocore.kinematics import inverse_kinematics
    from robocore.utils.backend import to_numpy

    try:
        if not getattr(solve_hover_ik, "_cpp_backend_set", False):
            rc.set_backend("cpp")
            setattr(solve_hover_ik, "_cpp_backend_set", True)
    except Exception:
        pass

    q_ref = np.asarray(q_init_rad, dtype=np.float64).ravel()[:6]
    # 构造 0° 与 +180° (绕末端 Z 轴翻面) 两个物理等价目标矩阵
    T_flip_z = np.diag([-1.0, -1.0, 1.0, 1.0])
    candidate_Ts = [T_target_tool0]
    if allow_180_symmetry:
        candidate_Ts.append(np.asarray(T_target_tool0, dtype=np.float64) @ T_flip_z)

    seeds = [
        q_ref,
        np.deg2rad([0.0, -55.0, -45.0, 0.0, -45.0, 0.0]),
        np.deg2rad([0.0, -85.0, -55.0, 0.0, -45.0, 0.0]),
        np.deg2rad([0.0, -70.0, -60.0, 0.0, -55.0, 0.0]),
    ]

    best_sol: Optional[Tuple[float, float, List[float]]] = None  # (cost, pos_err_mm, q_deg)
    best_fail_msg = "IK 未收敛"

    for T_cand in candidate_Ts:
        for seed in seeds:
            try:
                res = inverse_kinematics(robot_model, T_cand, q_initial=seed, method="dls")
            except TypeError:
                res = inverse_kinematics(robot_model, T_cand, q_init=seed, method="dls")
            if not res or not res.get("success"):
                continue
            q_sol = np.asarray(to_numpy(res["q"]), dtype=np.float64).ravel()[:6]
            pos_err_mm = float(res.get("pos_err", 0.0)) * 1000.0
            if pos_err_mm > 6.0:
                best_fail_msg = f"IK 位置误差偏大 ({pos_err_mm:.1f} mm)"
                continue
            rep = safety.check_fk_pose_safety(fk_model, fk_data, q_sol)
            if rep.blocked:
                best_fail_msg = f"安全护栏拦截: {rep.summary_text}"
                continue
            # 优先选离当前关节角最近（尤其是 J6 转动最小、远离软限位）的平滑分支
            joint_move_cost = float(np.linalg.norm((q_sol - q_ref) * np.array([1.2, 1.0, 1.0, 1.2, 1.0, 1.5])))
            q_deg = [round(float(x), 2) for x in np.rad2deg(q_sol)]
            if best_sol is None or joint_move_cost < best_sol[0]:
                best_sol = (joint_move_cost, pos_err_mm, q_deg)
            break  # 当前对称分支已找到有效解，继续比另一 180° 分支择优

    if best_sol is not None:
        _, err_mm, q_deg = best_sol
        return True, q_deg, f"IK 收敛 (误差 {err_mm:.2f} mm) 且安全预检通过"
    return False, None, best_fail_msg


def detect_target_in_scene(
    rgb: np.ndarray,
    depth_m: np.ndarray,
    intr: Dict[str, Any],
    T_base_link6: np.ndarray,
    runner: Yolo11SegOnnxRunner,
    calib_ctx: Dict[str, Any],
    geom_cfg: Dict[str, Any],
    target_name: str,
) -> Tuple[Optional[GraspCandidate], List[GraspCandidate], np.ndarray]:
    # 悬停定位阶段不限制物体宽度（只校验工作区与有效深度），放宽 max_grasp_width_mm=200
    hover_geom = dict(geom_cfg)
    hover_geom["max_grasp_width_mm"] = 200.0
    hover_geom["min_grasp_width_mm"] = 3.0

    dets = runner.predict(rgb)
    cands = [
        estimate_grasp_from_mask(
            d["mask"], depth_m, intr, T_base_link6, calib_ctx, hover_geom, d["class_name"], d["confidence"]
        )
        for d in dets
    ]
    vis = draw_candidates(rgb, dets, cands)

    matched = [c for c in cands if (not target_name or c.class_name == target_name)]
    feasible = [c for c in matched if c.is_feasible]
    chosen = feasible[0] if feasible else (matched[0] if matched else None)
    return chosen, cands, vis


def main() -> int:
    parser = argparse.ArgumentParser(description="指令驱动：识别目标并将夹爪平滑悬停到目标正上方")
    parser.add_argument("--target", type=str, default="", help="目标类别名（block/pen/cap/stone 或中文别名，留空选置信度最高）")
    parser.add_argument("--execute", action="store_true", help="显式开启真机运动（默认不加为安全只读 --dry-run）")
    parser.add_argument("--port", type=str, default="COM9", help="真机串口号")
    parser.add_argument("--hover-height-cm", type=float, default=8.0, help="悬停高度：物体顶面上方多少厘米（默认 8 cm）")
    parser.add_argument("--hold-sec", type=float, default=4.5, help="到达目标正上方后保持悬停供肉眼验收的秒数")
    parser.add_argument("--speed", type=float, default=18.0, help="真机运动速度（建议 12~22，安全上限 30）")
    parser.add_argument("--conf", type=float, default=0.30, help="ONNX 检测置信度阈值（默认 0.30 兼顾细长笔）")
    parser.add_argument("--park-after", action="store_true", help="悬停结束后回安全停泊位（默认返回高空观察位方便继续发下一条指令）")
    args = parser.parse_args()

    target_name = normalize_target_name(args.target)
    move_speed = float(np.clip(args.speed, 8.0, 28.0))
    hover_offset_m = max(0.05, float(args.hover_height_cm) / 100.0)

    deploy_cfg = yaml.safe_load(DEPLOY_CFG_PATH.read_text(encoding="utf-8")) or {}
    calib_ctx = load_calibration_context()
    geom_cfg = deploy_cfg["grasp_geometry"]
    vm = deploy_cfg["vision_model"]

    runner = Yolo11SegOnnxRunner(
        onnx_path=Path(vm["onnx_path"]),
        meta_path=Path(vm["meta_path"]),
        conf_th=float(args.conf),
        iou_th=float(vm.get("iou_threshold", 0.45)),
    )

    from robocore.modeling import RobotModel
    from studio.core.safety_guard import SafetyGuard
    from synriard import get_model_path

    safety = SafetyGuard.load()
    urdf_path = get_model_path("Alicia_M", version="v1_2", variant="follower", model_format="urdf")
    rm_tool0 = RobotModel(str(urdf_path), base_link="base_link", end_link="tool0")

    # === 1. DRY-RUN 模式：纯只读验证识别 + 3D 坐标 + IK + SafetyGuard ===
    if not args.execute:
        import alicia_m_sdk
        from studio.sim.scene_builder import build_workbench_model

        robot = alicia_m_sdk.create_robot(port=args.port, sync_control_mode=False)
        try:
            st = robot.get_robot_state("all")
            pose = robot.get_pose()
            q_cur_rad = np.asarray(st.angles[:6], dtype=np.float64)
            T_l6 = tool0_to_link6(pose["transform"])
        finally:
            robot.disconnect()

        rgb, depth_m, intr = capture_d405_frame()
        chosen, all_cands, vis = detect_target_in_scene(rgb, depth_m, intr, T_l6, runner, calib_ctx, geom_cfg, target_name)
        preview_p = LOGS_DIR / "hover_preview.png"
        ok_enc, buf = cv2.imencode(".png", cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
        if ok_enc:
            preview_p.write_bytes(buf.tobytes())

        print(f"\n=== DRY-RUN 预检（未移动真机）| 目标='{target_name or 'ANY'}' | 预览图: {preview_p} ===")
        for i, c in enumerate(all_cands, 1):
            print(f"  [{i}] {c.class_name:<6} conf={c.confidence:.2f} | xyz=({c.x_m*1000:.1f}, {c.y_m*1000:.1f}, z_top={c.z_top_m*1000:.1f})mm | w={c.width_mm:.1f}mm yaw={np.rad2deg(c.yaw_rad):.1f}°")
        if chosen is None:
            print(f"✗ 当前视野未检出目标 '{target_name}'！")
            return 1

        hover_z = max(chosen.z_top_m + hover_offset_m, calib_ctx["z_table_m"] + 0.085)
        T_hover = build_topdown_tool0_pose(chosen.x_m, chosen.y_m, hover_z, chosen.yaw_rad)
        fk_m, fk_d = build_workbench_model()
        ok_ik, q_hover_deg, ik_msg = solve_hover_ik(rm_tool0, T_hover, q_cur_rad, safety, fk_m, fk_d)
        print(
            f"选中目标: {chosen.class_name} ({chosen.confidence:.2f}) -> 目标悬停 grasp_center="
            f"({chosen.x_m*1000:.1f}, {chosen.y_m*1000:.1f}, {hover_z*1000:.1f})mm, yaw={np.rad2deg(chosen.yaw_rad):.1f}°"
        )
        print(f"IK & 安全预检: {'✓ ' + ik_msg if ok_ik else '✗ ' + ik_msg}")
        if ok_ik:
            print(f"目标 6 关节角 (deg): {q_hover_deg}")
            print("确认无误后，加上 `--execute` 即可让真机平滑移动到该目标正上方悬停！")
        return 0 if ok_ik else 1

    # === 2. EXECUTE 模式：使用 V5.2 RealRobotController 平滑移至目标正上方悬停 ===
    from studio.drivers.real_robot_worker import RealRobotController

    ctrl = RealRobotController(safety)
    abort_evt = threading.Event()

    def _on_sig(s, _f):
        abort_evt.set()
        ctrl.cancel_motion()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    ok_conn, msg_conn = ctrl.connect(port=args.port, version="auto", timeout_sec=12.0)
    if not ok_conn:
        print(f"[错误] 连接真机失败: {msg_conn}")
        return 1
    print(f"[连接成功] {msg_conn}", flush=True)

    done_evt = threading.Event()
    res_box: Dict[str, Any] = {"ok": False, "msg": ""}

    def _task(_robot, c: RealRobotController):
        try:
            c._ensure_fk()
            c.set_speed(move_speed, auto_schedule=True)

            # 1. 读取当前姿态；若太低 (< 22cm) 先平滑抬到高空观察位
            tel = c.get_telemetry()
            q_start_deg = list(tel.angles_deg[:6])
            obs_joints_deg = [0.0, -55.0, -45.0, 0.0, -45.0, 0.0]
            if tel.link6_pos[2] < 0.22:
                print(">>> 当前位置偏低，先平滑抬升至高空观察位...", flush=True)
                c._execute_firmware_move(obs_joints_deg, gripper=950.0, speed=move_speed, wait_done=True)
                time.sleep(0.4)
                tel = c.get_telemetry()
                q_start_deg = list(tel.angles_deg[:6])

            # 计算当前 link6 位姿
            from robocore.kinematics import forward_kinematics
            from robocore.utils.backend import to_numpy

            q_cur_rad = np.deg2rad(q_start_deg)
            T_cur_t0 = to_numpy(forward_kinematics(rm_tool0, q_cur_rad, return_end=True))
            T_cur_l6 = tool0_to_link6(T_cur_t0)

            # 2. D405 拍一帧并定位目标
            print(f">>> 正在用 D405 识别目标 '{target_name or 'ANY'}' ...", flush=True)
            rgb, depth_m, intr = capture_d405_frame()
            chosen, all_cands, vis = detect_target_in_scene(
                rgb, depth_m, intr, T_cur_l6, runner, calib_ctx, geom_cfg, target_name
            )
            ok_enc, buf = cv2.imencode(".png", cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            if ok_enc:
                (LOGS_DIR / "hover_before.png").write_bytes(buf.tobytes())

            if chosen is None:
                found_names = [x.class_name for x in all_cands]
                res_box["msg"] = f"视野中未找到 '{target_name}'（当前看到: {found_names}）"
                return

            hover_z = max(chosen.z_top_m + hover_offset_m, calib_ctx["z_table_m"] + 0.085)
            transit_z = max(hover_z + 0.06, 0.20)
            T_transit = build_topdown_tool0_pose(chosen.x_m, chosen.y_m, transit_z, chosen.yaw_rad)
            T_hover = build_topdown_tool0_pose(chosen.x_m, chosen.y_m, hover_z, chosen.yaw_rad)

            ok_t, q_transit_deg, msg_t = solve_hover_ik(rm_tool0, T_transit, q_cur_rad, safety, c._fk_model, c._fk_data)
            ok_h, q_hover_deg, msg_h = solve_hover_ik(
                rm_tool0, T_hover, np.deg2rad(q_transit_deg) if ok_t and q_transit_deg else q_cur_rad, safety, c._fk_model, c._fk_data
            )
            if not ok_h or q_hover_deg is None:
                res_box["msg"] = f"目标悬停位不可达或被安全护栏拦截: {msg_h}"
                return

            print(
                f">>> 锁定 [{chosen.class_name}] (conf={chosen.confidence:.2f}) | "
                f"中心=({chosen.x_m*1000:.1f}, {chosen.y_m*1000:.1f})mm, z_top={chosen.z_top_m*1000:.1f}mm -> "
                f"悬停高度={hover_z*1000:.1f}mm, yaw={np.rad2deg(chosen.yaw_rad):.1f}°",
                flush=True,
            )

            # 3. 两步平滑移动：先高空过点 -> 再垂直慢降到目标正上方悬停（夹爪全程保持张开 950）
            if ok_t and q_transit_deg is not None and not abort_evt.is_set():
                print(f">>> [1/2] 平滑飞往目标正上方高空过点 (Z={transit_z*1000:.0f}mm)...", flush=True)
                c._execute_firmware_move(q_transit_deg, gripper=950.0, speed=move_speed, wait_done=True)

            if not abort_evt.is_set():
                print(f">>> [2/2] 垂直慢速下降至目标正上方 {args.hover_height_cm:.1f} cm 悬停验收...", flush=True)
                c._execute_firmware_move(q_hover_deg, gripper=950.0, speed=max(10.0, move_speed * 0.7), wait_done=True)
                time.sleep(0.35)

                # 拍一张悬停正上方的近距实拍图留证
                try:
                    rgb2, _, _ = capture_d405_frame(warmup_frames=6)
                    ok2, buf2 = cv2.imencode(".png", cv2.cvtColor(rgb2, cv2.COLOR_RGB2BGR))
                    if ok2:
                        (LOGS_DIR / "hover_after.png").write_bytes(buf2.tobytes())
                except Exception:
                    pass

                print(f"✓ 已悬停在 [{chosen.class_name}] 正上方！保持 {args.hold_sec:.1f} 秒供验收...", flush=True)
                t_end = time.perf_counter() + max(0.5, float(args.hold_sec))
                while time.perf_counter() < t_end and not abort_evt.is_set():
                    time.sleep(0.1)

                # 4. 验收完先抬高回观察位（确保悬停结束后不悬空断力）
                if ok_t and q_transit_deg is not None:
                    c._execute_firmware_move(q_transit_deg, gripper=950.0, speed=move_speed, wait_done=True)
                if not args.park_after:
                    c._execute_firmware_move(obs_joints_deg, gripper=950.0, speed=move_speed, wait_done=True)

            res_box["ok"] = True
            res_box["msg"] = f"✓ 已完成 [{chosen.class_name}] 正上方 {args.hover_height_cm:.1f}cm 精准悬停验收！"
        except Exception as exc:
            res_box["msg"] = f"执行异常: {exc}"
        finally:
            done_evt.set()

    try:
        ctrl.run_custom_task(_task)
        while not done_evt.is_set():
            done_evt.wait(timeout=0.2)
        print(res_box["msg"], flush=True)
        return 0 if res_box["ok"] else 1
    finally:
        # 若指定 --park-after 或异常中断则停泊；正常回观察位时仍走安全停泊防止释放力矩掉臂
        ctrl.disconnect(park_first=True)
        print("已安全停泊并断开 COM9 连接。", flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
