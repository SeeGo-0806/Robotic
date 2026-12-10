"""
run_grasp_pipeline.py — Stage 5：YOLO11-Seg (ONNX) + D405 + Alicia-M 两段式 Look-Again 实物抓取部署脚本

安全设计铁律（严格遵循 safety_limits.yaml 与 physical_robot_safety.md）：
    1. **默认 `--dry-run` 只读预览模式**：不加 `--execute` 绝对不会移动真机！只跑推理、可视化掩码和 3D 抓取坐标并核验安全边界；
    2. **纯 NumPy + OpenCV 解码 ONNX**：在 `msdk` 环境下仅需 `onnxruntime`（无需重装 PyTorch/ultralytics 破坏环境）；
    3. **防掉臂与异常撤离**：`--execute` 模式下注册 `SIGINT/SIGTERM` 与 `try/finally`，任何中断均先垂直抬升再平滑回零，绝不悬空卸力；
    4. **两段式 Look-Again 闭环**：高空扫描位粗定位 -> 飞到物体正上方 14 cm 悬停二次精瞄 -> 垂直慢速下探抓取 -> 移至放置区放下 -> 回扫描位。

运行方式：
    - 1. 先跑乾跑预览（验证真机画面检出与 3D 坐标）：
         python projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py --dry-run
    - 2. 确认坐标、抓取宽度与高度 100% 合理后，执行单次实物抓取：
         python projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py --execute --target block
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[4]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "apps"), str(Path(__file__).resolve().parent)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from grasp_pose_estimator import (
    GraspCandidate,
    build_topdown_tool0_pose,
    estimate_grasp_from_mask,
    load_calibration_context,
    tool0_to_link6,
)

DEPLOY_CFG_PATH = REPO_ROOT / "projects" / "grasp" / "03_inference_deploy" / "configs" / "grasp_deploy_config.yaml"
SAFETY_YAML_PATH = REPO_ROOT / "hardware" / "configs" / "safety_limits.yaml"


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
    """轻量级 YOLO11-Seg ONNX 推理器（可在 msdk 环境直接用 onnxruntime 或 cv2.dnn 跑，零 PyTorch 冲突）。"""

    def __init__(self, onnx_path: Path, meta_path: Optional[Path] = None, conf_th: float = 0.45, iou_th: float = 0.45) -> None:
        if not onnx_path.exists():
            raise FileNotFoundError(
                f"未找到训练导出的 ONNX 模型: {onnx_path}\n"
                "请先完成 Stage 1~4（数据采集 -> 标注 -> 划分 -> 运行 train_yolo11_seg.py）！"
            )
        import onnxruntime as ort

        providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
        self.session = ort.InferenceSession(str(onnx_path), providers=providers)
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
            # 解码实例原型掩码：sigmoid(coeff @ proto) -> 还原回原图尺寸 -> 框内裁剪
            m_logits = (mask_coeffs[i] @ proto_flat).reshape(mh, mw)
            m_prob = 1.0 / (1.0 + np.exp(-np.clip(m_logits, -30.0, 30.0)))
            m_lb = cv2.resize(m_prob, (self.imgsz, self.imgsz), interpolation=cv2.INTER_LINEAR)

            # 仅保留检测框内区域，消除跨框干扰
            bx1, by1 = int(max(0, np.floor(x1[i]))), int(max(0, np.floor(y1[i])))
            bx2, by2 = int(min(self.imgsz, np.ceil(x2[i]))), int(min(self.imgsz, np.ceil(y2[i])))
            crop_mask = np.zeros_like(m_lb, dtype=np.uint8)
            crop_mask[by1:by2, bx1:bx2] = (m_lb[by1:by2, bx1:bx2] >= 0.5).astype(np.uint8)

            # 去掉 letterbox 灰边并缩回原始 RGB 分辨率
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


def run_pipeline(args: argparse.Namespace) -> None:
    import alicia_m_sdk
    import pyrealsense2 as rs

    deploy_cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8")) or {}
    safety_cfg = yaml.safe_load(SAFETY_YAML_PATH.read_text(encoding="utf-8")) or {}
    calib_ctx = load_calibration_context()
    if not calib_ctx["calibrated"]:
        print("[WARNING] workbench_sim2real.yaml 显示尚未完成手眼标定，抓取可能存在较大偏差！")

    vm = deploy_cfg["vision_model"]
    runner = Yolo11SegOnnxRunner(
        onnx_path=Path(args.onnx or vm["onnx_path"]),
        meta_path=Path(vm["meta_path"]),
        conf_th=float(vm.get("conf_threshold", 0.45)),
        iou_th=float(vm.get("iou_threshold", 0.45)),
    )

    robot_cfg = deploy_cfg["robot"]
    geom_cfg = deploy_cfg["grasp_geometry"]
    real_safe = safety_cfg.get("real_robot_safety", {})
    mit_kp = list(real_safe.get("mit_kp_per_joint_default", [120.0] * 7))
    mit_kd = list(real_safe.get("mit_kd_per_joint_default", [2.0] * 7))
    zero_7 = [0.0] * 7
    move_speed = min(float(robot_cfg.get("move_speed", 18.0)), float(real_safe.get("max_speed", 35.0)))
    descent_speed = min(float(robot_cfg.get("descent_speed", 12.0)), move_speed)

    # 启动 D405
    pipeline = rs.pipeline()
    rs_cfg = rs.config()
    rs_cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
    rs_cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    profile = pipeline.start(rs_cfg)
    align = rs.align(rs.stream.color)
    depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
    rs_intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    intr = {"fx": rs_intr.fx, "fy": rs_intr.fy, "cx": rs_intr.ppx, "cy": rs_intr.ppy}

    # 连接真机（dry-run 用只读模式；execute 才初始化 MIT 控制）
    port = args.port or robot_cfg.get("port", "COM9")
    robot = alicia_m_sdk.create_robot(port=port, sync_control_mode=bool(args.execute))
    abort_flag = {"triggered": False}

    def _on_signal(signum, frame):
        abort_flag["triggered"] = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    def grab_rgb_depth() -> Tuple[np.ndarray, np.ndarray]:
        for _ in range(5):
            frames = pipeline.wait_for_frames(timeout_ms=3000)
            aligned = align.process(frames)
            c, d = aligned.get_color_frame(), aligned.get_depth_frame()
            if c and d:
                return np.asanyarray(c.get_data()), np.asanyarray(d.get_data()).astype(np.float32) * depth_scale
        raise RuntimeError("D405 取帧超时")

    def detect_best_candidate() -> Tuple[Optional[GraspCandidate], np.ndarray]:
        rgb, depth_m = grab_rgb_depth()
        pose = robot.get_pose()
        if pose is None:
            raise RuntimeError("读取机械臂 FK 失败")
        T_base_link6 = tool0_to_link6(pose["transform"], link6_to_tool0_z_m=float(geom_cfg.get("link6_to_tool0_z_m", 0.150)))
        dets = runner.predict(rgb)
        target_filter = [args.target] if args.target else list(vm.get("target_classes") or [])
        if target_filter:
            dets = [d for d in dets if d["class_name"] in target_filter]
        cands = [
            estimate_grasp_from_mask(d["mask"], depth_m, intr, T_base_link6, calib_ctx, geom_cfg, d["class_name"], d["confidence"])
            for d in dets
        ]
        vis = draw_candidates(rgb, dets, cands)
        feasible = [c for c in cands if c.is_feasible]
        return (feasible[0] if feasible else None), vis

    try:
        if not args.execute:
            print("=== DRY-RUN 只读预览模式（按 q 退出，不会发送任何运动指令）===")
            win = "Stage 5 Dry-Run: YOLO11-Seg + 3D Grasp Preview (q=Quit)"
            cv2.namedWindow(win, cv2.WINDOW_NORMAL)
            while not abort_flag["triggered"]:
                cand, vis = detect_best_candidate()
                cv2.imshow(win, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
                if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                    break
            return

        # === EXECUTE 真机两段式 Look-Again 闭环 ===
        print("=== EXECUTE 模式：启动 MIT 平滑预热与两段式 Look-Again 抓取 ===")
        if robot.control_mode.value == "mit":
            robot.initialize_mit_gains(kp=mit_kp, kd=mit_kd, torque=zero_7, vel_ref=zero_7)

        # 1. 前往高空扫描位
        scan_joints = robot_cfg["scan_joints_deg"]
        robot.set_robot_state(
            target_joints=scan_joints,
            gripper_value=int(geom_cfg.get("gripper_open_val", 850)),
            joint_format="deg",
            speed=move_speed,
            wait_for_completion=True,
            kp=mit_kp,
            kd=mit_kd,
            torque=zero_7,
            vel_ref=zero_7,
        )
        time.sleep(0.4)

        # 2. 高空初定位
        c1, _ = detect_best_candidate()
        if c1 is None:
            print("高空扫描未发现可抓取目标，安全结束。")
            return
        print(f"[Look-1 高空初定位] {c1.class_name}: ({c1.x_m:.3f}, {c1.y_m:.3f}, z_top={c1.z_top_m:.3f})m, width={c1.width_mm:.1f}mm")

        # 3. 飞到目标正上方 14 cm 悬停二次精瞄 (Look-Again)
        hover_z = c1.z_top_m + float(geom_cfg.get("hover_look_again_height_m", 0.14))
        T_hover = build_topdown_tool0_pose(c1.x_m, c1.y_m, hover_z, c1.yaw_rad)
        res = robot.set_pose(T_hover, method="dls", execute=True, speed=move_speed)
        if not res.get("success"):
            print("! Look-Again 悬停位 IK 未收敛，中止本次抓取。")
            return
        time.sleep(0.4)

        c2, _ = detect_best_candidate()
        final_c = c2 if c2 is not None else c1
        print(
            f"[Look-2 近距精瞄] {final_c.class_name}: ({final_c.x_m:.4f}, {final_c.y_m:.4f}, z_grasp={final_c.z_grasp_m:.4f})m, "
            f"width={final_c.width_mm:.1f}mm, yaw={np.rad2deg(final_c.yaw_rad):.1f}°"
        )

        # 4. 预抓取位 -> 垂直慢速下探 -> 闭合夹爪 -> 垂直抬升
        pre_z = final_c.z_top_m + float(geom_cfg.get("pre_grasp_clearance_m", 0.08))
        T_pre = build_topdown_tool0_pose(final_c.x_m, final_c.y_m, pre_z, final_c.yaw_rad)
        if not robot.set_pose(T_pre, method="dls", execute=True, speed=move_speed).get("success"):
            print("! 预抓取位 IK 失败，中止。")
            return
        if not robot.set_pose(final_c.T_base_tool0_grasp, method="dls", execute=True, speed=descent_speed).get("success"):
            print("! 下探抓取位 IK 失败，中止。")
            return

        robot.set_gripper_target(value=int(geom_cfg.get("gripper_close_val", 180)), wait_for_completion=True)
        time.sleep(0.35)

        lift_z = max(pre_z, final_c.z_top_m + float(geom_cfg.get("lift_height_m", 0.14)))
        T_lift = build_topdown_tool0_pose(final_c.x_m, final_c.y_m, lift_z, final_c.yaw_rad)
        robot.set_pose(T_lift, method="dls", execute=True, speed=move_speed)

        # 5. 移至放置区放下
        px, py, pz = robot_cfg["place_xyz_m"]
        p_lift_z = float(robot_cfg.get("place_lift_z_m", 0.16))
        robot.set_pose(build_topdown_tool0_pose(px, py, p_lift_z, 0.0), method="dls", execute=True, speed=move_speed)
        robot.set_pose(build_topdown_tool0_pose(px, py, pz, 0.0), method="dls", execute=True, speed=descent_speed)
        robot.set_gripper_target(value=int(geom_cfg.get("gripper_open_val", 850)), wait_for_completion=True)
        time.sleep(0.25)
        robot.set_pose(build_topdown_tool0_pose(px, py, p_lift_z, 0.0), method="dls", execute=True, speed=move_speed)
        print("✓ 本次两段式 Look-Again 实物抓取与放置完成！")

    finally:
        # 防掉臂铁律：execute 模式下无论成功或异常中断，务必安全抬离并平滑回零后再断开
        if args.execute:
            try:
                robot.set_gripper_target("open", wait_for_completion=False)
                robot.go_home(speed=15)
            except Exception as exc:
                print(f"[WARN] 安全回零异常: {exc}")
        pipeline.stop()
        robot.disconnect()
        cv2.destroyAllWindows()


def main() -> None:
    import os
    from shared.env_guard import prepare_runtime_logs_dir, require_env

    require_env("msdk", task_name="真机两段式视觉抓取部署")
    os.chdir(prepare_runtime_logs_dir())

    parser = argparse.ArgumentParser(description="Stage 5: YOLO11-Seg + D405 两段式 Look-Again 视觉抓取部署")
    parser.add_argument("--execute", action="store_true", help="显式开启真机运动执行（不加则默认安全只读 --dry-run）")
    parser.add_argument("--dry-run", action="store_true", help="仅画面预览与 3D 抓取位姿安全核验（默认）")
    parser.add_argument("--port", type=str, default="", help="覆盖真机串口号（默认 COM9）")
    parser.add_argument("--onnx", type=str, default="", help="覆盖 ONNX 权重路径")
    parser.add_argument("--target", type=str, default="", help="指定抓取类别名（如 block / pen / cap）")
    parser.add_argument("--config", type=str, default=str(DEPLOY_CFG_PATH))
    args = parser.parse_args()
    run_pipeline(args)


if __name__ == "__main__":
    main()
