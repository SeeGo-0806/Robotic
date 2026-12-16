"""
03b_grasp_onnx_preview_plugin.py — 目标抓取 Stage 5：上位机联动 YOLO11-Seg (ONNX) + 3D 抓取位姿实时预览插件
• Stage 4 训练导出 best.onnx 后，在上位机下拉选中本插件（或点🔄热重载）即可零冲突实时预览分割掩码！
• 自动加载 workbench_sim2real.yaml (4.03mm 手眼外参) + grasp_pose_estimator.py，实时换算基座 3D 抓取中心、宽度和 J6 旋转角。
• 严格只读预览：不会擅自发运动指令，方便你移动机械臂核对各个角度下的 3D 坐标与可抓性校验。
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import yaml

DEPLOY_SCRIPTS_DIR = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\scripts")
DEPLOY_CFG_PATH = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\configs\grasp_deploy_config.yaml")

if str(DEPLOY_SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(DEPLOY_SCRIPTS_DIR))

from grasp_pose_estimator import estimate_grasp_from_mask, load_calibration_context
from run_grasp_pipeline import Yolo11SegOnnxRunner, draw_candidates


class GraspOnnxPreviewPlugin:
    """Studio V4 外部视觉插件（Stage 5 ONNX 分割 + 3D 抓取位姿实时叠加预览）。"""

    name = "03b_grasp_onnx_preview"

    def __init__(self, cfg_path: Path = DEPLOY_CFG_PATH) -> None:
        self.cfg_path = Path(cfg_path)
        self.cfg = yaml.safe_load(self.cfg_path.read_text(encoding="utf-8")) if self.cfg_path.exists() else {}
        self.geom_cfg = self.cfg.get("grasp_geometry", {}) or {}
        self.vm_cfg = self.cfg.get("vision_model", {}) or {}
        self.calib_ctx = load_calibration_context()

        self.onnx_path = Path(str(self.vm_cfg.get("onnx_path", "")))
        self.meta_path = Path(str(self.vm_cfg.get("meta_path", "")))
        self.runner: Optional[Yolo11SegOnnxRunner] = None
        self.load_error = ""

        if self.onnx_path.exists():
            try:
                self.runner = Yolo11SegOnnxRunner(
                    onnx_path=self.onnx_path,
                    meta_path=self.meta_path if self.meta_path.exists() else None,
                    conf_th=float(self.vm_cfg.get("conf_threshold", 0.45)),
                    iou_th=float(self.vm_cfg.get("iou_threshold", 0.45)),
                )
            except Exception as exc:
                self.load_error = f"ONNX 加载失败: {exc}"
        else:
            self.load_error = f"尚未找到模型权重 {self.onnx_path.name}（请先完成 Stage 1~4 训练导出后点热重载）"

    def process_frame(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        intr: Dict[str, Any],
        robot_state: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, str, Dict[str, Any]]:
        vis = rgb.copy()
        h, w = vis.shape[:2]

        if self.runner is None:
            cv2.rectangle(vis, (0, h - 38), (w, h), (24, 24, 32), -1)
            cv2.putText(
                vis,
                f"Waiting Stage 4 ONNX: {self.onnx_path.name}",
                (10, h - 12),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (255, 200, 90),
                1,
                cv2.LINE_AA,
            )
            return vis, self.load_error, {"model_ready": False}

        if depth_m is None or robot_state is None or "T_base_link6" not in robot_state:
            return vis, "等待 D405 深度帧与机械臂 link6 位姿...", {"model_ready": True, "detected": 0}

        T_base_link6 = np.asarray(robot_state["T_base_link6"], dtype=np.float64)
        dets = self.runner.predict(rgb)
        if not dets:
            return vis, "ONNX 推理正常：当前视野未检出目标物体", {"model_ready": True, "detected": 0}

        cands = [
            estimate_grasp_from_mask(
                d["mask"],
                depth_m,
                intr,
                T_base_link6,
                self.calib_ctx,
                self.geom_cfg,
                class_name=d["class_name"],
                confidence=d["confidence"],
            )
            for d in dets
        ]
        vis = draw_candidates(rgb, dets, cands)
        best = next((c for c in cands if c.is_feasible), cands[0])
        status = (
            f"检出 {len(cands)} 目标 | 首选 {best.class_name} ({best.confidence:.2f}): "
            f"({best.x_m*1000:.1f}, {best.y_m*1000:.1f}, z_grasp={best.z_grasp_m*1000:.1f})mm | "
            f"宽={best.width_mm:.1f}mm yaw={np.rad2deg(best.yaw_rad):.1f}° | "
            f"{'可安全抓取' if best.is_feasible else '拦截: ' + best.reject_reason}"
        )
        metrics = {
            "model_ready": True,
            "detected": len(cands),
            "top_cls": best.class_name,
            "width_mm": round(best.width_mm, 1),
            "yaw_deg": round(float(np.rad2deg(best.yaw_rad)), 1),
            "feasible": best.is_feasible,
        }
        return vis, status, metrics


def create_plugin() -> GraspOnnxPreviewPlugin:
    return GraspOnnxPreviewPlugin()
