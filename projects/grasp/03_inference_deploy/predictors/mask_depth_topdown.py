"""
predictors.mask_depth_topdown — 默认内置 2D Mask + D405 对齐深度 俯抓姿态预测器

特点：
    - 复用经实测验证的 `estimate_grasp_from_mask` 几何管线（腐蚀去边缘飞点 -> 基座系点云 -> XY minAreaRect 窄边）；
    - 自动将结果封装为标准 6-DoF `GraspPose6D`（approach = [0, 0, -1]，closing = [cos(yaw), sin(yaw), 0]）；
    - 若上游识别模型只输出 2D 框（`det.mask is None`），自动生成内缩椭圆回退掩码，无缝兼容框检测模型！
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Dict, List

import cv2
import numpy as np

from predictors.base import (
    BaseGraspPredictor,
    GraspObservation,
    GraspPose6D,
    GraspPredictorRegistry,
    make_grasp_pose_from_axes,
)

# 确保可直接复用 scripts/grasp_pose_estimator.py 中的几何内核
_SCRIPTS_DIR = str(Path(__file__).resolve().parent.parent / "scripts")
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

from grasp_pose_estimator import estimate_grasp_from_mask  # noqa: E402


def _fallback_mask_from_bbox(bbox_xyxy: List[int], shape_hw: tuple[int, int]) -> np.ndarray:
    """当上游模型未输出像素掩码（仅输出检测框）时，构造内缩 15% 的椭圆区域作为物体核心掩码。"""
    h, w = int(shape_hw[0]), int(shape_hw[1])
    mask = np.zeros((h, w), dtype=np.uint8)
    x1, y1, x2, y2 = [int(v) for v in bbox_xyxy]
    cx = (x1 + x2) // 2
    cy = (y1 + y2) // 2
    rx = max(2, int(round((x2 - x1) * 0.35)))
    ry = max(2, int(round((y2 - y1) * 0.35)))
    cv2.ellipse(mask, (cx, cy), (rx, ry), 0.0, 0.0, 360.0, 1, -1)
    return mask


@GraspPredictorRegistry.register("mask_depth_topdown")
class MaskDepthTopDownPredictor(BaseGraspPredictor):
    """内置默认抓取预测器：实例掩码 + D405 深度 -> 垂直俯抓 6-DoF 位姿。"""

    requires_detections = True

    def __init__(
        self,
        name: str = "mask_depth_topdown",
        pre_grasp_dist_m: float = 0.07,
        relax_width_for_hover: bool = True,
        **_kw: Any,
    ) -> None:
        super().__init__(name=name)
        self.pre_grasp_dist_m = float(pre_grasp_dist_m)
        self.relax_width_for_hover = bool(relax_width_for_hover)

    def predict(self, obs: GraspObservation) -> List[GraspPose6D]:
        geom: Dict[str, Any] = dict(obs.geom_cfg or {})
        if self.relax_width_for_hover:
            geom["max_grasp_width_mm"] = max(200.0, float(geom.get("max_grasp_width_mm", 68.0)))
            geom["min_grasp_width_mm"] = min(3.0, float(geom.get("min_grasp_width_mm", 5.0)))

        h, w = obs.depth_m.shape[:2]
        out: List[GraspPose6D] = []
        for idx, det in enumerate(obs.detections):
            if obs.target_class and det.class_name.lower() != obs.target_class.lower():
                continue

            mask_use = det.mask
            if mask_use is None:
                mask_use = _fallback_mask_from_bbox(det.bbox_xyxy, (h, w))
            elif mask_use.shape[:2] != (h, w):
                mask_use = cv2.resize(mask_use.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST)

            cand = estimate_grasp_from_mask(
                mask=mask_use,
                depth_m=obs.depth_m,
                intr=obs.intrinsics,
                T_base_link6=obs.T_base_link6,
                calib_ctx=obs.calib_ctx,
                geom_cfg=geom,
                class_name=det.class_name,
                confidence=det.confidence,
            )

            # 组装标准 6-DoF grasp_center 位姿（与 build_topdown_tool0_pose 严格等价）
            T_gc = make_grasp_pose_from_axes(
                position_m=[cand.x_m, cand.y_m, cand.z_grasp_m],
                approach_axis=[0.0, 0.0, -1.0],
                closing_axis=[float(np.cos(cand.yaw_rad)), float(np.sin(cand.yaw_rad)), 0.0],
            )
            out.append(
                GraspPose6D(
                    T_base_grasp=T_gc,
                    width_mm=float(cand.width_mm),
                    score=float(cand.confidence),
                    class_name=str(cand.class_name),
                    confidence=float(cand.confidence),
                    pre_grasp_dist_m=float(geom.get("pre_grasp_clearance_m", self.pre_grasp_dist_m)),
                    z_top_m=float(cand.z_top_m),
                    length_mm=float(cand.length_mm),
                    n_points=int(cand.n_points),
                    is_feasible=bool(cand.is_feasible),
                    reject_reason=str(cand.reject_reason),
                    detection_index=idx,
                    extras={
                        "mode": "topdown_4dof",
                        "surface_normal_base": [0.0, 0.0, 1.0],
                    },
                )
            )
        return out
