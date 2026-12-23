"""
predictors.template_predictor — 自定义 6-DoF 抓取姿态预测器接入模板（复制修改即插即用）

演示如何接入你未来的 6-DoF 抓取项目（例如：
    - 基于点云法向量的倾斜抓取；
    - GraspNet / AnyGrasp / Contact-GraspNet 神经网络推理；
    - 针对特定物体几何（杯柄、竖放瓶身、薄片）的专用姿态规则）：

接入步骤：
    1. 复制本文件为 `my_6dof_predictor.py`（或放在任意其他项目路径下）；
    2. 继承 `BaseGraspPredictor`，在 `predict(obs)` 中返回按质量排序的 `List[GraspPose6D]`；
       - 可直接调用 `make_grasp_pose_from_axes(pos_m, approach_axis, closing_axis)` 保证旋转矩阵严格合法；
       - 若你的算法直接吃 RGB-D 点云不需要上游 YOLO 检测，把 `requires_detections = False` 即可！
    3. 在 `configs/grasp_deploy_config.yaml` 中把 `default_predictor` 改为
       `"predictors.my_6dof_predictor:My6DofPredictor"`（或启动时传 `--predictor`，或终端输 `predictor use ...`）。
"""

from __future__ import annotations

from typing import Any, List

import numpy as np

from predictors.base import (
    BaseGraspPredictor,
    GraspObservation,
    GraspPose6D,
    make_grasp_pose_from_axes,
)


class ExampleTilted6DofPredictor(BaseGraspPredictor):
    """示例：演示如何构造带表面法向/倾斜接近角的 6-DoF 抓取姿态候选。"""

    requires_detections = True

    def __init__(self, tilt_deg: float = 15.0, name: str = "example_tilted_6dof", **_kw: Any) -> None:
        super().__init__(name=name)
        self.tilt_deg = float(tilt_deg)

    def predict(self, obs: GraspObservation) -> List[GraspPose6D]:
        # 这里仅演示如何把“位置 + 接近方向(如表面法向反方向) + 闭合方向”组装成标准 GraspPose6D：
        # 实际开发时，在此读取 obs.depth_m / obs.rgb / obs.intrinsics / obs.T_base_link6 / obs.detections
        # 计算每个物体的 3D 接触点与表面法向即可。
        _ = obs
        tilt_rad = np.deg2rad(self.tilt_deg)
        approach = [float(np.sin(tilt_rad)), 0.0, float(-np.cos(tilt_rad))]
        closing = [0.0, 1.0, 0.0]
        T_gc = make_grasp_pose_from_axes(
            position_m=[0.28, 0.0, 0.04],
            approach_axis=approach,
            closing_axis=closing,
        )
        return [
            GraspPose6D(
                T_base_grasp=T_gc,
                width_mm=30.0,
                score=0.90,
                class_name="object",
                confidence=0.90,
                pre_grasp_dist_m=0.07,
                z_top_m=0.055,
                is_feasible=True,
                extras={"approach_tilt_deg": self.tilt_deg},
            )
        ]
