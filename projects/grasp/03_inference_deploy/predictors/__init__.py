"""
predictors — 可插拔 6-DoF 抓取姿态预测模块包

导入本包时自动注册内置默认预测器 `mask_depth_topdown`。
"""

from predictors.base import (
    BaseGraspPredictor,
    GraspObservation,
    GraspPose6D,
    GraspPredictorRegistry,
    make_grasp_pose_from_axes,
)
from predictors.mask_depth_topdown import MaskDepthTopDownPredictor

__all__ = [
    "BaseGraspPredictor",
    "GraspObservation",
    "GraspPose6D",
    "GraspPredictorRegistry",
    "MaskDepthTopDownPredictor",
    "make_grasp_pose_from_axes",
]
