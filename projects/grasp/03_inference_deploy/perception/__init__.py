"""
perception — 可插拔视觉识别模块包

导入本包时自动注册内置识别适配器（当前内置 `yolo_seg_onnx`）。
"""

from perception.base import (
    BasePerceptionModel,
    DetectionResult,
    PerceptionProfile,
    PerceptionRegistry,
)
from perception.loader import PerceptionManager
from perception.yolo_seg_onnx import YoloSegOnnxPerception

__all__ = [
    "BasePerceptionModel",
    "DetectionResult",
    "PerceptionManager",
    "PerceptionProfile",
    "PerceptionRegistry",
    "YoloSegOnnxPerception",
]
