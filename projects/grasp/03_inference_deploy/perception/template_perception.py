"""
perception.template_perception — 自定义视觉识别模型接入模板（复制修改即插即用）

如何接入你未来训练的新检测/分割/开放词汇模型（例如新 YOLO 权重、RT-DETR、GroundingDINO、SAM2 等）：
    方式 A（最简单，推荐用于 YOLO-Seg ONNX）：
        直接把导出的 `my_task.onnx` + `my_task_meta.json` 放进
        `C:\\Robotic\\projects\\grasp\\03_inference_deploy\\models\\` 目录，
        程序会自动发现并允许启动前或终端 `model use my_task` 一键切换，一行代码都不用写！

    方式 B（自定义 Python 推理逻辑 / 非 YOLO 模型）：
        1. 复制本文件为 `my_custom_detector.py`，实现 `predict()` 返回 `List[DetectionResult]`；
        2. 在 `configs/perception_profiles.yaml` 中新增一条配置：
           ```yaml
           models:
             my_custom_v1:
               adapter: "perception.my_custom_detector:MyCustomPerception"
               description: "自定义检测器示例"
               params:
                 conf_threshold: 0.35
           ```
        3. 启动时选 `my_custom_v1` 或在控制台输入 `model use my_custom_v1` 即可无缝切换！
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

import numpy as np

from perception.base import BasePerceptionModel, DetectionResult


class ExampleCustomPerception(BasePerceptionModel):
    """演示最小可运行自定义识别器（按颜色/自定义规则检测示例，仅作开发参考）。"""

    def __init__(
        self,
        name: str = "example_custom",
        conf_threshold: float = 0.5,
        class_aliases: Optional[Dict[str, str]] = None,
        **_kw: Any,
    ) -> None:
        super().__init__(name=name, conf_threshold=conf_threshold, class_aliases=class_aliases)
        # 声明本模型可识别的标准类别名（控制台将自动识别这些指令词！）
        self.class_names = ["target_obj"]

    def predict(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray] = None,
        intrinsics: Optional[Dict[str, Any]] = None,
    ) -> List[DetectionResult]:
        # 在此接入你的任意模型推理代码（返回 DetectionResult 列表即可）：
        # mask 为 (H, W) uint8 二值图（如果模型只出 bbox，也可填 None，默认预测器会自动用 bbox 中心深度回退）
        _ = (rgb, depth_m, intrinsics)
        return []
