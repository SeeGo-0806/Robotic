"""
perception.base — 可插拔视觉识别 / 目标检测与分割标准接口契约

设计原则：
    - 控制台、排序、安全区与机械臂抓取流程只消费标准 `DetectionResult` 与 `BasePerceptionModel`；
    - 更换训练好的新物体类别（例如换新 YOLO-Seg ONNX、GroundingDINO、SAM2、自定义检测器）时，
      只需放入 `models/` 目录或在 `configs/perception_profiles.yaml` 中注册，上层业务零改动！
"""

from __future__ import annotations

import importlib
import importlib.util
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Type

import numpy as np


@dataclass
class DetectionResult:
    """标准单目标视觉检出结果（与具体模型框架完全解耦）。"""

    class_id: int
    class_name: str
    confidence: float
    bbox_xyxy: List[int]                        # [x1, y1, x2, y2] (原图 RGB 像素坐标)
    mask: Optional[np.ndarray] = None           # (H, W) uint8 二值掩码 (0/1 或 0/255)，仅做框检测时可为 None
    extras: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "class_id": int(self.class_id),
            "class_name": str(self.class_name),
            "confidence": float(self.confidence),
            "bbox_xyxy": [int(v) for v in self.bbox_xyxy],
            "mask": self.mask,
            "extras": dict(self.extras),
        }


@dataclass
class PerceptionProfile:
    """单个可切换识别模型的描述档案（来自 YAML 注册或 models/ 自动扫描）。"""

    name: str
    adapter: str
    description: str = ""
    params: Dict[str, Any] = field(default_factory=dict)
    class_aliases: Dict[str, str] = field(default_factory=dict)
    source: str = "yaml"                        # "yaml" | "auto_scan" | "adhoc"


class BasePerceptionModel(ABC):
    """
    可插拔视觉识别模型统一基类。

    子类只需实现：
        - `predict(rgb, depth_m=None, intrinsics=None) -> List[DetectionResult]`
        - 维护 `self.class_names`（当前模型可识别的所有标准类别名）
    """

    def __init__(
        self,
        name: str = "custom_perception",
        conf_threshold: float = 0.35,
        class_aliases: Optional[Dict[str, str]] = None,
    ) -> None:
        self.name: str = str(name)
        self.conf_threshold: float = float(conf_threshold)
        self.class_names: List[str] = []
        self.class_aliases: Dict[str, str] = {
            str(k).strip().lower(): str(v).strip().lower()
            for k, v in (class_aliases or {}).items()
        }

    @abstractmethod
    def predict(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray] = None,
        intrinsics: Optional[Dict[str, Any]] = None,
    ) -> List[DetectionResult]:
        """输入当前 RGB 帧（及可选对齐深度与相机内参），返回按置信度降序排列的标准检出列表。"""

    def resolve_class_name(self, raw_name: str) -> str:
        """将用户输入（支持中文别名或大小写）映射为当前模型的标准类别名。"""
        key = str(raw_name or "").strip().lower()
        if not key:
            return ""
        if key in self.class_aliases:
            return self.class_aliases[key]
        for cname in self.class_names:
            if cname.lower() == key:
                return cname
        return key

    def supports_class(self, class_name: str) -> bool:
        """判断当前加载的识别模型是否包含该类别（若模型未声明固定词表则默认放行，兼容开放词汇模型）。"""
        if not self.class_names:
            return True
        low = str(class_name or "").strip().lower()
        return any(c.lower() == low for c in self.class_names)

    def metadata(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "adapter": self.__class__.__name__,
            "class_names": list(self.class_names),
            "conf_threshold": float(self.conf_threshold),
        }

    def close(self) -> None:
        """热切换或退出时的可选资源释放钩子。"""


class PerceptionRegistry:
    """识别模型适配器注册表（支持装饰器注册与外部 `module:Class` / `file.py:Class` 动态导入）。"""

    _adapters: Dict[str, Type[BasePerceptionModel]] = {}

    @classmethod
    def register(cls, name: str) -> Callable[[Type[BasePerceptionModel]], Type[BasePerceptionModel]]:
        def _deco(sub: Type[BasePerceptionModel]) -> Type[BasePerceptionModel]:
            cls._adapters[name.strip().lower()] = sub
            return sub

        return _deco

    @classmethod
    def list_adapters(cls) -> List[str]:
        return sorted(cls._adapters.keys())

    @classmethod
    def _load_external_class(cls, spec: str) -> Type[BasePerceptionModel]:
        if ":" not in spec:
            raise ValueError(f"外部识别类格式应为 'module.path:ClassName' 或 'path/to/file.py:ClassName'，收到: {spec}")
        mod_part, cls_name = spec.rsplit(":", 1)
        mod_part = mod_part.strip()
        cls_name = cls_name.strip()
        p = Path(mod_part)
        if p.suffix.lower() == ".py" and p.exists():
            mod_id = f"_ext_perception_{p.stem}_{abs(hash(str(p.resolve())))}"
            spec_obj = importlib.util.spec_from_file_location(mod_id, str(p.resolve()))
            if spec_obj is None or spec_obj.loader is None:
                raise ImportError(f"无法加载外部识别文件: {p}")
            mod = importlib.util.module_from_spec(spec_obj)
            spec_obj.loader.exec_module(mod)
        else:
            mod = importlib.import_module(mod_part)
        target_cls = getattr(mod, cls_name)
        if not (isinstance(target_cls, type) and issubclass(target_cls, BasePerceptionModel)):
            raise TypeError(f"{spec} 必须继承自 BasePerceptionModel")
        return target_cls

    @classmethod
    def create(cls, adapter_name: str, /, **kwargs: Any) -> BasePerceptionModel:
        key = str(adapter_name).strip()
        low = key.lower()
        if low in cls._adapters:
            return cls._adapters[low](**kwargs)
        if ":" in key:
            ext_cls = cls._load_external_class(key)
            return ext_cls(**kwargs)
        raise KeyError(
            f"未注册视觉识别适配器 '{adapter_name}'。"
            f"已内置: {cls.list_adapters()}；也可填外部 'module:ClassName' 或 'file.py:ClassName'。"
        )
