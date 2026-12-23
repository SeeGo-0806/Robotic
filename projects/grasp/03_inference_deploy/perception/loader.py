"""
perception.loader — 识别模型统一发现与切换管理器

支持三种无缝接入方式：
    1. 自动发现：将新训练好的 `xxx.onnx` + `xxx_meta.json` 直接放进 `03_inference_deploy/models/`，自动识别可切换；
    2. 配置档案：在 `configs/perception_profiles.yaml` 中显式配置名称、默认阈值、中英文别名或外部自定义类；
    3. 直接传路径：命令行 `--model path/to/custom.onnx` 或 `model use <name>` 实时热切换。
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

from perception.base import BasePerceptionModel, PerceptionProfile, PerceptionRegistry

DEPLOY_DIR = Path(__file__).resolve().parent.parent
DEFAULT_MODELS_DIR = DEPLOY_DIR / "models"
DEFAULT_PROFILES_YAML = DEPLOY_DIR / "configs" / "perception_profiles.yaml"


class PerceptionManager:
    """管理可用识别模型档案（YAML 配置 + models/ 目录自动发现）并按需实例化。"""

    def __init__(
        self,
        profiles_yaml: Path = DEFAULT_PROFILES_YAML,
        models_dir: Path = DEFAULT_MODELS_DIR,
    ) -> None:
        self.profiles_yaml = Path(profiles_yaml)
        self.models_dir = Path(models_dir)
        self._profiles: Dict[str, PerceptionProfile] = {}
        self.refresh()

    def refresh(self) -> None:
        """重新扫描 YAML 档案与本地 models/*.onnx 目录。"""
        profiles: Dict[str, PerceptionProfile] = {}

        # 1. 读取 perception_profiles.yaml 中显式注册的模型档案
        if self.profiles_yaml.exists():
            raw = yaml.safe_load(self.profiles_yaml.read_text(encoding="utf-8")) or {}
            items = raw.get("models", {}) or {}
            if isinstance(items, dict):
                for name, spec in items.items():
                    if not isinstance(spec, dict):
                        continue
                    profiles[str(name)] = PerceptionProfile(
                        name=str(name),
                        adapter=str(spec.get("adapter", "yolo_seg_onnx")),
                        description=str(spec.get("description", "")),
                        params=dict(spec.get("params", {}) or {}),
                        class_aliases=dict(spec.get("class_aliases", {}) or {}),
                        source="yaml",
                    )

        # 2. 自动扫描 models/*.onnx（若尚未在 YAML 中注册，则自动以文件名作为模型名加入）
        known_onnx_paths = set()
        for prof in profiles.values():
            op = prof.params.get("onnx_path")
            if op:
                try:
                    known_onnx_paths.add(Path(op).resolve())
                except Exception:
                    pass

        if self.models_dir.exists():
            for onnx_file in sorted(self.models_dir.glob("*.onnx")):
                res_p = onnx_file.resolve()
                if res_p in known_onnx_paths:
                    continue
                stem = onnx_file.stem
                meta_file = onnx_file.with_name(f"{stem}_meta.json")
                if not meta_file.exists():
                    alt = onnx_file.with_suffix(".json")
                    meta_file = alt if alt.exists() else None
                desc = self._build_auto_description(onnx_file, meta_file)
                profiles[stem] = PerceptionProfile(
                    name=stem,
                    adapter="yolo_seg_onnx",
                    description=desc,
                    params={
                        "onnx_path": str(onnx_file),
                        "meta_path": str(meta_file) if meta_file else None,
                    },
                    class_aliases={},
                    source="auto_scan",
                )

        self._profiles = profiles

    @staticmethod
    def _build_auto_description(onnx_file: Path, meta_file: Optional[Path]) -> str:
        classes_hint = ""
        if meta_file and meta_file.exists():
            try:
                meta = json.loads(meta_file.read_text(encoding="utf-8"))
                raw_names = meta.get("names")
                if isinstance(raw_names, dict):
                    names = [str(raw_names[k]) for k in sorted(raw_names.keys(), key=lambda x: int(x))]
                elif isinstance(raw_names, list):
                    names = [str(v) for v in raw_names]
                else:
                    names = []
                if names:
                    classes_hint = f" 类别={names}"
            except Exception:
                pass
        size_mb = onnx_file.stat().st_size / (1024 * 1024)
        return f"自动发现 ONNX ({size_mb:.1f} MB){classes_hint}"

    def list_profiles(self) -> List[PerceptionProfile]:
        return list(self._profiles.values())

    def profile_names(self) -> List[str]:
        return list(self._profiles.keys())

    def get_profile(self, name: str) -> Optional[PerceptionProfile]:
        if name in self._profiles:
            return self._profiles[name]
        low = name.strip().lower()
        for k, v in self._profiles.items():
            if k.lower() == low:
                return v
        return None

    def build(
        self,
        name_or_path: str,
        conf_threshold: Optional[float] = None,
        extra_params: Optional[Dict[str, Any]] = None,
    ) -> BasePerceptionModel:
        """按档案名、或直接按 `.onnx` 文件路径、或 `module:Class` 构建识别模型实例。"""
        self.refresh()
        prof = self.get_profile(name_or_path)
        if prof is not None:
            params = dict(prof.params)
            if extra_params:
                params.update(extra_params)
            if conf_threshold is not None:
                params["conf_threshold"] = float(conf_threshold)
            params.setdefault("name", prof.name)
            if prof.class_aliases:
                params.setdefault("class_aliases", dict(prof.class_aliases))
            return PerceptionRegistry.create(prof.adapter, **params)

        # 允许直接传 .onnx 文件路径
        p = Path(name_or_path)
        if p.suffix.lower() == ".onnx" and p.exists():
            params = {"onnx_path": str(p), "name": p.stem}
            if conf_threshold is not None:
                params["conf_threshold"] = float(conf_threshold)
            if extra_params:
                params.update(extra_params)
            return PerceptionRegistry.create("yolo_seg_onnx", **params)

        # 允许直接传外部类 module:ClassName
        if ":" in name_or_path:
            params = dict(extra_params or {})
            if conf_threshold is not None:
                params["conf_threshold"] = float(conf_threshold)
            params.setdefault("name", name_or_path.rsplit(":", 1)[-1])
            return PerceptionRegistry.create(name_or_path, **params)

        raise KeyError(
            f"找不到识别模型档案 '{name_or_path}'。可用模型: {self.profile_names()}（或直接传入 .onnx 路径）"
        )
