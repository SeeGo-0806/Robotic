"""
cameras/registry.py — 可插拔相机适配器注册表（M1.1 容器/路径关联去重版）

核心策略（落实评审 §2）：
    1. 优先按 Windows `container_id`（排除主机内置底盘容器 GUID）、`device_path`、`instance_id`
       或序列号，将 UVC 端点与 RealSense 物理设备做可验证关联；
    2. `VID=8086` 仅作“疑似重复”提示，不作为同机证据；
    3. 关联到 RealSense 的端点、疑似重复端点、以及无法验证身份的 UVC 设备一律保留诊断记录，
       但禁止自动选为主相机（`auto_select_allowed=False`）。
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Tuple, Type

from cameras.base import BaseCameraAdapter, DeviceInfo
from cameras.win_device_identity import INTERNAL_CHASSIS_CONTAINER_ID


def annotate_uvc_duplicates(devices: List[DeviceInfo]) -> List[DeviceInfo]:
    """
    基于可验证硬件标识（container_id / device_path / instance_id / serial）对 UVC 设备标注去重状态。
    返回新的 DeviceInfo 列表，保留全部多端点诊断信息且不丢弃任何设备。
    """
    sdk_depth_devs = [d for d in devices if d.adapter_type in ("realsense", "orbbec", "zed")]
    rs_by_container: Dict[str, DeviceInfo] = {}
    rs_by_path: Dict[str, DeviceInfo] = {}
    rs_by_instance: Dict[str, DeviceInfo] = {}

    for d in sdk_depth_devs:
        cid = str(d.extra.get("container_id", "") or "").strip().lower()
        if cid and cid != INTERNAL_CHASSIS_CONTAINER_ID:
            rs_by_container[cid] = d
        dpath = str(d.extra.get("device_path", "") or "").strip().lower()
        if dpath:
            rs_by_path[dpath] = d
        inst = str(d.extra.get("instance_id", "") or "").strip().lower()
        if inst:
            rs_by_instance[inst] = d

    annotated: List[DeviceInfo] = []
    for d in devices:
        if d.adapter_type != "uvc":
            annotated.append(d)
            continue

        extra = dict(d.extra)
        cid = str(extra.get("container_id", "") or "").strip().lower()
        dpath = str(extra.get("device_path", "") or "").strip().lower()
        inst = str(extra.get("instance_id", "") or "").strip().lower()
        vid = str(extra.get("vid", "") or "").strip().upper()
        identity_verified = bool(extra.get("identity_verified", False))

        matched: Optional[DeviceInfo] = None
        match_basis = ""
        if cid and cid in rs_by_container:
            matched = rs_by_container[cid]
            match_basis = "container_id"
        elif dpath and dpath in rs_by_path:
            matched = rs_by_path[dpath]
            match_basis = "device_path"
        elif inst and inst in rs_by_instance:
            matched = rs_by_instance[inst]
            match_basis = "instance_id"

        if matched is not None:
            extra["duplicate_status"] = "matched_sdk_endpoint"
            extra["matched_device_adapter"] = matched.adapter_type
            extra["matched_device_serial"] = matched.serial
            extra["match_basis"] = match_basis
            extra["auto_select_allowed"] = False
        elif not identity_verified:
            extra["duplicate_status"] = "suspected_duplicate_unverified" if sdk_depth_devs else "unverified_identity"
            extra["auto_select_allowed"] = False
        elif vid == "8086" and sdk_depth_devs:
            # VID 8086 仅作疑似提示，不直接断言同机，同时禁止自动选为主相机
            extra["duplicate_status"] = "suspected_duplicate_vid_8086_hint"
            extra["auto_select_allowed"] = False
        else:
            extra["duplicate_status"] = "unique"
            extra["auto_select_allowed"] = True

        annotated.append(
            DeviceInfo(
                adapter_type=d.adapter_type,
                device_id=d.device_id,
                name=d.name,
                serial=d.serial,
                firmware=d.firmware,
                has_depth=d.has_depth,
                default_width=d.default_width,
                default_height=d.default_height,
                default_fps=d.default_fps,
                extra=extra,
            )
        )
    return annotated


class CameraPluginRegistry:
    """相机驱动插件注册中心。"""

    def __init__(self) -> None:
        self._adapters: Dict[str, Type[BaseCameraAdapter]] = {}

    def register(self, adapter_cls: Type[BaseCameraAdapter]) -> Type[BaseCameraAdapter]:
        if not issubclass(adapter_cls, BaseCameraAdapter):
            raise TypeError(f"{adapter_cls!r} 必须继承 BaseCameraAdapter")
        key = str(adapter_cls.ADAPTER_TYPE).strip().lower()
        if not key or key == "base":
            raise ValueError(f"适配器 {adapter_cls.__name__} 必须声明非空的 ADAPTER_TYPE")
        self._adapters[key] = adapter_cls
        return adapter_cls

    def unregister(self, adapter_type: str) -> None:
        self._adapters.pop(str(adapter_type).strip().lower(), None)

    def list_adapter_types(self, include_mock: bool = False) -> List[str]:
        keys = sorted(self._adapters.keys())
        if not include_mock:
            keys = [k for k in keys if k != "mock"]
        return keys

    def get_adapter_class(self, adapter_type: str) -> Type[BaseCameraAdapter]:
        key = str(adapter_type).strip().lower()
        if key not in self._adapters:
            avail = ", ".join(sorted(self._adapters.keys())) or "<none>"
            raise KeyError(f"未注册的相机适配器 '{adapter_type}'，当前可用: {avail}")
        return self._adapters[key]

    def discover_all(
        self,
        *,
        include_mock: bool = False,
        adapter_types: Optional[List[str]] = None,
    ) -> Tuple[List[DeviceInfo], Dict[str, str]]:
        if adapter_types is not None:
            keys = [str(k).strip().lower() for k in adapter_types]
        else:
            keys = self.list_adapter_types(include_mock=include_mock)

        priority = {"realsense": 0, "orbbec": 1, "zed": 2, "uvc": 5, "mock": 9}
        keys.sort(key=lambda k: (priority.get(k, 4), k))

        devices: List[DeviceInfo] = []
        probe_errors: Dict[str, str] = {}
        for key in keys:
            cls = self._adapters.get(key)
            if cls is None:
                probe_errors[key] = f"未知适配器类型 '{key}'"
                continue
            try:
                found = cls.probe()
                devices.extend(found)
            except Exception as exc:
                probe_errors[key] = str(exc)

        devices = annotate_uvc_duplicates(devices)
        return devices, probe_errors

    def create(self, adapter_type: str, **kwargs: Any) -> BaseCameraAdapter:
        cls = self.get_adapter_class(adapter_type)
        return cls(**kwargs)

    def auto_select_device(
        self,
        *,
        prefer_depth: bool = True,
        adapter_type: Optional[str] = None,
        device_id: Optional[str] = None,
        include_mock: bool = False,
    ) -> DeviceInfo:
        """
        根据偏好自动选择一台在线相机设备：
          - 显式指定 `device_id` 时允许用户精确选中；
          - 自动选择时严格跳过 `auto_select_allowed == False`（疑似重复/未验证身份）的设备！
        """
        types = [adapter_type] if adapter_type else None
        devices, errors = self.discover_all(include_mock=include_mock, adapter_types=types)

        if device_id:
            target = str(device_id).strip()
            for d in devices:
                if d.device_id == target or (d.serial and d.serial == target):
                    return d
            raise RuntimeError(
                f"未找到 device_id/serial='{target}' 的在线相机。"
                f"当前已发现: {[f'{d.adapter_type}:{d.device_id}' for d in devices]}，探测异常: {errors}"
            )

        eligible = [d for d in devices if d.extra.get("auto_select_allowed", True)]
        if not eligible:
            summary_list = [
                f"{d.adapter_type}:{d.device_id}({d.extra.get('duplicate_status')})" for d in devices
            ]
            raise RuntimeError(
                f"未发现可自动选为主相机的设备（全部设备: {summary_list}，"
                f"探测异常: {errors}）。如需使用未验证/疑似重复设备，请显式传入 --adapter 与 --device。"
            )

        if prefer_depth:
            depth_devs = [d for d in eligible if d.has_depth]
            if depth_devs:
                return depth_devs[0]
        return eligible[0]


DEFAULT_REGISTRY = CameraPluginRegistry()
