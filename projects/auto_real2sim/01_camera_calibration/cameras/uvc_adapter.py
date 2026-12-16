"""
cameras/uvc_adapter.py — 通用 USB UVC 摄像头适配器（M1.2 采集后端 DevicePath 关联版）

关键工程特性（落实 M1.1 复审 P1-2）：
    1. 彻底废弃按 SetupAPI 列表索引盲配 OpenCV 索引的做法！
    2. 仅当实际采集后端为 Windows `cv2.CAP_DSHOW` 时，才使用同源 DirectShow `ICreateDevEnum`
       返回的 `dshow_index -> DevicePath -> ContainerID` 映射；
    3. 探测前后做 DirectShow 列表快照比对（防重新插拔漂移），且核验不存在超出 DirectShow 枚举范围
       的可打开索引；
    4. 一旦发生后端切换（如回退 `CAP_ANY`/`CAP_MSMF`）、缺少 `DevicePath`（虚拟摄像头）、
       插拔导致前后快照不一致或映射失败，一律保留诊断记录并置 `identity_verified=False`、
       `auto_select_allowed=False`，禁止自动选为主相机！
"""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

from cameras.base import BaseCameraAdapter, CameraFrame, CameraIntrinsics, DeviceInfo
from cameras.win_device_identity import enumerate_directshow_video_devices


def _preferred_backends() -> List[int]:
    if sys.platform == "win32":
        return [int(cv2.CAP_DSHOW), int(cv2.CAP_ANY)]
    return [int(cv2.CAP_ANY)]


def _snapshot_signature(dshow_list: List[Dict[str, Any]]) -> List[Tuple[int, str, str]]:
    """提取 DirectShow 枚举快照指纹，用于检测探测/打开期间是否发生热插拔。"""
    return [
        (
            int(item.get("dshow_index", -1)),
            str(item.get("device_path", "") or "").lower(),
            str(item.get("friendly_name", "") or ""),
        )
        for item in dshow_list
    ]


def _nominal_pinhole_intrinsics(width: int, height: int) -> CameraIntrinsics:
    """未标定 UVC 摄像头的名义内参占位（calibrated=False, source='nominal_uncalibrated'）。"""
    f = 0.85 * float(max(width, height))
    return CameraIntrinsics(
        width=int(width),
        height=int(height),
        fx=f,
        fy=f,
        cx=float(width) * 0.5,
        cy=float(height) * 0.5,
        coeffs=(0.0, 0.0, 0.0, 0.0, 0.0),
        distortion_model="none",
        calibrated=False,
        source="nominal_uncalibrated",
    )


class OpenCVUVCAdapter(BaseCameraAdapter):
    """通用 USB-UVC 单目摄像头适配器。"""

    ADAPTER_TYPE = "uvc"
    SUPPORTS_DEPTH = False

    def __init__(
        self,
        device_id: str = "0",
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        intrinsics: Optional[CameraIntrinsics] = None,
        profile_yaml: Optional[str | Path] = None,
        warmup_frames: int = 3,
        backend_override: Optional[int] = None,
    ) -> None:
        super().__init__(device_id=device_id or "0", width=width, height=height, fps=fps)
        self._user_intrinsics = intrinsics
        self._profile_yaml = Path(profile_yaml) if profile_yaml else None
        self._warmup_frames = max(0, int(warmup_frames))
        self._backend_override = backend_override
        self._cap: Optional[cv2.VideoCapture] = None

    @staticmethod
    def _parse_index(device_id: str) -> int:
        s = str(device_id).strip()
        if not s:
            return 0
        if s.lower().startswith("uvc:"):
            s = s.split(":", 1)[1]
        return int(s)

    @classmethod
    def probe(
        cls,
        max_index: int = 4,
        *,
        backend: Optional[int] = None,
        capture_factory: Optional[Callable[[int, int], Any]] = None,
        dshow_enumerator: Optional[Callable[[], List[Dict[str, Any]]]] = None,
    ) -> List[DeviceInfo]:
        """
        枚举可用 UVC 视频设备，并仅在 `CAP_DSHOW` 后端且前后枚举快照一致时，
        通过 DirectShow 后端自身的 `DevicePath` 关联 Windows ContainerID。
        """
        use_backend = int(backend) if backend is not None else _preferred_backends()[0]
        is_dshow = use_backend == int(cv2.CAP_DSHOW)
        enum_fn = dshow_enumerator or enumerate_directshow_video_devices
        cap_fn = capture_factory or cv2.VideoCapture

        dshow_before: List[Dict[str, Any]] = enum_fn() if is_dshow else []
        probe_limit = max(int(max_index), len(dshow_before) + 1)

        raw_hits: List[Dict[str, Any]] = []
        opened_beyond_dshow = False
        failed_indices: List[int] = []

        for idx in range(max(1, probe_limit)):
            cap = None
            try:
                cap = cap_fn(idx, use_backend)
                if not cap.isOpened():
                    if idx < len(dshow_before):
                        failed_indices.append(idx)
                    continue
                ok, frame = cap.read()
                if not ok or frame is None or frame.size == 0:
                    if idx < len(dshow_before):
                        failed_indices.append(idx)
                    continue
                h, w = int(frame.shape[0]), int(frame.shape[1])
                fps_raw = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
                fps_val = int(round(fps_raw)) if 1.0 <= fps_raw <= 240.0 else 30
                if is_dshow and idx >= len(dshow_before):
                    opened_beyond_dshow = True
                raw_hits.append({"idx": idx, "w": w, "h": h, "fps": fps_val})
            except Exception:
                if idx < len(dshow_before):
                    failed_indices.append(idx)
                continue
            finally:
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:
                        pass

        # 探测结束后再拍一次 DirectShow 快照，检测期间是否发生设备插拔漂移
        dshow_after: List[Dict[str, Any]] = enum_fn() if is_dshow else []
        snapshot_stable = is_dshow and (_snapshot_signature(dshow_before) == _snapshot_signature(dshow_after))
        dshow_by_index = {int(item["dshow_index"]): item for item in dshow_before if "dshow_index" in item}

        devices: List[DeviceInfo] = []
        for hit in raw_hits:
            idx = hit["idx"]
            ep = dshow_by_index.get(idx) if (is_dshow and snapshot_stable and not opened_beyond_dshow) else None
            dpath = str(ep.get("device_path", "") or "") if ep else ""
            identity_verified = bool(is_dshow and snapshot_stable and not opened_beyond_dshow and dpath)

            if not is_dshow:
                unverified_reason = f"non_dshow_backend_{use_backend}"
            elif not snapshot_stable:
                unverified_reason = "replug_or_enumeration_changed_during_probe"
            elif opened_beyond_dshow:
                unverified_reason = "opencv_index_exceeded_dshow_enum"
            elif not dpath:
                unverified_reason = "dshow_endpoint_missing_device_path"
            else:
                unverified_reason = ""

            friendly_name = str(ep.get("friendly_name", "") or "") if (ep and identity_verified) else ""
            display_name = friendly_name or f"USB UVC Camera #{idx}"

            extra: Dict[str, Any] = {
                "index": idx,
                "backend": use_backend,
                "backend_is_dshow": is_dshow,
                "identity_verified": identity_verified,
                "identity_mapping_source": "directshow_icreatedevenum" if identity_verified else "unverified",
                "identity_unverified_reason": unverified_reason,
                "device_path": dpath if identity_verified else "",
                "instance_id": str(ep.get("instance_id", "") or "") if identity_verified and ep else "",
                "container_id": str(ep.get("container_id", "") or "") if identity_verified and ep else "",
                "is_internal_chassis_container": (
                    bool(ep.get("is_internal_chassis_container", False)) if identity_verified and ep else False
                ),
                "vid": str(ep.get("vid", "") or "") if identity_verified and ep else "",
                "pid": str(ep.get("pid", "") or "") if identity_verified and ep else "",
                "friendly_name": friendly_name,
                "duplicate_status": "unique" if identity_verified else "unverified_identity",
                "auto_select_allowed": bool(identity_verified),
                "dshow_failed_open_indices": list(failed_indices),
                "dshow_endpoints_diag": [
                    {
                        "dshow_index": e.get("dshow_index"),
                        "friendly_name": e.get("friendly_name", ""),
                        "vid": e.get("vid", ""),
                        "pid": e.get("pid", ""),
                        "container_id": e.get("container_id", ""),
                        "has_device_path": bool(e.get("device_path")),
                    }
                    for e in dshow_before
                ],
            }

            devices.append(
                DeviceInfo(
                    adapter_type=cls.ADAPTER_TYPE,
                    device_id=str(idx),
                    name=display_name,
                    serial="",
                    firmware="",
                    has_depth=False,
                    default_width=hit["w"],
                    default_height=hit["h"],
                    default_fps=hit["fps"],
                    extra=extra,
                )
            )
        return devices

    def _load_intrinsics_from_profile(self, actual_w: int, actual_h: int) -> Optional[CameraIntrinsics]:
        if self._profile_yaml is None or not self._profile_yaml.exists():
            return None
        try:
            raw = yaml.safe_load(self._profile_yaml.read_text(encoding="utf-8")) or {}
            intr_dict = raw.get("intrinsics")
            if isinstance(intr_dict, dict):
                intr = CameraIntrinsics.from_dict(intr_dict)
                if intr.width == actual_w and intr.height == actual_h:
                    return intr
        except Exception:
            pass
        return None

    def open(self) -> DeviceInfo:
        if self._is_open and self._device_info is not None:
            return self._device_info

        idx = self._parse_index(self._requested_device_id)
        backends = [int(self._backend_override)] if self._backend_override is not None else _preferred_backends()

        dshow_before = enumerate_directshow_video_devices() if int(cv2.CAP_DSHOW) in backends else []
        cap: Optional[cv2.VideoCapture] = None
        used_backend = backends[0]

        for backend in backends:
            candidate = cv2.VideoCapture(idx, backend)
            if candidate.isOpened():
                cap = candidate
                used_backend = backend
                break
            candidate.release()

        if cap is None or not cap.isOpened():
            raise RuntimeError(f"无法打开 USB UVC 摄像头 index={idx}（可能未连接或被其他应用占用）")

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self._requested_width))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self._requested_height))
        cap.set(cv2.CAP_PROP_FPS, float(self._requested_fps))

        sample_frame = None
        for _ in range(max(1, self._warmup_frames)):
            ok, frm = cap.read()
            if ok and frm is not None and frm.size > 0:
                sample_frame = frm

        if sample_frame is None:
            cap.release()
            raise RuntimeError(f"USB UVC 摄像头 index={idx} 已打开但无法读取有效画面")

        actual_h, actual_w = int(sample_frame.shape[0]), int(sample_frame.shape[1])
        fps_raw = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
        actual_fps = int(round(fps_raw)) if 1.0 <= fps_raw <= 240.0 else self._requested_fps

        intr = self._user_intrinsics
        if intr is None:
            intr = self._load_intrinsics_from_profile(actual_w, actual_h)
        if intr is None:
            intr = _nominal_pinhole_intrinsics(actual_w, actual_h)

        is_dshow = used_backend == int(cv2.CAP_DSHOW)
        dshow_after = enumerate_directshow_video_devices() if is_dshow else []
        snapshot_stable = is_dshow and (_snapshot_signature(dshow_before) == _snapshot_signature(dshow_after))
        dshow_by_index = {int(item["dshow_index"]): item for item in dshow_after if "dshow_index" in item}
        ep = dshow_by_index.get(idx) if (is_dshow and snapshot_stable) else None
        dpath = str(ep.get("device_path", "") or "") if ep else ""
        identity_verified = bool(is_dshow and snapshot_stable and dpath)
        friendly_name = str(ep.get("friendly_name", "") or "") if (ep and identity_verified) else ""

        self._cap = cap
        self._intrinsics = intr
        self._is_open = True
        self._frame_counter = 0
        self._device_info = DeviceInfo(
            adapter_type=self.ADAPTER_TYPE,
            device_id=str(idx),
            name=friendly_name or f"USB UVC Camera #{idx}",
            serial="",
            firmware="",
            has_depth=False,
            default_width=actual_w,
            default_height=actual_h,
            default_fps=actual_fps,
            extra={
                "index": idx,
                "backend": used_backend,
                "backend_is_dshow": is_dshow,
                "intrinsics_calibrated": intr.calibrated,
                "identity_verified": identity_verified,
                "identity_mapping_source": "directshow_icreatedevenum" if identity_verified else "unverified",
                "device_path": dpath if identity_verified else "",
                "instance_id": str(ep.get("instance_id", "") or "") if identity_verified and ep else "",
                "container_id": str(ep.get("container_id", "") or "") if identity_verified and ep else "",
                "vid": str(ep.get("vid", "") or "") if identity_verified and ep else "",
                "pid": str(ep.get("pid", "") or "") if identity_verified and ep else "",
                "friendly_name": friendly_name,
            },
        )
        return self._device_info

    def get_frame(self, timeout_ms: int = 2000) -> CameraFrame:
        if not self._is_open or self._cap is None or self._intrinsics is None:
            raise RuntimeError("OpenCVUVCAdapter 未打开，请先调用 open()")

        deadline = time.perf_counter() + max(0.05, float(timeout_ms) / 1000.0)
        while True:
            ok, bgr = self._cap.read()
            if ok and bgr is not None and bgr.size > 0:
                rgb = np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                self._frame_counter += 1
                return CameraFrame(
                    rgb=rgb,
                    depth_m=None,
                    intrinsics=self._intrinsics,
                    timestamp=time.time(),
                    frame_id=self._frame_counter,
                    device_id=self._device_info.device_id if self._device_info else self._requested_device_id,
                    depth_unit="none",
                    depth_aligned_to=None,
                )
            if time.perf_counter() >= deadline:
                raise TimeoutError(f"USB UVC 摄像头 index={self._requested_device_id} 读取超时 ({timeout_ms} ms)")
            time.sleep(0.005)

    def close(self) -> None:
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
        self._cap = None
        self._is_open = False
