"""
cameras/realsense_adapter.py — Intel RealSense 全系深度相机适配器（M1.1 设备身份增强版）
"""

from __future__ import annotations

import time
from typing import Any, List, Optional, Tuple

import numpy as np

from cameras.base import BaseCameraAdapter, CameraFrame, CameraIntrinsics, DeviceInfo
from cameras.win_device_identity import parse_device_path_metadata


class RealSenseAdapter(BaseCameraAdapter):
    """Intel RealSense RGB-D 统一适配器。"""

    ADAPTER_TYPE = "realsense"
    SUPPORTS_DEPTH = True

    def __init__(
        self,
        device_id: str = "",
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        warmup_frames: int = 3,
    ) -> None:
        super().__init__(device_id=device_id, width=width, height=height, fps=fps)
        self._warmup_frames = max(0, int(warmup_frames))
        self._pipeline: Any = None
        self._align: Any = None
        self._depth_scale: float = 0.001

    @classmethod
    def probe(cls) -> List[DeviceInfo]:
        try:
            import pyrealsense2 as rs
        except Exception:
            return []

        devices: List[DeviceInfo] = []
        ctx = rs.context()
        for dev in ctx.query_devices():
            name = dev.get_info(rs.camera_info.name) if dev.supports(rs.camera_info.name) else "Intel RealSense"
            serial = (
                dev.get_info(rs.camera_info.serial_number)
                if dev.supports(rs.camera_info.serial_number)
                else ""
            )
            fw = (
                dev.get_info(rs.camera_info.firmware_version)
                if dev.supports(rs.camera_info.firmware_version)
                else ""
            )
            usb_type = (
                dev.get_info(rs.camera_info.usb_type_descriptor)
                if dev.supports(rs.camera_info.usb_type_descriptor)
                else ""
            )
            product_line = (
                dev.get_info(rs.camera_info.product_line)
                if dev.supports(rs.camera_info.product_line)
                else ""
            )
            physical_port = (
                dev.get_info(rs.camera_info.physical_port)
                if dev.supports(rs.camera_info.physical_port)
                else ""
            )
            path_meta = parse_device_path_metadata(physical_port)
            devices.append(
                DeviceInfo(
                    adapter_type=cls.ADAPTER_TYPE,
                    device_id=serial or name,
                    name=name,
                    serial=serial,
                    firmware=fw,
                    has_depth=True,
                    default_width=640,
                    default_height=480,
                    default_fps=30,
                    extra={
                        "usb_type": usb_type,
                        "product_line": product_line,
                        "physical_port": physical_port,
                        "device_path": path_meta["device_path"],
                        "instance_id": path_meta["instance_id"],
                        "container_id": path_meta["container_id"],
                        "vid": path_meta["vid"],
                        "pid": path_meta["pid"],
                        "identity_verified": bool(serial),
                        "duplicate_status": "primary_sdk_device",
                        "auto_select_allowed": True,
                    },
                )
            )
        return devices

    def open(self) -> DeviceInfo:
        if self._is_open and self._device_info is not None:
            return self._device_info

        try:
            import pyrealsense2 as rs
        except Exception as exc:
            raise RuntimeError(f"缺少 pyrealsense2，请在 msdk 环境中运行: {exc}") from exc

        online = self.probe()
        if not online:
            raise RuntimeError(
                "未检测到 Intel RealSense 设备（请检查 USB 线连接，或先关闭 RealSense.Viewer.exe / 上位机）"
            )

        target_info: Optional[DeviceInfo] = None
        if self._requested_device_id:
            for d in online:
                if d.serial == self._requested_device_id or d.device_id == self._requested_device_id:
                    target_info = d
                    break
            if target_info is None:
                raise RuntimeError(
                    f"未找到指定序列号的 RealSense 设备 '{self._requested_device_id}'，"
                    f"当前在线: {[d.serial for d in online]}"
                )
        else:
            target_info = online[0]

        candidates: List[Tuple[int, int, int]] = [
            (self._requested_width, self._requested_height, self._requested_fps),
            (640, 480, 30),
            (480, 270, 30),
            (640, 480, 15),
        ]
        unique_candidates: List[Tuple[int, int, int]] = []
        for item in candidates:
            if item not in unique_candidates:
                unique_candidates.append(item)

        pipeline = rs.pipeline()
        profile = None
        last_err: Optional[Exception] = None
        chosen_whf = unique_candidates[0]

        for w, h, f in unique_candidates:
            cfg = rs.config()
            if target_info.serial:
                cfg.enable_device(target_info.serial)
            cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, f)
            cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, f)
            try:
                profile = pipeline.start(cfg)
                chosen_whf = (w, h, f)
                break
            except Exception as exc:
                last_err = exc
                try:
                    pipeline.stop()
                except Exception:
                    pass

        if profile is None:
            raise RuntimeError(
                f"启动 RealSense ({target_info.name}, SN={target_info.serial}) 失败：{last_err}。"
                "常见原因：设备被 RealSense Viewer 或其他 Python 进程占用，或 USB 供电不足。"
            )

        try:
            depth_sensor = profile.get_device().first_depth_sensor()
            self._depth_scale = float(depth_sensor.get_depth_scale())
            color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            rs_intr = color_stream.get_intrinsics()
            dist_model = str(getattr(rs_intr, "model", "brown_conrady")).split(".")[-1].lower()
            self._intrinsics = CameraIntrinsics(
                width=int(rs_intr.width),
                height=int(rs_intr.height),
                fx=float(rs_intr.fx),
                fy=float(rs_intr.fy),
                cx=float(rs_intr.ppx),
                cy=float(rs_intr.ppy),
                coeffs=tuple(float(c) for c in rs_intr.coeffs),
                distortion_model=dist_model,
                calibrated=True,
                source="factory_eeprom",
            )
            self._pipeline = pipeline
            self._align = rs.align(rs.stream.color)
            self._is_open = True
            self._frame_counter = 0

            extra = dict(target_info.extra)
            extra["depth_scale_m_per_unit"] = self._depth_scale
            extra["depth_aligned_to"] = "color"
            extra["depth_already_scaled_to_meters"] = True
            self._device_info = DeviceInfo(
                adapter_type=self.ADAPTER_TYPE,
                device_id=target_info.device_id,
                name=target_info.name,
                serial=target_info.serial,
                firmware=target_info.firmware,
                has_depth=True,
                default_width=chosen_whf[0],
                default_height=chosen_whf[1],
                default_fps=chosen_whf[2],
                extra=extra,
            )

            for _ in range(self._warmup_frames):
                try:
                    self._pipeline.wait_for_frames(timeout_ms=2000)
                except Exception:
                    break
            return self._device_info
        except Exception:
            self.close()
            raise

    def get_frame(self, timeout_ms: int = 2000) -> CameraFrame:
        if not self._is_open or self._pipeline is None or self._align is None or self._intrinsics is None:
            raise RuntimeError("RealSenseAdapter 未打开，请先调用 open()")

        frames = self._pipeline.wait_for_frames(timeout_ms=int(timeout_ms))
        aligned = self._align.process(frames)
        color_frame = aligned.get_color_frame()
        depth_frame = aligned.get_depth_frame()
        if not color_frame or not depth_frame:
            raise TimeoutError("RealSense 对齐后未获取到完整的 Color/Depth 帧")

        rgb = np.ascontiguousarray(np.asarray(color_frame.get_data(), dtype=np.uint8))
        depth_raw = np.asarray(depth_frame.get_data(), dtype=np.uint16)
        depth_m = depth_raw.astype(np.float32) * float(self._depth_scale)

        self._frame_counter += 1
        return CameraFrame(
            rgb=rgb,
            depth_m=depth_m,
            intrinsics=self._intrinsics,
            timestamp=time.time(),
            frame_id=self._frame_counter,
            device_id=self._device_info.device_id if self._device_info else "",
            depth_unit="meters",
            depth_aligned_to="color",
        )

    def close(self) -> None:
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
        self._pipeline = None
        self._align = None
        self._is_open = False
