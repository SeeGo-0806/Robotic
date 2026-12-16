"""
cameras — 多型号相机统一抽象层与插件注册入口。
"""

from cameras.base import (
    SUPPORTED_OPENCV_DISTORTION_MODELS,
    BaseCameraAdapter,
    CameraFrame,
    CameraIntrinsics,
    DeviceInfo,
)
from cameras.mock_adapter import MockCameraAdapter
from cameras.realsense_adapter import RealSenseAdapter
from cameras.registry import CameraPluginRegistry, DEFAULT_REGISTRY, annotate_uvc_duplicates
from cameras.uvc_adapter import OpenCVUVCAdapter

DEFAULT_REGISTRY.register(RealSenseAdapter)
DEFAULT_REGISTRY.register(OpenCVUVCAdapter)
DEFAULT_REGISTRY.register(MockCameraAdapter)

__all__ = [
    "BaseCameraAdapter",
    "CameraFrame",
    "CameraIntrinsics",
    "CameraPluginRegistry",
    "DEFAULT_REGISTRY",
    "DeviceInfo",
    "MockCameraAdapter",
    "OpenCVUVCAdapter",
    "RealSenseAdapter",
    "SUPPORTED_OPENCV_DISTORTION_MODELS",
    "annotate_uvc_duplicates",
]
