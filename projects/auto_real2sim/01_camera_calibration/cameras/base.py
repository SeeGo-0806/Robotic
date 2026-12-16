"""
cameras/base.py — 多型号相机统一抽象接口（Contract 0，M1.1 硬化版）

坐标系与数据格式硬约定：
    - `CameraFrame.rgb`     : (H, W, 3) uint8，严格为 RGB 通道顺序（绝非 OpenCV BGR）
    - `CameraFrame.depth_m` : (H, W) float32，单位米（与 rgb 1:1 像素对齐）；单目相机为 None；
                              **已乘过底层 depth_scale，下游严禁二次相乘！**
    - 光学坐标系             : OpenCV 标准 (+X 右, +Y 下, +Z 前)
"""

from __future__ import annotations

import abc
import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

# 显式受 OpenCV 标准针孔/切向径向畸变模型支持的 distortion_model 白名单
SUPPORTED_OPENCV_DISTORTION_MODELS = frozenset(
    {
        "brown_conrady",
        "inverse_brown_conrady",
        "plumb_bob",
        "pinhole",
        "none",
    }
)

VALID_INTRINSIC_SOURCES = frozenset(
    {
        "factory_eeprom",
        "charuco_calib",
        "nominal_uncalibrated",
        "offline_placeholder",
        "manual_override",
        "unknown",
    }
)


def require_strict_bool(value: Any, field_name: str) -> bool:
    """在类型转换前严格校验布尔值，绝不将字符串 'false'/'0' 静默转为 True。"""
    if not isinstance(value, bool):
        raise ValueError(f"{field_name} 必须为严格布尔值 (bool)，禁止传入 {type(value).__name__}({value!r})")
    return value


def require_strict_int(value: Any, field_name: str, *, min_value: Optional[int] = None) -> int:
    """严格校验整数（拒绝 bool、浮点、字符串、NaN）。"""
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
        raise ValueError(f"{field_name} 必须为整数，当前为 {type(value).__name__}({value!r})")
    ival = int(value)
    if min_value is not None and ival < min_value:
        raise ValueError(f"{field_name} 必须 >= {min_value}，当前为 {ival}")
    return ival


def require_finite_float(
    value: Any,
    field_name: str,
    *,
    strictly_positive: bool = False,
) -> float:
    """严格校验有限实数（拒绝 bool、字符串、NaN、Inf）。"""
    if isinstance(value, bool) or not isinstance(value, (int, float, np.integer, np.floating)):
        raise ValueError(f"{field_name} 必须为有限数值，当前为 {type(value).__name__}({value!r})")
    fval = float(value)
    if not math.isfinite(fval):
        raise ValueError(f"{field_name} 必须为有限数（禁止 NaN / Inf），当前为 {value!r}")
    if strictly_positive and fval <= 0.0:
        raise ValueError(f"{field_name} 必须 > 0，当前为 {fval}")
    return fval


@dataclass(frozen=True)
class CameraIntrinsics:
    """针孔相机内参与畸变参数（带严格数值有限性与畸变模型白名单校验）。"""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    coeffs: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    distortion_model: str = "brown_conrady"
    calibrated: bool = True
    source: str = "unknown"

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        require_strict_int(self.width, "intrinsics.width", min_value=1)
        require_strict_int(self.height, "intrinsics.height", min_value=1)
        require_finite_float(self.fx, "intrinsics.fx", strictly_positive=True)
        require_finite_float(self.fy, "intrinsics.fy", strictly_positive=True)
        require_finite_float(self.cx, "intrinsics.cx")
        require_finite_float(self.cy, "intrinsics.cy")
        require_strict_bool(self.calibrated, "intrinsics.calibrated")

        if not isinstance(self.coeffs, (tuple, list)):
            raise ValueError(f"intrinsics.coeffs 必须为序列，当前为 {type(self.coeffs).__name__}")
        for idx, c in enumerate(self.coeffs):
            require_finite_float(c, f"intrinsics.coeffs[{idx}]")

        if not isinstance(self.distortion_model, str) or not self.distortion_model.strip():
            raise ValueError("intrinsics.distortion_model 必须为非空字符串")
        if not isinstance(self.source, str) or not self.source.strip():
            raise ValueError("intrinsics.source 必须为非空字符串")

    def to_matrix(self) -> np.ndarray:
        """返回 3x3 float64 内参矩阵 K。"""
        return np.array(
            [
                [float(self.fx), 0.0, float(self.cx)],
                [0.0, float(self.fy), float(self.cy)],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def to_dist_coeffs(self) -> np.ndarray:
        """
        返回 OpenCV 兼容的 1D float64 畸变向量（至少 5 维）。
        注意：显式校验 `distortion_model`，遇到未知或鱼眼模型（如 kannala_brandt4 / equidistant）
        直接抛出 ValueError，禁止静默套用普通 OpenCV 针孔公式！
        """
        model = self.distortion_model.strip().lower()
        if model not in SUPPORTED_OPENCV_DISTORTION_MODELS:
            raise ValueError(
                f"不支持直接转为 OpenCV 标准针孔畸变系数的模型: '{self.distortion_model}'。"
                f"受支持模型: {sorted(SUPPORTED_OPENCV_DISTORTION_MODELS)}（未知/鱼眼模型须显式拒绝或转换）"
            )
        arr = np.asarray(self.coeffs, dtype=np.float64).ravel()
        if model in ("pinhole", "none") and arr.size > 0 and not np.allclose(arr, 0.0, atol=1e-12):
            raise ValueError(
                f"distortion_model='{self.distortion_model}' 声明无畸变，但 coeffs 非零: {arr.tolist()}"
            )
        if arr.size < 5:
            padded = np.zeros(5, dtype=np.float64)
            padded[: arr.size] = arr
            return padded
        return arr

    def to_dict(self) -> Dict[str, Any]:
        self.validate()
        return {
            "width": int(self.width),
            "height": int(self.height),
            "fx": round(float(self.fx), 6),
            "fy": round(float(self.fy), 6),
            "cx": round(float(self.cx), 6),
            "cy": round(float(self.cy), 6),
            "coeffs": [round(float(c), 8) for c in self.coeffs],
            "distortion_model": str(self.distortion_model),
            "calibrated": bool(self.calibrated),
            "source": str(self.source),
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CameraIntrinsics":
        if not isinstance(data, dict):
            raise ValueError(f"intrinsics 必须为映射对象 (dict)，当前为 {type(data).__name__}")
        for req in ("width", "height", "fx", "fy", "cx", "cy"):
            if req not in data:
                raise ValueError(f"intrinsics 缺少必需字段 '{req}'")

        w = require_strict_int(data["width"], "intrinsics.width", min_value=1)
        h = require_strict_int(data["height"], "intrinsics.height", min_value=1)
        fx = require_finite_float(data["fx"], "intrinsics.fx", strictly_positive=True)
        fy = require_finite_float(data["fy"], "intrinsics.fy", strictly_positive=True)
        cx = require_finite_float(data["cx"], "intrinsics.cx")
        cy = require_finite_float(data["cy"], "intrinsics.cy")

        # 缺失 calibrated 时绝不可默认认定已标定！
        raw_cal = data.get("calibrated", False)
        calibrated = require_strict_bool(raw_cal, "intrinsics.calibrated")

        raw_coeffs = data.get("coeffs", (0.0, 0.0, 0.0, 0.0, 0.0))
        if not isinstance(raw_coeffs, (list, tuple)):
            raise ValueError(f"intrinsics.coeffs 必须为列表/元组，当前为 {type(raw_coeffs).__name__}")
        coeffs = tuple(require_finite_float(c, f"intrinsics.coeffs[{i}]") for i, c in enumerate(raw_coeffs))

        raw_model = data.get("distortion_model", "brown_conrady")
        if not isinstance(raw_model, str) or not raw_model.strip():
            raise ValueError(f"intrinsics.distortion_model 必须为非空字符串，当前为 {raw_model!r}")

        # 兼容 v1.0 遗留的占位 distortion_model 字符串，自动规范化到 source 字段
        norm_model = raw_model.strip()
        raw_source = data.get("source")
        if norm_model == "pinhole_uncalibrated":
            norm_model = "none"
            raw_source = raw_source or "nominal_uncalibrated"
        elif norm_model == "offline_placeholder_provide_base_profile":
            norm_model = "none"
            raw_source = raw_source or "offline_placeholder"

        source = str(raw_source) if raw_source is not None else ("unknown" if calibrated else "nominal_uncalibrated")
        if not isinstance(source, str) or not source.strip():
            raise ValueError("intrinsics.source 必须为非空字符串")

        return cls(
            width=w,
            height=h,
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            coeffs=coeffs,
            distortion_model=norm_model,
            calibrated=calibrated,
            source=source,
        )


@dataclass(frozen=True)
class DeviceInfo:
    """被探测到的相机硬件元信息（无侵入 probe 返回）。"""

    adapter_type: str
    device_id: str
    name: str
    serial: str = ""
    firmware: str = ""
    has_depth: bool = False
    default_width: int = 640
    default_height: int = 480
    default_fps: int = 30
    extra: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "adapter_type": self.adapter_type,
            "device_id": self.device_id,
            "name": self.name,
            "serial": self.serial,
            "firmware": self.firmware,
            "has_depth": bool(self.has_depth),
            "default_resolution": [int(self.default_width), int(self.default_height)],
            "default_fps": int(self.default_fps),
            "extra": dict(self.extra),
        }


@dataclass
class CameraFrame:
    """统一相机单帧数据包。"""

    rgb: np.ndarray                     # (H, W, 3) uint8 RGB
    depth_m: Optional[np.ndarray]       # (H, W) float32 meters (already scaled, aligned to RGB), or None
    intrinsics: CameraIntrinsics
    timestamp: float
    frame_id: int = 0
    device_id: str = ""
    depth_unit: str = "meters"
    depth_aligned_to: Optional[str] = "color"

    @property
    def has_depth(self) -> bool:
        return self.depth_m is not None

    @property
    def shape_hw(self) -> Tuple[int, int]:
        return int(self.rgb.shape[0]), int(self.rgb.shape[1])

    def depth_valid_ratio(self, min_m: float = 0.05, max_m: float = 2.5) -> Optional[float]:
        """计算有效深度像素比例 [0.0, 1.0]；单目相机返回 None。"""
        if self.depth_m is None or self.depth_m.size == 0:
            return None
        valid = np.isfinite(self.depth_m) & (self.depth_m >= min_m) & (self.depth_m <= max_m)
        return float(np.mean(valid))

    def center_depth_mm(
        self,
        patch_radius: int = 4,
        min_m: float = 0.05,
        max_m: float = 2.5,
    ) -> Optional[float]:
        """计算图像中心小区域的中值深度（毫米）；单目或无效时返回 None。"""
        if self.depth_m is None or self.depth_m.size == 0:
            return None
        h, w = self.depth_m.shape
        cy, cx = h // 2, w // 2
        r = max(0, int(patch_radius))
        patch = self.depth_m[max(0, cy - r) : min(h, cy + r + 1), max(0, cx - r) : min(w, cx + r + 1)]
        valid = patch[np.isfinite(patch) & (patch >= min_m) & (patch <= max_m)]
        if valid.size == 0:
            return None
        return float(np.median(valid) * 1000.0)


class BaseCameraAdapter(abc.ABC):
    """所有相机驱动必须实现的统一抽象基类。"""

    ADAPTER_TYPE: str = "base"
    SUPPORTS_DEPTH: bool = False

    def __init__(
        self,
        device_id: str = "",
        width: int = 640,
        height: int = 480,
        fps: int = 30,
    ) -> None:
        self._requested_device_id = str(device_id).strip()
        self._requested_width = int(width)
        self._requested_height = int(height)
        self._requested_fps = int(fps)
        self._is_open = False
        self._device_info: Optional[DeviceInfo] = None
        self._intrinsics: Optional[CameraIntrinsics] = None
        self._frame_counter = 0

    @classmethod
    @abc.abstractmethod
    def probe(cls) -> List[DeviceInfo]:
        """无侵入式枚举当前在线的该类型相机设备（绝不阻塞或残留句柄）。"""

    @abc.abstractmethod
    def open(self) -> DeviceInfo:
        """打开相机流并完成内参读取，返回实际生效的 DeviceInfo。"""

    @abc.abstractmethod
    def get_frame(self, timeout_ms: int = 2000) -> CameraFrame:
        """同步获取一帧统一格式的 CameraFrame（RGB + 可选对齐 Depth）。"""

    @abc.abstractmethod
    def close(self) -> None:
        """安全关闭相机并释放全部硬件资源（幂等，可重复调用）。"""

    @property
    def is_open(self) -> bool:
        return self._is_open

    @property
    def device_info(self) -> Optional[DeviceInfo]:
        return self._device_info

    @property
    def intrinsics(self) -> Optional[CameraIntrinsics]:
        return self._intrinsics

    def __enter__(self) -> "BaseCameraAdapter":
        if not self._is_open:
            self.open()
        return self

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        self.close()

    def run_stream_health_check(
        self,
        num_frames: int = 30,
        warmup_frames: int = 5,
        timeout_ms: int = 2000,
        min_depth_m: float = 0.05,
        max_depth_m: float = 2.5,
    ) -> Dict[str, Any]:
        """对已打开的相机执行标准取流体检。"""
        if not self._is_open:
            raise RuntimeError("相机尚未打开，请先调用 open() 后再执行 run_stream_health_check()")

        for _ in range(max(0, int(warmup_frames))):
            try:
                self.get_frame(timeout_ms=timeout_ms)
            except Exception:
                pass

        attempts = max(1, int(num_frames))
        ok_frames = 0
        dropped_frames = 0
        depth_ratios: List[float] = []
        center_depths_mm: List[float] = []
        last_frame: Optional[CameraFrame] = None
        errors: List[str] = []

        t0 = time.perf_counter()
        for _ in range(attempts):
            try:
                frame = self.get_frame(timeout_ms=timeout_ms)
                ok_frames += 1
                last_frame = frame
                if frame.has_depth:
                    r = frame.depth_valid_ratio(min_m=min_depth_m, max_m=max_depth_m)
                    if r is not None:
                        depth_ratios.append(r)
                    c_mm = frame.center_depth_mm(min_m=min_depth_m, max_m=max_depth_m)
                    if c_mm is not None:
                        center_depths_mm.append(c_mm)
            except Exception as exc:
                dropped_frames += 1
                if len(errors) < 3:
                    errors.append(str(exc))
        elapsed_s = max(1e-6, time.perf_counter() - t0)

        measured_fps = ok_frames / elapsed_s
        drop_rate = dropped_frames / attempts
        has_depth = bool(last_frame.has_depth) if last_frame is not None else bool(self.SUPPORTS_DEPTH)

        return {
            "ok_frames": ok_frames,
            "attempted_frames": attempts,
            "dropped_frames": dropped_frames,
            "drop_rate": round(drop_rate, 4),
            "elapsed_s": round(elapsed_s, 3),
            "measured_fps": round(measured_fps, 2),
            "resolution": [last_frame.shape_hw[1], last_frame.shape_hw[0]] if last_frame is not None else [0, 0],
            "has_depth": has_depth,
            "depth_valid_ratio_mean": round(float(np.mean(depth_ratios)), 4) if depth_ratios else None,
            "depth_valid_ratio_min": round(float(np.min(depth_ratios)), 4) if depth_ratios else None,
            "center_depth_mm_median": round(float(np.median(center_depths_mm)), 1) if center_depths_mm else None,
            "intrinsics": last_frame.intrinsics.to_dict() if last_frame is not None else None,
            "errors": errors,
        }
