"""
robot_core.types — 跨机器 / 跨传感器 / 跨系统统一实时状态数据契约（纯无 UI、零硬件 SDK 依赖）

设计原则：
    - 上层项目（抓取数据采集、6D 标定、视觉伺服、VLA 推理、上位机监控）只依赖这里的标准数据结构与
      `RobotSnapshot.to_state_dict()` 实时状态字典；
    - 更换机械臂、夹爪、相机、压触皮肤或操作系统时，只要底层 Adapter 填充这些标准字段，上层代码零修改！
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


@dataclass(kw_only=True)
class _SampleTiming:
    """Optional evidence, independent of the legacy driver timestamp (seconds)."""

    clock_domain: str = "unknown"
    sample_time_s: Optional[float] = None
    received_at_s: Optional[float] = None
    received_clock_domain: str = "unknown"

    def at_snapshot_read(self):
        # Copy rather than stamping an adapter's cached frame in place.
        if self.received_at_s is not None:
            return self
        return replace(self, received_at_s=time.perf_counter(), received_clock_domain="host.perf_counter")

    def timing_dict(self) -> Dict[str, Any]:
        return dict(clock_domain=self.clock_domain, sample_time_s=self.sample_time_s,
                    received_at_s=self.received_at_s, received_clock_domain=self.received_clock_domain)


@dataclass
class ArmState(_SampleTiming):
    """统一机械臂实时状态（支持任意 N 自由度机械臂，默认 6-DOF）。"""

    connected: bool = False
    enabled: bool = False
    control_mode: str = "MIT"
    dof: int = 6
    joint_positions_rad: List[float] = field(default_factory=lambda: [0.0] * 6)
    joint_positions_deg: List[float] = field(default_factory=lambda: [0.0] * 6)
    joint_velocities_rad_s: List[float] = field(default_factory=lambda: [0.0] * 6)
    joint_torques_nm: List[float] = field(default_factory=lambda: [0.0] * 6)
    temperatures_c: List[float] = field(default_factory=list)
    ee_pos_m: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    ee_rpy_deg: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    grasp_pos_m: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    T_base_ee: List[List[float]] = field(default_factory=lambda: np.eye(4, dtype=np.float64).tolist())
    busy: bool = False
    poll_hz: float = 0.0
    timestamp: float = 0.0
    status_msg: str = "未连接"


@dataclass
class GripperState(_SampleTiming):
    """统一夹爪实时状态（统一归一化为 [0=全闭, 1000=全开]，附带可选毫米开口与温度）。"""

    connected: bool = False
    position: float = 1000.0          # [0=闭合, 1000=完全打开]
    opening_mm: Optional[float] = None
    torque_nm: float = 0.0
    temperature_c: float = 0.0
    force_ctrl_state: str = "IDLE"    # IDLE | APPROACHING | PROBING | HOLDING | RELEASING | EMPTY | SAFETY_STOP
    force_mn: float = 0.0
    target_force_mn: float = 0.0
    kp_cmd: float = 180.0
    slip_events: int = 0
    force_ctrl_msg: str = "压触力控待机"
    timestamp: float = 0.0


@dataclass
class CameraIntrinsicsData:
    """统一针孔 + 畸变相机内参（供上层 6D 标定 / 抓取视觉直接消费）。"""

    width: int = 640
    height: int = 480
    fx: float = 430.0
    fy: float = 430.0
    cx: float = 320.0
    cy: float = 240.0
    coeffs: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0.0])

    def to_dict(self) -> Dict[str, Any]:
        return {
            "width": int(self.width),
            "height": int(self.height),
            "fx": float(self.fx),
            "fy": float(self.fy),
            "cx": float(self.cx),
            "cy": float(self.cy),
            "coeffs": [float(c) for c in self.coeffs],
        }


@dataclass
class CameraFrame(_SampleTiming):
    """统一单路 RGB-D 视觉帧。"""

    name: str = "wrist"
    connected: bool = False
    rgb: Optional[np.ndarray] = None          # H×W×3 uint8 RGB
    depth_m: Optional[np.ndarray] = None      # H×W float32 (meters)
    intrinsics: CameraIntrinsicsData = field(default_factory=CameraIntrinsicsData)
    fps: float = 0.0
    timestamp: float = 0.0
    status_msg: str = "相机未连接"
    serial_number: str = ""


@dataclass
class TactileFrame(_SampleTiming):
    """统一压触电子皮肤帧（兼容任意点数数组，默认双指各 60 点 mN）。"""

    connected_left: bool = False
    connected_right: bool = False
    left_mn: np.ndarray = field(default_factory=lambda: np.zeros(60, dtype=np.float32))
    right_mn: np.ndarray = field(default_factory=lambda: np.zeros(60, dtype=np.float32))
    taxels_left_mm: Optional[np.ndarray] = None
    taxels_right_mm: Optional[np.ndarray] = None
    fps: float = 0.0
    timestamp: float = 0.0
    source: str = "disconnected"      # "real" | "sim" | "mock" | "disconnected"
    status_msg: str = "压触未连接"

    @property
    def connected(self) -> bool:
        return bool(self.connected_left or self.connected_right)


@dataclass
class RobotSnapshot:
    """整机实时多模态综合状态快照，支持一键转为标准化纯字典供任何上层项目消费。"""

    robot_id: str = "unknown"
    arm: ArmState = field(default_factory=ArmState)
    gripper: GripperState = field(default_factory=GripperState)
    tactile: TactileFrame = field(default_factory=TactileFrame)
    cameras: Dict[str, CameraFrame] = field(default_factory=dict)
    timestamp: float = field(default_factory=time.perf_counter)
    clock_domain: str = "host.perf_counter"

    def to_state_dict(self, include_images: bool = False) -> Dict[str, Any]:
        """输出与硬件品牌解耦的标准实时状态字典（供采数、6D 标定、VLA、上位机统一消费）。"""
        cams_out: Dict[str, Dict[str, Any]] = {}
        for cname, cf in self.cameras.items():
            entry: Dict[str, Any] = {
                **cf.timing_dict(),
                "serial_number": cf.serial_number,
                "connected": bool(cf.connected),
                "fps": float(cf.fps),
                "timestamp": float(cf.timestamp),
                "intrinsics": cf.intrinsics.to_dict(),
                "status_msg": cf.status_msg,
            }
            if include_images:
                entry["rgb"] = cf.rgb
                entry["depth_m"] = cf.depth_m
            cams_out[cname] = entry

        return {
            "robot_id": self.robot_id,
            "timestamp": float(self.timestamp),
            "clock_domain": self.clock_domain,
            "arm": {
                **self.arm.timing_dict(),
                "timestamp": float(self.arm.timestamp),
                "connected": bool(self.arm.connected),
                "enabled": bool(self.arm.enabled),
                "control_mode": self.arm.control_mode,
                "dof": int(self.arm.dof),
                "joint_positions_rad": list(self.arm.joint_positions_rad),
                "joint_positions_deg": list(self.arm.joint_positions_deg),
                "joint_velocities_rad_s": list(self.arm.joint_velocities_rad_s),
                "joint_torques_nm": list(self.arm.joint_torques_nm),
                "temperatures_c": list(self.arm.temperatures_c),
                "ee_pos_m": list(self.arm.ee_pos_m),
                "ee_rpy_deg": list(self.arm.ee_rpy_deg),
                "grasp_pos_m": list(self.arm.grasp_pos_m),
                "T_base_ee": [list(row) for row in self.arm.T_base_ee],
                "busy": bool(self.arm.busy),
                "poll_hz": float(self.arm.poll_hz),
            },
            "gripper": {
                **self.gripper.timing_dict(),
                "timestamp": float(self.gripper.timestamp),
                "connected": bool(self.gripper.connected),
                "position": float(self.gripper.position),
                "opening_mm": self.gripper.opening_mm,
                "torque_nm": float(self.gripper.torque_nm),
                "temperature_c": float(self.gripper.temperature_c),
                "force_ctrl_state": self.gripper.force_ctrl_state,
                "force_mn": float(self.gripper.force_mn),
                "target_force_mn": float(self.gripper.target_force_mn),
                "kp_cmd": float(self.gripper.kp_cmd),
                "slip_events": int(self.gripper.slip_events),
                "force_ctrl_msg": self.gripper.force_ctrl_msg,
            },
            "tactile": {
                **self.tactile.timing_dict(),
                "timestamp": float(self.tactile.timestamp),
                "connected": bool(self.tactile.connected),
                "connected_left": bool(self.tactile.connected_left),
                "connected_right": bool(self.tactile.connected_right),
                "left_mn": np.asarray(self.tactile.left_mn, dtype=np.float32).tolist(),
                "right_mn": np.asarray(self.tactile.right_mn, dtype=np.float32).tolist(),
                "fps": float(self.tactile.fps),
                "source": self.tactile.source,
                "status_msg": self.tactile.status_msg,
            },
            "cameras": cams_out,
        }
