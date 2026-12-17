"""
robot_core — 跨机器 / 跨接口 / 跨系统通用机器人底层控制与传感底座（无 UI，可 pip 安装）

分层职责：
    - Layer 1 (`packages/robot_core`): 硬件抽象协议、S 曲线运动引擎、最小充分力压触力控、YAML 整机装配；
    - Layer 2 (`apps/studio`): 薄 PySide6 交互上位机；
    - Layer 3 (`projects/*`): 抓取采数、模型训练、6D 标定、VLA 部署等上层业务扩展。
"""

from robot_core.force_control import (
    AdaptiveGraspStrategy,
    AdaptiveTactileGripperController,
    GripperForceStatus,
    TactileFeatures,
    TactileGraspProfile,
    TactileGraspProfileManager,
    compute_continuous_strategy,
    extract_features_from_real_60pt,
    extract_features_from_sim_contacts,
)
from robot_core.interfaces import (
    AdapterRegistry,
    ArmAdapter,
    CameraAdapter,
    GripperAdapter,
    TactileAdapter,
)
from robot_core.motion import (
    DEFAULT_FRICTION_RAMP_S,
    DEFAULT_MAX_ACCEL_RAD_S2,
    DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory,
    SCurveProfile,
    user_speed_to_rad_s,
)
from robot_core.platform import PROFILES_DIR, RobotPlatform
from robot_core.types import (
    ArmState,
    CameraFrame,
    CameraIntrinsicsData,
    GripperState,
    RobotSnapshot,
    TactileFrame,
)

__all__ = [
    "RobotPlatform",
    "PROFILES_DIR",
    "AdapterRegistry",
    "ArmAdapter",
    "GripperAdapter",
    "CameraAdapter",
    "TactileAdapter",
    "ArmState",
    "GripperState",
    "CameraFrame",
    "CameraIntrinsicsData",
    "TactileFrame",
    "RobotSnapshot",
    "SCurveProfile",
    "MultiAxisSCurveTrajectory",
    "user_speed_to_rad_s",
    "DEFAULT_MAX_ACCEL_RAD_S2",
    "DEFAULT_MAX_JERK_RAD_S3",
    "DEFAULT_FRICTION_RAMP_S",
    "TactileFeatures",
    "AdaptiveGraspStrategy",
    "GripperForceStatus",
    "TactileGraspProfile",
    "TactileGraspProfileManager",
    "compute_continuous_strategy",
    "extract_features_from_real_60pt",
    "extract_features_from_sim_contacts",
    "AdaptiveTactileGripperController",
]
