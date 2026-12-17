"""
gripper_force_ctrl.py — Studio 薄兼容转发层（单一真相源已下沉至 Layer 1 `packages/robot_core`）

所有连续自适应压触力控核心实现（最小充分力原则：柔触按面积定初力 + 刚度导纳零振荡 +
薄壁屈服防压扁 + 滑移按需补力）统一由 `robot_core.force_control` 维护；
本模块保留完整符号导出，确保上位机 UI、`RealRobotController`、`sim_workers` 及所有旧脚本 100% 向后兼容。
"""

from __future__ import annotations

import sys
from pathlib import Path

_CORE_DIR = str(Path(__file__).resolve().parents[3] / "packages" / "robot_core")
if _CORE_DIR not in sys.path:
    sys.path.insert(0, _CORE_DIR)

from robot_core.force_control import (  # noqa: E402, F401
    DEFAULT_TACTILE_PROFILE_YAML,
    TACTILE_PROFILE_YAML,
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

__all__ = [
    "DEFAULT_TACTILE_PROFILE_YAML",
    "TACTILE_PROFILE_YAML",
    "TactileFeatures",
    "AdaptiveGraspStrategy",
    "GripperForceStatus",
    "TactileGraspProfile",
    "TactileGraspProfileManager",
    "extract_features_from_real_60pt",
    "extract_features_from_sim_contacts",
    "compute_continuous_strategy",
    "AdaptiveTactileGripperController",
]
