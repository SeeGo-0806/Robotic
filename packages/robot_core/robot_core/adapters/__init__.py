"""内置适配器自动注册入口（仅做轻量类注册，真正硬件 SDK 延迟到 connect() 时按需加载）。"""

from robot_core.adapters.alicia_m import AliciaMArmAdapter, AliciaMGripperAdapter
from robot_core.adapters.mock_sim import (
    MockArmAdapter,
    MockCameraAdapter,
    MockGripperAdapter,
    MockTactileAdapter,
)
from robot_core.adapters.realsense_d405 import RealSenseD405Adapter
from robot_core.adapters.synria_tactile import SynriaTactileAdapter

__all__ = [
    "AliciaMArmAdapter",
    "AliciaMGripperAdapter",
    "RealSenseD405Adapter",
    "SynriaTactileAdapter",
    "MockArmAdapter",
    "MockGripperAdapter",
    "MockCameraAdapter",
    "MockTactileAdapter",
]
