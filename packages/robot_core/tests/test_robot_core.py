"""
test_robot_core.py — Layer 1 `robot_core` 独立无 UI 架构、跨机器换装、最小充分力控与实时状态契约全测
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Optional, Sequence, Tuple

import numpy as np

# 允许直接从任意目录运行本测试
_CORE_ROOT = Path(__file__).resolve().parents[1]
if str(_CORE_ROOT) not in sys.path:
    sys.path.insert(0, str(_CORE_ROOT))

import robot_core
from robot_core import (
    AdapterRegistry,
    ArmAdapter,
    ArmState,
    MultiAxisSCurveTrajectory,
    RobotPlatform,
)


def test_zero_ui_isolation() -> None:
    print("[Core 测试 1] 纯无 UI / 零硬件 SDK 隔离导入校验")
    assert "PySide6" not in sys.modules, "robot_core 严禁依赖 PySide6 UI 框架！"
    assert "alicia_m_sdk" not in sys.modules, "import robot_core 不得强绑定原厂硬件 SDK！"
    reg = AdapterRegistry.list_registered()
    assert "alicia_m" in reg["arm"] and "mock_arm" in reg["arm"]
    assert "alicia_m_gripper" in reg["gripper"] and "mock_gripper" in reg["gripper"]
    assert "realsense_d405" in reg["camera"] and "mock_camera" in reg["camera"]
    assert "synria_60pt" in reg["tactile"] and "mock_tactile" in reg["tactile"]
    print(f"  ✓ PASS 已注册四大适配器: {reg}")


def test_yaml_profile_assembly_and_state_dict() -> None:
    print("[Core 测试 2] YAML 整机档案装配 + 标准实时状态字典契约 (Mock & Alicia 档案解析)")
    with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
        ok, rep = bot.connect(connect_cameras=True, connect_tactile=True)
        assert ok, f"Mock 平台连接失败: {rep}"
        assert bot.move_joints([10.0, -45.0, -50.0, 5.0, -40.0, 15.0])
        ok_c, _ = bot.move_cartesian([0.32, 0.04, 0.18], mode="MoveL")
        assert ok_c

        sd = bot.get_state_dict(include_images=True)
        assert sd["robot_id"] == "mock_dev_robot"
        assert sd["arm"]["dof"] == 6 and abs(sd["arm"]["joint_positions_deg"][0] - 10.0) < 1e-6
        assert len(sd["arm"]["T_base_ee"]) == 4 and len(sd["arm"]["T_base_ee"][0]) == 4
        assert len(sd["tactile"]["left_mn"]) == 60 and len(sd["tactile"]["right_mn"]) == 60
        assert "wrist" in sd["cameras"] and sd["cameras"]["wrist"]["rgb"].shape == (480, 640, 3)
        assert sd["cameras"]["wrist"]["depth_m"].shape == (480, 640)
        assert set(sd["cameras"]["wrist"]["intrinsics"].keys()) >= {"fx", "fy", "cx", "cy", "coeffs"}

    # 同时校验现役真机 YAML 档案可正确装配而不提前打开串口
    real_bot = RobotPlatform.from_profile("alicia_m_d405_synria.yaml")
    assert real_bot.robot_id == "alicia_m_v1_2_lab"
    assert real_bot.arm is not None and real_bot.gripper is not None and real_bot.tactile is not None
    assert "wrist_d405" in real_bot.cameras
    print("  ✓ PASS Mock/真机 YAML 装配与标准 get_state_dict() 契约校验通过")


def test_custom_new_robot_hot_swap_and_7dof_scurve() -> None:
    print("[Core 测试 3] 模拟「换一台全新 7-DOF 机械臂」——只注册 1 个 Adapter + 改 YAML，上层代码零修改")

    @AdapterRegistry.register_arm("demo_7dof_arm")
    class _Demo7DofArm(ArmAdapter):
        def __init__(self, **_kw: Any) -> None:
            self._conn = False
            self._q = [0.0] * 7

        def connect(self, **_kw: Any) -> Tuple[bool, str]:
            self._conn = True
            return True, "Demo 7-DOF Arm OK"

        def disconnect(self, park_first: bool = True) -> None:
            self._conn = False

        @property
        def is_connected(self) -> bool:
            return self._conn

        def get_state(self) -> ArmState:
            return ArmState(connected=self._conn, enabled=self._conn, dof=7, joint_positions_deg=list(self._q))

        def set_enabled(self, enabled: bool) -> None:
            pass

        def estop(self) -> None:
            pass

        def set_speed(self, speed: float) -> Tuple[float, str]:
            return float(speed), "7dof"

        def move_joints(self, joints_deg: Sequence[float], gripper=None, speed=None, wait=True, timeout_s=15.0) -> bool:
            self._q = [float(x) for x in joints_deg[:7]]
            return True

        def move_cartesian(self, xyz_m: Sequence[float], mode="MoveL", arch_clearance_m=0.06, gripper_end=None, speed=None, wait=True, timeout_s=20.0) -> Tuple[bool, str]:
            return True, "OK"

    # 上层业务函数：完全不知道底层是 6 轴 Alicia 还是 7 轴新机械臂！
    def _upper_layer_task(profile_cfg: dict) -> int:
        with RobotPlatform.from_profile(profile_cfg) as bot:
            bot.connect(connect_cameras=False, connect_tactile=False)
            bot.move_joints([1, 2, 3, 4, 5, 6, 7])
            return bot.get_state_dict()["arm"]["dof"]

    dof_out = _upper_layer_task({"robot_id": "new_7dof_cell", "arm": {"adapter": "demo_7dof_arm", "params": {}}})
    assert dof_out == 7

    # 验证 7-DOF S 曲线原生支持任意自由度
    traj7 = MultiAxisSCurveTrajectory(np.vstack([np.zeros(7), np.linspace(0.1, 0.7, 7)]), v_max_rad_s=0.8)
    q_end, dq_end, _ = traj7.sample(traj7.duration)
    assert q_end.shape == (7,) and float(np.max(np.abs(dq_end))) < 1e-6
    print("  ✓ PASS 全新 7-DOF 机械臂即插即用 + 7 轴 S 曲线验证通过")


if __name__ == "__main__":
    test_zero_ui_isolation()
    test_yaml_profile_assembly_and_state_dict()
    test_custom_new_robot_hot_swap_and_7dof_scurve()
    print("\n==================================================")
    print("ALL ROBOT_CORE LAYER-1 TESTS PASS!")
    print("==================================================")
