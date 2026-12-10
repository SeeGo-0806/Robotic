"""
virtual_alicia_m.py — 100% 兼容原厂 alicia_m_sdk 接口的离线虚拟机械臂

设计目的：
    1. 加载本地真实模型 `synriard` 中的 Alicia_M v1.2 follower URDF（与实验室硬件 1.0.2 完全一致）
    2. 复用 `alicia_m_sdk` 内置的 RoboCore 正/逆运动学（FK / IK）与轨迹规划
    3. 所有常用方法名、参数、返回类型与原厂 `alicia_m_sdk.create_robot()` 保持一致：
         - get_robot_state("all" / "joint" / "joint_gripper" / "version" / "status")
         - set_robot_state(target_joints=..., gripper_value=..., joint_format="deg", speed=..., kp=..., kd=...)
         - set_gripper_target("open" / "close" / 500)
         - go_home(speed=15)
         - get_pose() / compute_forward_kinematics() / set_pose()
         - initialize_mit_gains() / switch_mode() / enable_robot() / disable_robot() / torque_control()

    因此：离线练习写好的代码，回实验室上真机时【只需改连接那 1 行】：
        离线：robot = create_virtual_robot()
        真机：robot = alicia_m_sdk.create_robot(port="COM9")
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Dict, List, Optional, Union

import numpy as np

from alicia_m_sdk.integrations.robocore import kinematics as _sdk_kin
from alicia_m_sdk.integrations.robocore import planning as _sdk_plan
from alicia_m_sdk.types.enums import ControlMode
from alicia_m_sdk.types.state import JointState, RobotStatus, VersionInfo
from alicia_m_sdk.utils.model_resolver import load_robot_model


class VirtualAliciaM:
    """离线虚拟 Alicia-M 操作臂（接口与 SynriaRobotAPI 保持一致）"""

    def __init__(
        self,
        version: str = "v1_2",
        variant: str = "follower",
        control_mode: str = "mit",
        backend: str = "numpy",
        object_contact_gripper: float = 420.0,
    ) -> None:
        self.version = version
        self.variant = variant
        self.control_mode: ControlMode = ControlMode(control_mode.lower())
        self.object_contact_gripper = float(object_contact_gripper)

        # 加载与真机完全一致的本地 URDF 模型 (synriard)
        self.robot_model = load_robot_model(
            version=version,
            variant=variant,
            backend=backend,
            base_link="base_link",
            end_link="tool0",
        )
        if self.robot_model is None:
            raise RuntimeError("无法加载本地 Alicia_M URDF 模型，请检查 synriard 与 robocore 安装。")

        # 读取真实 URDF 6 关节限位 (rad)
        self.joint_limits_min = np.asarray(self.robot_model.dof_limits_min[:6], dtype=np.float64)
        self.joint_limits_max = np.asarray(self.robot_model.dof_limits_max[:6], dtype=np.float64)

        # 内部虚拟状态
        self._connected = True
        self._enabled = True
        self._torque_on = True
        self._joints_rad = np.zeros(6, dtype=np.float64)
        self._gripper = 1000.0  # 0=闭, 1000=全开
        self._kp = [150.0] * 7
        self._kd = [2.0] * 7
        self._on_update: Optional[Callable[[], None]] = None

        # 虚拟 6x10 压触传感器高斯核（用于模拟指腹接触压力图）
        yy, xx = np.mgrid[0:6, 0:10]
        self._tactile_kernel = np.exp(
            -((yy - 2.5) ** 2 / 3.0 + (xx - 4.5) ** 2 / 6.0)
        ).astype(np.float32)

    def set_update_callback(self, callback: Optional[Callable[[], None]]) -> None:
        """供可视化上位机注册刷新回调，每次状态变化自动更新 3D 视图"""
        self._on_update = callback

    def _notify(self) -> None:
        if self._on_update is not None:
            self._on_update()

    # ------------------------------------------------------------------
    # 上下文管理与连接（与 alicia_m_sdk.create_robot() 一致）
    # ------------------------------------------------------------------
    def __enter__(self) -> "VirtualAliciaM":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.disconnect()

    def connect(self, timeout: float = 5.0) -> bool:
        self._connected = True
        return True

    def is_connected(self) -> bool:
        return self._connected

    def disconnect(self) -> None:
        self._connected = False

    # ------------------------------------------------------------------
    # 状态读取：get_robot_state() / print_state()
    # ------------------------------------------------------------------
    def get_robot_state(self, info_type: str = "joint_gripper") -> Any:
        if info_type == "version":
            return VersionInfo(
                serial_number="AMFS-VIRTUAL-V12",
                hardware_version="102",
                firmware_version="1.0.8-sim",
                product_type="AM",
                device_type="F",
            )
        if info_type == "status":
            return RobotStatus(
                is_locked=self._enabled and self._torque_on,
                is_synced=False,
                has_motor_error=False,
                gripper_torque_locked=self._enabled,
            )
        if info_type == "control_mode":
            val = 0x01 if self.control_mode == ControlMode.MIT else 0x00
            name = self.control_mode.value.upper()
            modes = [{"name": name, "value": val} for _ in range(6)]
            modes.append({"name": "MIT", "value": 0x01})
            return modes
        if info_type == "joint":
            return self._joints_rad.tolist()
        if info_type == "joint_gripper":
            return {
                "angles": self._joints_rad.tolist(),
                "gripper": float(self._gripper),
            }
        if info_type == "velocity":
            return [0.0] * 7
        if info_type == "torque":
            return [0.0] * 7
        if info_type == "all":
            return JointState(
                angles=self._joints_rad.tolist(),
                gripper=float(self._gripper),
                timestamp=time.perf_counter(),
                run_status=0,
                velocities=[0.0] * 7,
                torques=[0.0] * 7,
                kps=list(self._kp),
                kds=list(self._kd),
                linear_vels=[0.0] * 7,
                temperatures=[32.0] * 7,
            )
        raise ValueError(f"不支持的 info_type: {info_type}")

    def print_state(self, continuous: bool = False, output_format: str = "deg") -> None:
        angles = np.rad2deg(self._joints_rad) if output_format == "deg" else self._joints_rad
        unit = "deg" if output_format == "deg" else "rad"
        print(f"[VirtualAliciaM] 关节({unit}): {np.round(angles, 2).tolist()} | 夹爪: {self._gripper:.1f}/1000")

    # ------------------------------------------------------------------
    # 系统控制：mode / enable / disable / torque / MIT gains
    # ------------------------------------------------------------------
    def switch_mode(self, mode: str) -> bool:
        self.control_mode = ControlMode(mode.lower())
        return True

    def enable_robot(self) -> bool:
        self._enabled = True
        self._torque_on = True
        return True

    def disable_robot(self) -> bool:
        self._enabled = False
        self._torque_on = False
        return True

    def torque_control(self, command: str, joints: Optional[List[int]] = None) -> bool:
        cmd = command.lower()
        self._torque_on = cmd == "on"
        if not self._torque_on:
            self._kp = [0.0] * 7
        else:
            self._kp = [150.0] * 7
        return True

    def initialize_mit_gains(
        self,
        kp: Optional[Union[float, List[float]]] = None,
        kd: Optional[Union[float, List[float]]] = None,
        torque: Optional[Union[float, List[float]]] = None,
        vel_ref: Optional[Union[float, List[float]]] = None,
        duration: float = 0.2,
        frequency_hz: float = 50.0,
        read_timeout: float = 1.0,
    ) -> bool:
        if kp is not None:
            self._kp = [float(kp)] * 7 if isinstance(kp, (int, float)) else [float(x) for x in kp[:7]]
        if kd is not None:
            self._kd = [float(kd)] * 7 if isinstance(kd, (int, float)) else [float(x) for x in kd[:7]]
        return True

    # ------------------------------------------------------------------
    # 运动控制：set_robot_state() / set_gripper_target() / go_home()
    # ------------------------------------------------------------------
    def _clamp_joints(self, q_rad: np.ndarray) -> np.ndarray:
        return np.clip(q_rad, self.joint_limits_min, self.joint_limits_max)

    def set_robot_state(
        self,
        target_joints: Optional[List[float]] = None,
        gripper_value: Optional[float] = None,
        joint_format: str = "deg",
        speed: float = 40.0,
        gripper_speed: float = 100.0,
        wait_for_completion: bool = True,
        use_interpolation: bool = True,
        kp: Optional[Union[float, List[float]]] = None,
        kd: Optional[Union[float, List[float]]] = None,
        torque: Optional[Union[float, List[float]]] = None,
        vel_ref: Optional[Union[float, List[float]]] = None,
        **kwargs,
    ) -> bool:
        if not self._enabled:
            print("[VirtualAliciaM] 警告：机械臂当前处于失能状态（红灯），忽略运动指令！")
            return False

        if kp is not None:
            self._kp = [float(kp)] * 7 if isinstance(kp, (int, float)) else [float(x) for x in kp[:7]]
        if kd is not None:
            self._kd = [float(kd)] * 7 if isinstance(kd, (int, float)) else [float(x) for x in kd[:7]]

        q_start = self._joints_rad.copy()
        g_start = self._gripper

        if target_joints is not None:
            arr = np.asarray(target_joints, dtype=np.float64)
            q_end = np.deg2rad(arr) if joint_format == "deg" else arr
            q_end = self._clamp_joints(q_end)
        else:
            q_end = q_start.copy()

        g_end = float(np.clip(gripper_value, 0.0, 1000.0)) if gripper_value is not None else g_start

        if wait_for_completion and use_interpolation:
            max_delta_deg = float(np.max(np.abs(np.rad2deg(q_end - q_start))))
            g_delta = abs(g_end - g_start)
            steps = max(1, int(max(max_delta_deg / max(speed * 0.25, 2.0), g_delta / max(gripper_speed * 0.6, 20.0))))
            steps = min(steps, 40)
            for i in range(1, steps + 1):
                t = i / steps
                # 平滑三次多项式插值 s(t) = 3t^2 - 2t^3
                s = 3 * t * t - 2 * t * t * t
                self._joints_rad = q_start + s * (q_end - q_start)
                self._gripper = g_start + s * (g_end - g_start)
                self._notify()
                if steps > 1:
                    time.sleep(0.015)
        else:
            self._joints_rad = q_end
            self._gripper = g_end
            self._notify()

        return True

    def set_gripper_target(
        self,
        command: Optional[str] = None,
        value: Optional[float] = None,
        wait_for_completion: bool = True,
    ) -> bool:
        if command == "open":
            target = 1000.0
        elif command == "close":
            target = 0.0
        elif value is not None:
            target = float(value)
        else:
            raise ValueError("请提供 command ('open'/'close') 或 value (0~1000)")
        return self.set_robot_state(gripper_value=target, wait_for_completion=wait_for_completion)

    def go_home(self, speed: float = 40.0, gripper_speed: float = 100.0) -> bool:
        return self.set_robot_state(
            target_joints=[0.0] * 6,
            joint_format="rad",
            speed=speed,
            gripper_speed=gripper_speed,
            wait_for_completion=True,
        )

    # ------------------------------------------------------------------
    # 正/逆运动学与轨迹规划（直接调用原厂 alicia_m_sdk 内置 RoboCore！）
    # ------------------------------------------------------------------
    def compute_forward_kinematics(self, joints: List[float], joint_format: str = "rad") -> Dict[str, Any]:
        q_rad = np.deg2rad(joints).tolist() if joint_format == "deg" else list(joints)
        return _sdk_kin.compute_forward_kinematics(self.robot_model, q_rad)

    def get_pose(self) -> Dict[str, Any]:
        return self.compute_forward_kinematics(self._joints_rad.tolist(), joint_format="rad")

    def set_pose(
        self,
        target_pose,
        method: str = "dls",
        execute: bool = True,
        speed: float = 20.0,
        **ik_params,
    ) -> Dict[str, Any]:
        ik_res = _sdk_kin.compute_inverse_kinematics(
            self.robot_model,
            target_pose=target_pose,
            q_init=self._joints_rad.tolist(),
            method=method,
            **ik_params,
        )
        if ik_res.get("success") and execute:
            q_sol = np.asarray(ik_res["q"], dtype=np.float64)[:6]
            self.set_robot_state(
                target_joints=q_sol.tolist(),
                joint_format="rad",
                speed=speed,
                wait_for_completion=True,
            )
        return ik_res

    def plan_joint_trajectory(self, waypoints: List[List[float]], planner_type: str = "b_spline", **kwargs) -> Dict[str, Any]:
        return _sdk_plan.plan_joint_trajectory(waypoints, planner_type=planner_type, **kwargs)

    # ------------------------------------------------------------------
    # 辅助：供 3D 可视化上位机使用的连杆位姿与虚拟压触矩阵
    # ------------------------------------------------------------------
    def get_link_transforms(self) -> Dict[str, np.ndarray]:
        """返回 URDF 中所有连杆（base_link ~ tool0）在世界坐标系下的 4x4 位姿矩阵"""
        import robocore as rc
        from robocore.utils.backend import to_numpy

        prev = getattr(rc, "get_backend", lambda: "numpy")()
        try:
            if prev != "numpy":
                rc.set_backend("numpy")
            fk_dict = self.robot_model.fk(self._joints_rad)
            return {k: to_numpy(v) for k, v in fk_dict.items()}
        finally:
            if prev and prev != "numpy":
                rc.set_backend(prev)

    def get_virtual_tactile(self) -> np.ndarray:
        """返回模拟的 6x10 触觉压力矩阵 (mN)，夹爪闭合到阈值以下触发虚拟接触"""
        noise = np.random.uniform(0.0, 2.0, size=(6, 10)).astype(np.float32)
        if self._gripper < self.object_contact_gripper:
            squeeze = self.object_contact_gripper - self._gripper
            return self._tactile_kernel * (squeeze * 3.5) + noise
        return noise


def create_virtual_robot(
    version: str = "v1_2",
    control_mode: str = "mit",
    object_contact_gripper: float = 420.0,
) -> VirtualAliciaM:
    """
    离线仿真入口（对应真机的 `alicia_m_sdk.create_robot(port="COM9")`）。
    """
    return VirtualAliciaM(
        version=version,
        variant="follower",
        control_mode=control_mode,
        object_contact_gripper=object_contact_gripper,
    )
