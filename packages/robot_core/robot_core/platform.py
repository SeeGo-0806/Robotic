"""
robot_core.platform — 跨机器 / 跨接口 / 跨系统统一机器人整机总控入口 (`RobotPlatform`)

上层项目（抓取数据采集 / 6D 位姿标定 / VLA 推理 / 上位机）只需：
```python
from robot_core import RobotPlatform

with RobotPlatform.from_profile("alicia_m_d405_synria.yaml") as bot:
    bot.connect()
    state = bot.get_state_dict(include_images=True)   # 标准跨机实时字典（零厂商绑定！）
    bot.move_cartesian([0.30, 0.0, 0.14], mode="Arch", speed=25.0)
    bot.adaptive_grasp()                              # 最小充分力柔触抓取 + 搬运自动防滑补力
    bot.move_cartesian([0.30, 0.0, 0.22], mode="MoveL", speed=20.0)
    bot.release()
```
换机械臂、换相机、换压触皮肤或换 Linux 系统时，只需换一份 YAML 档案路径，上层业务代码零改动！
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import yaml

# 导入内置适配器完成自动注册（轻量，不提前打开硬件或导入重 SDK）
import robot_core.adapters  # noqa: F401
from robot_core.force_control import (
    TactileFeatures,
    extract_features_from_real_60pt,
)
from robot_core.interfaces import (
    AdapterRegistry,
    ArmAdapter,
    CameraAdapter,
    GripperAdapter,
    TactileAdapter,
)
from robot_core.types import (
    ArmState,
    CameraFrame,
    GripperState,
    RobotSnapshot,
    TactileFrame,
)


PROFILES_DIR = Path(__file__).resolve().parent.parent / "configs" / "profiles"


class RobotPlatform:
    """统一整机运行平台：由 YAML 档案动态装配 Arm / Gripper / Cameras / Tactile 四大适配器。"""

    def __init__(
        self,
        robot_id: str,
        arm: Optional[ArmAdapter] = None,
        gripper: Optional[GripperAdapter] = None,
        cameras: Optional[Dict[str, CameraAdapter]] = None,
        tactile: Optional[TactileAdapter] = None,
        profile_cfg: Optional[Dict[str, Any]] = None,
    ) -> None:
        self.robot_id = str(robot_id)
        self.arm: Optional[ArmAdapter] = arm
        self.gripper: Optional[GripperAdapter] = gripper
        self.cameras: Dict[str, CameraAdapter] = dict(cameras or {})
        self.tactile: Optional[TactileAdapter] = tactile
        self.profile_cfg: Dict[str, Any] = dict(profile_cfg or {})

    def __enter__(self) -> "RobotPlatform":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.disconnect(park_first=True)

    @classmethod
    def from_profile(cls, profile: Union[str, Path, Dict[str, Any]]) -> "RobotPlatform":
        """
        从 YAML 整机档案（支持文件名简写如 'alicia_m_d405_synria.yaml'、绝对路径或字典）装配整机平台。
        """
        if isinstance(profile, dict):
            cfg = dict(profile)
        else:
            p = Path(profile)
            if not p.exists():
                p = PROFILES_DIR / str(profile)
            if not p.exists():
                raise FileNotFoundError(f"找不到机器人整机档案: {profile} (默认目录: {PROFILES_DIR})")
            cfg = yaml.safe_load(p.read_text(encoding="utf-8")) or {}

        robot_id = str(cfg.get("robot_id", "custom_robot"))

        arm_obj: Optional[ArmAdapter] = None
        arm_cfg = cfg.get("arm")
        if isinstance(arm_cfg, dict) and arm_cfg.get("adapter"):
            arm_params = dict(arm_cfg.get("params", {}) or {})
            arm_obj = AdapterRegistry.create_arm(str(arm_cfg["adapter"]), **arm_params)

        grip_obj: Optional[GripperAdapter] = None
        grip_cfg = cfg.get("gripper")
        if isinstance(grip_cfg, dict) and grip_cfg.get("adapter"):
            grip_params = dict(grip_cfg.get("params", {}) or {})
            grip_obj = AdapterRegistry.create_gripper(str(grip_cfg["adapter"]), **grip_params)
            if arm_obj is not None and hasattr(grip_obj, "bind_arm"):
                try:
                    grip_obj.bind_arm(arm_obj)
                except Exception:
                    pass

        tactile_obj: Optional[TactileAdapter] = None
        tac_cfg = cfg.get("tactile")
        if isinstance(tac_cfg, dict) and tac_cfg.get("adapter"):
            tac_params = dict(tac_cfg.get("params", {}) or {})
            tactile_obj = AdapterRegistry.create_tactile(str(tac_cfg["adapter"]), **tac_params)

        cams_obj: Dict[str, CameraAdapter] = {}
        cams_cfg = cfg.get("cameras", {}) or {}
        if isinstance(cams_cfg, dict):
            for cname, cspec in cams_cfg.items():
                if isinstance(cspec, dict) and cspec.get("adapter"):
                    cparams = dict(cspec.get("params", {}) or {})
                    cparams.setdefault("name", str(cname))
                    cams_obj[str(cname)] = AdapterRegistry.create_camera(str(cspec["adapter"]), **cparams)

        return cls(
            robot_id=robot_id,
            arm=arm_obj,
            gripper=grip_obj,
            cameras=cams_obj,
            tactile=tactile_obj,
            profile_cfg=cfg,
        )

    # ------------------------------------------------------------------
    # 生命周期管理：一键连接 / 压触闭环注入 / 防掉落安全断开
    # ------------------------------------------------------------------
    def get_tactile_features(self) -> TactileFeatures:
        if self.tactile is None:
            return TactileFeatures(valid=False)
        fr = self.tactile.get_frame()
        return extract_features_from_real_60pt(
            left_60_mn=fr.left_mn,
            right_60_mn=fr.right_mn,
            connected_left=fr.connected_left,
            connected_right=fr.connected_right,
            taxels_left_mm=fr.taxels_left_mm,
            taxels_right_mm=fr.taxels_right_mm,
            timestamp=fr.timestamp,
        )

    def connect(
        self,
        *,
        connect_cameras: bool = False,
        connect_tactile: bool = True,
        arm_overrides: Optional[Dict[str, Any]] = None,
        tactile_overrides: Optional[Dict[str, Any]] = None,
    ) -> Tuple[bool, Dict[str, str]]:
        """
        按安全顺序连接各子系统：机械臂 -> 压触皮肤 -> 夹爪（自动注入 50 Hz 压触源）-> 可选相机。
        返回 `(all_required_ok, status_report_dict)`。
        """
        report: Dict[str, str] = {}
        ok_all = True

        if self.arm is not None:
            ok, msg = self.arm.connect(**(arm_overrides or {}))
            report["arm"] = msg
            if not ok:
                return False, report

        if connect_tactile and self.tactile is not None:
            ok_t, msg_t = self.tactile.connect(**(tactile_overrides or {}))
            report["tactile"] = msg_t

        if self.gripper is not None:
            kw_g: Dict[str, Any] = {}
            if self.arm is not None:
                kw_g["arm_adapter"] = self.arm
            ok_g, msg_g = self.gripper.connect(**kw_g)
            report["gripper"] = msg_g
            if not ok_g:
                ok_all = False
            if self.tactile is not None and hasattr(self.gripper, "bind_tactile_source"):
                self.gripper.bind_tactile_source(self.get_tactile_features)

        if connect_cameras:
            for cname, cam in self.cameras.items():
                _, msg_c = cam.connect()
                report[f"camera:{cname}"] = msg_c

        return ok_all, report

    def disconnect(self, park_first: bool = True) -> None:
        """安全按序停止力控、相机、压触，再低速停泊断开机械臂。"""
        if self.gripper is not None:
            try:
                self.gripper.stop_force_control()
                self.gripper.disconnect()
            except Exception:
                pass
        for cam in self.cameras.values():
            try:
                cam.disconnect()
            except Exception:
                pass
        if self.tactile is not None:
            try:
                self.tactile.disconnect()
            except Exception:
                pass
        if self.arm is not None:
            try:
                self.arm.disconnect(park_first=park_first)
            except Exception:
                pass

    # ------------------------------------------------------------------
    # 统一上层调用接口（运动 / 最小充分力抓取 / 实时标准状态字典）
    # ------------------------------------------------------------------
    def set_speed(self, speed: float) -> Tuple[float, str]:
        if self.arm is None:
            return float(speed), "none"
        return self.arm.set_speed(speed)

    def estop(self) -> None:
        if self.gripper is not None:
            self.gripper.stop_force_control()
        if self.arm is not None:
            self.arm.estop()

    def safe_park(self) -> bool:
        if self.gripper is not None:
            self.gripper.stop_force_control()
        if self.arm is None:
            return False
        return self.arm.safe_park()

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        if self.arm is None:
            return False
        return self.arm.move_joints(joints_deg, gripper=gripper, speed=speed, wait=wait, timeout_s=timeout_s)

    def move_cartesian(
        self,
        xyz_m: Sequence[float],
        mode: str = "MoveL",
        arch_clearance_m: float = 0.06,
        gripper_end: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 20.0,
    ) -> Tuple[bool, str]:
        if self.arm is None:
            return False, "未配置机械臂适配器"
        return self.arm.move_cartesian(
            xyz_m,
            mode=mode,
            arch_clearance_m=arch_clearance_m,
            gripper_end=gripper_end,
            speed=speed,
            wait=wait,
            timeout_s=timeout_s,
        )

    def zero_tactile(self, wait_s: float = 0.35) -> None:
        if self.tactile is not None and self.tactile.is_connected:
            self.tactile.zero(wait_s=wait_s)

    def adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        """执行最小充分力自适应压触抓取（柔触定初力 + 搬运防滑按需补力）。"""
        if self.gripper is None:
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="未配置夹爪适配器")
        return self.gripper.start_adaptive_grasp(timeout_s=timeout_s)

    def release(self, g_open: float = 950.0, wait: bool = True, timeout_s: float = 4.0) -> GripperState:
        if self.gripper is None:
            return GripperState()
        return self.gripper.release(g_open=g_open, wait=wait, timeout_s=timeout_s)

    def get_snapshot(self) -> RobotSnapshot:
        """一次性采集整机所有子系统的标准化实时状态快照。"""
        arm_st = self.arm.get_state() if self.arm is not None else ArmState()
        grip_st = self.gripper.get_state() if self.gripper is not None else GripperState()
        tac_fr = self.tactile.get_frame() if self.tactile is not None else TactileFrame()
        cam_frs: Dict[str, CameraFrame] = {name: cam.get_frame() for name, cam in self.cameras.items()}
        return RobotSnapshot(
            robot_id=self.robot_id,
            arm=arm_st,
            gripper=grip_st,
            tactile=tac_fr,
            cameras=cam_frs,
            timestamp=time.perf_counter(),
        )

    def get_state_dict(self, include_images: bool = False) -> Dict[str, Any]:
        """
        统一跨机实时状态字典（供上层抓取采数、6D 标定、VLA 策略、上位机直接消费）。
        将 include_images=True 可直接附带各路相机的 rgb (uint8) 与 depth_m (float32)。
        """
        return self.get_snapshot().to_state_dict(include_images=include_images)
