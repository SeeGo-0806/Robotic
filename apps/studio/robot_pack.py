"""
robot_pack.py — Alicia-M v1.2 统一底层控制工程包（V5.3 供下游抓取 / VLA / 采集 / 部署项目直接 import）

设计定位：
    将已经过真机 90+ 分验证的底层控制能力封装为一个简洁、可靠、自带硬件安全护栏的单一入口类 `AliciaControlPack`，
    下游项目（如 `projects/grasp/03_inference_deploy/` 或未来的 VLA/RL 部署脚本）无需重复实现底层控制，只需：

    ```python
    from studio.robot_pack import AliciaControlPack

    with AliciaControlPack() as pack:
        pack.connect(arm_port="COM9", auto_probe_tactile=True)
        pack.move_cartesian([0.30, 0.0, 0.14], mode="Arch", speed=25.0)
        st = pack.adaptive_grasp()                 # 自动轻触 -> 0.35s 刚度/形变辨识 -> 50 Hz 恒力导纳
        pack.move_cartesian([0.30, 0.0, 0.22], mode="MoveL", speed=20.0)  # 搬运全程自动保力 + 防滑补力！
        pack.release()
    ```

内置 4 大真机底层基建：
    1. SysID 真实动力学前馈（重力 + 末端 D405/压触负载 + 静摩擦 + 惯量）；
    2. 8 段速度区间自动调参表（11-15 ~ 46-50，0.00~0.12 mm 零下坠）；
    3. 7 段限加加速度 S 曲线柔顺缓启引擎（高速起步零卡顿零甩抖）；
    4. 50 Hz 连续自适应压触力控（自动适应硬物/软弹/易形变薄壁 + 搬运防滑补力 + 过载/过温保护）。
"""

from __future__ import annotations

import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from studio.core.safety_guard import SafetyGuard
from studio.core.trajectory_planner import TrajectoryPlanner
from studio.drivers.real_robot_worker import RealRobotController, RobotTelemetry
from studio.drivers.tactile_driver import TactileDriverWorker, TactileSnapshot
from studio.tactile.finger_tactile import AliciaMFingerTactileMapper
from studio.tactile.gripper_force_ctrl import (
    GripperForceStatus,
    TactileFeatures,
    TactileGraspProfile,
    TactileGraspProfileManager,
    extract_features_from_real_60pt,
)


class AliciaControlPack:
    """Alicia-M v1.2 一站式底层控制封装（含防掉落上下文管理与安全停泊）。"""

    def __init__(
        self,
        safety: Optional[SafetyGuard] = None,
        tactile_profile: Optional[TactileGraspProfile] = None,
    ) -> None:
        self.safety: SafetyGuard = safety or SafetyGuard.load()
        self.robot: RealRobotController = RealRobotController(self.safety)
        self.tactile: TactileDriverWorker = TactileDriverWorker()
        self.profile_mgr: TactileGraspProfileManager = TactileGraspProfileManager()
        if tactile_profile is not None:
            self.robot.reload_tactile_profile(tactile_profile)

        self._tactile_mapper: Optional[AliciaMFingerTactileMapper] = None
        self._planner: Optional[TrajectoryPlanner] = None
        self._connected: bool = False

    def __enter__(self) -> "AliciaControlPack":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.disconnect(park_first=True)

    # ------------------------------------------------------------------
    # 懒加载辅助组件（避免无头/轻脚本启动慢）
    # ------------------------------------------------------------------
    def _ensure_tactile_mapper(self) -> Optional[AliciaMFingerTactileMapper]:
        if self._tactile_mapper is None:
            try:
                self._tactile_mapper = AliciaMFingerTactileMapper(resolution_mm=1.0)
            except Exception:
                self._tactile_mapper = None
        return self._tactile_mapper

    def _ensure_planner(self) -> TrajectoryPlanner:
        if self._planner is None:
            self.robot._ensure_fk()
            self._planner = TrajectoryPlanner(self.robot._fk_model, self.safety)
        return self._planner

    def get_tactile_features(self) -> TactileFeatures:
        """读取最新一帧压触传感器统一物理特征（供 50 Hz 闭环力控与外部策略直接查询）。"""
        snap = self.tactile.get_snapshot()
        mapper = self._ensure_tactile_mapper()
        tx_l = mapper.taxels.get("left") if mapper is not None else None
        tx_r = mapper.taxels.get("right") if mapper is not None else None
        return extract_features_from_real_60pt(
            left_60_mn=snap.left_60_mn,
            right_60_mn=snap.right_60_mn,
            connected_left=snap.connected_left,
            connected_right=snap.connected_right,
            taxels_left_mm=tx_l,
            taxels_right_mm=tx_r,
            timestamp=snap.timestamp,
        )

    # ------------------------------------------------------------------
    # 连接与安全断开
    # ------------------------------------------------------------------
    def connect(
        self,
        arm_port: str = "COM9",
        arm_version: str = "auto",
        tactile_left_port: str = "",
        tactile_left_slave: int = 1,
        tactile_right_port: str = "",
        tactile_right_slave: int = 2,
        tactile_baudrate: int = 4_000_000,
        auto_probe_tactile: bool = False,
        zero_tactile_on_connect: bool = True,
        timeout_sec: float = 12.0,
    ) -> Tuple[bool, str]:
        """连接真机机械臂与压触电子皮肤，并自动注入 50 Hz 闭环压触源。"""
        ok, msg = self.robot.connect(port=arm_port, version=arm_version, timeout_sec=timeout_sec)
        if not ok:
            return False, msg

        lp = str(tactile_left_port).strip()
        rp = str(tactile_right_port).strip()
        ls = int(tactile_left_slave)
        rs = int(tactile_right_slave)
        baud = int(tactile_baudrate)

        if auto_probe_tactile and not lp and not rp:
            found = TactileDriverWorker.probe_ports(exclude_ports=("COM7", str(arm_port).upper()))
            if found:
                lp = str(found[0]["port"])
                ls = int(found[0]["slave"])
                baud = int(found[0]["baudrate"])
                if len(found) >= 2:
                    rp = str(found[1]["port"])
                    rs = int(found[1]["slave"])

        if lp or rp:
            self.tactile.start(
                left_port=lp,
                left_slave=ls,
                right_port=rp,
                right_slave=rs,
                baudrate=baud,
            )
            # 等待首帧连接稳定（最多 1.8s）
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < 1.8:
                if self.tactile.is_connected:
                    break
                time.sleep(0.05)
            if zero_tactile_on_connect and self.tactile.is_connected:
                self.tactile.trigger_zero()
                time.sleep(0.35)

        self.robot.attach_tactile_source(self.get_tactile_features)
        self._connected = True
        tac_note = self.tactile.status_message if (lp or rp) else "未启用压触串口"
        return True, f"{msg} | 压触: {tac_note}"

    def zero_tactile(self, wait_s: float = 0.35) -> None:
        """空载时对压触电子皮肤执行一次动态归零。"""
        if self.tactile.is_connected:
            self.tactile.trigger_zero()
            if wait_s > 0:
                time.sleep(float(wait_s))

    def safe_park(self) -> bool:
        """低速安全停泊回安全收纳位（先退出力控并张开夹爪防掉落）。"""
        if not self.robot.is_connected:
            return False
        self.robot.stop_adaptive_grasp()
        return self.move_joints(self.safety.safe_park_joints_deg, gripper=900.0, speed=15.0, wait=True)

    def disconnect(self, park_first: bool = True) -> None:
        """安全退出压触力控、低速停泊机械臂并释放串口资源。"""
        try:
            self.robot.stop_adaptive_grasp()
        except Exception:
            pass
        try:
            self.robot.disconnect(park_first=park_first)
        except Exception:
            pass
        try:
            self.tactile.stop()
        except Exception:
            pass
        self._connected = False

    # ------------------------------------------------------------------
    # 丝滑 S 曲线运动指令（自动查表切换速度段 MIT 参数 + 零 -Z 下坠）
    # ------------------------------------------------------------------
    def set_speed(self, speed: float) -> Tuple[float, str]:
        safe_spd, band, _, _, _ = self.robot.set_speed(speed, auto_schedule=True)
        return safe_spd, band

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        """关节空间 7 段限加加速度 S 曲线柔顺运动（支持搬运期间保持压触恒力）。"""
        if speed is not None:
            self.robot.set_speed(speed, auto_schedule=True)
        done_evt = threading.Event()
        res_holder = [False]

        def _cb(ok: bool) -> None:
            res_holder[0] = bool(ok)
            done_evt.set()

        self.robot.send_joint_target(
            joints_deg=joints_deg,
            gripper=gripper,
            speed=speed,
            wait_done=wait,
            on_done=_cb if wait else None,
        )
        if not wait:
            return True
        done_evt.wait(timeout=timeout_s)
        return res_holder[0]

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
        """笛卡尔空间 MoveL / Arch 安全轨迹规划 + 100 Hz S 曲线 MIT 流控（全程防撞桌 + 搬运自动保力防滑）。"""
        if speed is not None:
            self.robot.set_speed(speed, auto_schedule=True)

        planner = self._ensure_planner()
        tel = self.robot.get_telemetry()
        q_start_rad = np.deg2rad(tel.angles_deg)
        plan = planner.plan_cartesian(
            q_start_rad=q_start_rad,
            target_xyz=np.asarray(xyz_m, dtype=np.float64),
            mode=mode,
            arch_clearance_m=arch_clearance_m,
            safety_block_enabled=self.safety.block_unsafe,
        )
        if not plan.ok:
            return False, plan.reason

        q_path_deg = [np.rad2deg(q).tolist() for q in plan.q_path_rad]
        done_evt = threading.Event()
        res_holder = [False]

        def _cb(ok: bool) -> None:
            res_holder[0] = bool(ok)
            done_evt.set()

        self.robot.stream_joint_path(
            q_path_deg=q_path_deg,
            gripper_end=gripper_end,
            speed=speed,
            on_done=_cb if wait else None,
        )
        if not wait:
            return True, f"{mode} 已下发 ({len(q_path_deg)} 节点)"
        done_evt.wait(timeout=timeout_s)
        return res_holder[0], ("到位" if res_holder[0] else "路径中断或超时")

    # ------------------------------------------------------------------
    # V5.3 连续自适应压触抓取 / 松开 / 状态查询
    # ------------------------------------------------------------------
    def adaptive_grasp(self, timeout_s: float = 8.0) -> GripperForceStatus:
        """
        执行一次全自动连续自适应压触抓取，阻塞等待直至进入 HOLDING（恒力保持）/ EMPTY / SAFETY_STOP。
        进入 HOLDING 后，后台 50 Hz 闭环会持续维持恒力，并在随后 `move_cartesian` 搬运时自动防滑补力！
        """
        done_evt = threading.Event()
        holder: List[GripperForceStatus] = []

        def _on_done(st: GripperForceStatus) -> None:
            holder.append(st)
            done_evt.set()

        self.robot.start_adaptive_grasp(on_done=_on_done)
        done_evt.wait(timeout=timeout_s)
        if holder:
            return holder[-1]
        return self.robot.get_gripper_force_status()

    def release(self, g_open: float = 950.0, wait: bool = True, timeout_s: float = 4.0) -> GripperForceStatus:
        """平稳松开物体并退出压触恒力闭环。"""
        self.robot.release_adaptive_grasp(g_open=g_open)
        if wait:
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < timeout_s:
                st = self.robot.get_gripper_force_status()
                if st.state == "IDLE":
                    return st
                time.sleep(0.05)
        return self.robot.get_gripper_force_status()

    def get_state(self) -> Dict[str, Any]:
        """一次性获取机械臂遥测、压触快照与力控状态的综合字典（供高层策略/VLA 观测直接消费）。"""
        tel: RobotTelemetry = self.robot.get_telemetry()
        tac: TactileSnapshot = self.tactile.get_snapshot()
        fc: GripperForceStatus = self.robot.get_gripper_force_status()
        return {
            "connected": tel.connected,
            "enabled": tel.enabled,
            "control_mode": tel.control_mode,
            "angles_deg": list(tel.angles_deg),
            "velocities_deg_s": list(tel.velocities_deg_s),
            "torques_nm": list(tel.torques_nm),
            "temperatures_c": list(tel.temperatures_c),
            "gripper": float(tel.gripper),
            "grasp_pos_m": list(tel.grasp_pos),
            "tool_pos_m": list(tel.tool_pos),
            "tool_rpy_deg": list(tel.tool_rpy_deg),
            "tactile_connected": bool(tac.connected_left or tac.connected_right),
            "tactile_connected_left": bool(tac.connected_left),
            "tactile_connected_right": bool(tac.connected_right),
            "tactile_left_60_mn": tac.left_60_mn.tolist(),
            "tactile_right_60_mn": tac.right_60_mn.tolist(),
            "gripper_force_state": fc.state,
            "gripper_force_mn": fc.force_mn,
            "gripper_target_force_mn": fc.target_force_mn,
            "gripper_kp7": fc.kp7_cmd,
            "gripper_slip_events": fc.slip_events,
            "gripper_force_msg": fc.message,
        }
