"""
robot_core.adapters.alicia_m — Alicia-M v1.2 机械臂 + 集成夹爪标准适配器

直接复用已经过真机 90+ 分验证的 `RealRobotController`（SysID 全项物理前馈 + 8 档速度 MIT 自动调度 +
7 段 S 曲线柔顺缓启 + FW108 M7 12u 迟滞门控 + 搬运同帧 50 Hz 压触保力防滑），
向上完整实现跨机 `ArmAdapter` 与 `GripperAdapter` 契约！
"""

from __future__ import annotations

import inspect
import math
import threading
import time
from typing import Any, Callable, List, Optional, Sequence, Tuple

import numpy as np

from robot_core.action_result import (
    ActionErrorCode,
    ActionResult,
    ActionSettlement,
    ActionSource,
    ActionStatus,
    CompletionLevel,
    ExecutionStopped,
)
from robot_core.force_control import GripperForceStatus, TactileFeatures
from robot_core.interfaces import (
    AdapterRegistry,
    ArmAdapter,
    GripperAdapter,
    _parse_optional_finite,
    _parse_required_finite,
    _parse_required_finite_seq,
    _parse_timeout_s,
)
from robot_core.types import ArmState, GripperState


def _reject_code_for_ctrl(ctrl: Any) -> ActionErrorCode:
    if getattr(ctrl, "last_reject_reason", None) == "queue_full":
        return ActionErrorCode.QUEUE_FULL
    return ActionErrorCode.SUBMISSION_FAILED


def _dispatch_with_callback(
    settlement: ActionSettlement,
    dispatch_fn: Callable[[Optional[Callable[[bool], None]]], Any],
    *,
    wait: bool,
    timeout_s: float,
    details: dict[str, Any],
    submit_msg: str,
    success_msg: str,
    fail_msg: str,
    timeout_msg: str,
    reject_msg: str,
    reject_code_fn: Optional[Callable[[], ActionErrorCode]] = None,
) -> ActionResult:
    """
    统一下发 + 回调暂存 + 超时落定辅助（P0-03A/B）：
      - 同步提交返回前暂存 `on_done`，若底层显式返回 `False` 则丢弃暂存回调并落定 `REJECTED`；
      - 同一 `action_id` 经由唯一 `ActionSettlement` 仅产生一份终态结果，消除超时与回调竞态双结果；
      - `wait=False` 不创建 `threading.Event`，仅表达已提交（`SUBMITTED / SUBMISSION`）。
    """
    if not wait:
        submitted = dispatch_fn(None)
        if submitted is False:
            err_code = reject_code_fn() if reject_code_fn is not None else ActionErrorCode.SUBMISSION_FAILED
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=err_code,
                message=reject_msg,
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res
        res, _ = settlement.settle(
            ActionStatus.SUBMITTED,
            completion_level=CompletionLevel.SUBMISSION,
            error_code=ActionErrorCode.NONE,
            message=submit_msg,
            execution_stopped=ExecutionStopped.UNKNOWN,
            details={**details, "dispatched": True},
        )
        return res

    done = threading.Event()
    cb_lock = threading.Lock()
    dispatch_finished = False
    dispatch_rejected = False
    pending_ok: Optional[bool] = None
    wait_details = {**details, "timeout_s": float(timeout_s), "dispatched": True}

    def _apply_cb(is_ok: bool) -> None:
        _, is_first = settlement.settle(
            ActionStatus.SUCCEEDED if is_ok else ActionStatus.FAILED,
            completion_level=CompletionLevel.DRIVER_REPORTED if is_ok else CompletionLevel.NONE,
            error_code=ActionErrorCode.NONE if is_ok else ActionErrorCode.EXECUTION_FAILED,
            message=success_msg if is_ok else fail_msg,
            execution_stopped=ExecutionStopped.UNKNOWN,
            details=wait_details,
        )
        if is_first:
            done.set()

    def _on_done(ok: bool) -> None:
        nonlocal pending_ok
        is_ok = bool(ok)
        with cb_lock:
            if dispatch_rejected:
                return
            if not dispatch_finished:
                if pending_ok is None:
                    pending_ok = is_ok
                return
        _apply_cb(is_ok)

    submitted = dispatch_fn(_on_done)
    with cb_lock:
        if submitted is False:
            dispatch_rejected = True
            err_code = reject_code_fn() if reject_code_fn is not None else ActionErrorCode.SUBMISSION_FAILED
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=err_code,
                message=reject_msg,
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res
        dispatch_finished = True
        buffered_ok = pending_ok
    if buffered_ok is not None:
        _apply_cb(buffered_ok)

    try:
        finished = bool(done.wait(timeout=float(timeout_s)))
    except BaseException:
        settlement.settle(
            ActionStatus.FAILED,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.INTERNAL_ERROR,
            message="等待动作完成回调期间发生异常",
            execution_stopped=ExecutionStopped.UNKNOWN,
            details=wait_details,
        )
        raise

    if not finished:
        res, _ = settlement.settle(
            ActionStatus.TIMED_OUT,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.TIMEOUT,
            message=timeout_msg,
            execution_stopped=ExecutionStopped.UNKNOWN,
            details=wait_details,
        )
        return res

    final_res = settlement.result
    assert final_res is not None
    return final_res


@AdapterRegistry.register_arm("alicia_m")
class AliciaMArmAdapter(ArmAdapter):
    """Alicia-M v1.2 真机机械臂适配器（支持 6 轴 MIT / S 曲线 / MoveL / Arch）。"""

    def __init__(self, port: str = "", version: str = "auto", *,
                 safety=None, scene_factory=None, dynamics_manager=None, **_kw: Any) -> None:
        self._safety_input = safety
        self._scene_factory = scene_factory
        self._dynamics_manager = dynamics_manager
        self._init_lock = threading.RLock()
        self._port = str(port).strip()
        self._version = str(version).strip()
        self._safety: Any = None
        self._ctrl: Any = None
        self._planner: Any = None

    def _ensure_ctrl(self) -> None:
        with self._init_lock:
            if self._ctrl is not None:
                return
            if self._safety_input is None and self._scene_factory is None and self._dynamics_manager is None:
                from robot_core.alicia_workspace import create_controller
                ctrl = create_controller()
            else:
                from robot_core.alicia_controller import RealRobotController
                from robot_core.safety_guard import SafetyGuard
                if not isinstance(self._safety_input, SafetyGuard) or not callable(self._scene_factory):
                    raise ValueError("Alicia-M requires both safety and scene_factory")
                ctrl = RealRobotController(self._safety_input, scene_factory=self._scene_factory,
                                           dynamics_manager=self._dynamics_manager)
            self._safety = ctrl.safety
            self._ctrl = ctrl

    def _ensure_planner(self) -> Any:
        self._ensure_ctrl()
        if self._planner is None:
            from robot_core.trajectory_planner import TrajectoryPlanner

            self._ctrl._ensure_fk()
            self._planner = TrajectoryPlanner(self._ctrl._fk_model, self._safety)
        return self._planner

    @property
    def controller(self) -> Any:
        self._ensure_ctrl()
        return self._ctrl

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        port = str(kwargs.get("port", self._port)).strip()
        if not port:
            return False, "Alicia-M 需要显式指定 port"
        try:
            self._ensure_ctrl()
        except (ImportError, ValueError, TypeError, OSError) as exc:
            return False, str(exc)
        ver = str(kwargs.get("version", self._version)).strip()
        timeout_s = float(kwargs.get("timeout_sec", 12.0))
        return self._ctrl.connect(port=port, version=ver, timeout_sec=timeout_s)

    def disconnect(self, park_first: bool = True) -> None:
        if self._ctrl is not None:
            self._ctrl.disconnect(park_first=park_first)

    @property
    def last_disconnect_info(self) -> Optional[Dict[str, Any]]:
        if self._ctrl is None:
            return None
        info = getattr(self._ctrl, "last_disconnect_info", None)
        return dict(info) if isinstance(info, dict) else None

    @property
    def is_connected(self) -> bool:
        return bool(self._ctrl is not None and self._ctrl.is_connected)

    def get_state(self) -> ArmState:
        if self._ctrl is None:
            return ArmState()
        tel = self._ctrl.get_telemetry()
        T = np.eye(4, dtype=np.float64)
        try:
            T[:3, :3] = np.asarray(tel.link6_xmat, dtype=np.float64).reshape(3, 3)
            T[:3, 3] = np.asarray(tel.link6_pos, dtype=np.float64).ravel()[:3]
        except Exception:
            pass
        return ArmState(
            connected=bool(tel.connected),
            enabled=bool(tel.enabled),
            control_mode=str(tel.control_mode),
            dof=6,
            joint_positions_rad=np.deg2rad(tel.angles_deg).tolist(),
            joint_positions_deg=list(tel.angles_deg),
            joint_velocities_rad_s=np.deg2rad(tel.velocities_deg_s).tolist(),
            joint_torques_nm=list(tel.torques_nm),
            temperatures_c=list(tel.temperatures_c[:6]),
            ee_pos_m=list(tel.tool_pos),
            ee_rpy_deg=list(tel.tool_rpy_deg),
            grasp_pos_m=list(tel.grasp_pos),
            T_base_ee=T.tolist(),
            busy=bool(tel.traj_busy),
            poll_hz=float(tel.poll_hz),
            timestamp=float(tel.timestamp),
            status_msg=str(tel.status_msg),
        )

    def set_enabled(self, enabled: bool) -> None:
        if self._ctrl is not None:
            self._ctrl.set_enabled(enabled)

    def estop(self) -> None:
        if self._ctrl is not None:
            self._ctrl.estop()

    def set_speed(self, speed: float) -> Tuple[float, str]:
        self._ensure_ctrl()
        safe_spd, band, _, _, _ = self._ctrl.set_speed(speed, auto_schedule=True)
        return safe_spd, band

    def move_joints_result(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> ActionResult:
        """结构化关节运动单一执行路径（区分超时、明确失败、未连接与非等待提交）。"""
        settlement = ActionSettlement("move_joints", source=ActionSource.REAL)
        joints_vals, err = _parse_required_finite_seq(joints_deg, "joints_deg", expected_len=6)
        if err is None:
            grip_val, err = _parse_optional_finite(gripper, "gripper")
        else:
            grip_val = None
        if err is None:
            speed_val, err = _parse_optional_finite(speed, "speed")
        else:
            speed_val = None
        if err is None:
            timeout_val, err = _parse_timeout_s(timeout_s, "timeout_s")
        else:
            timeout_val = None
        if err is not None:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.INVALID_ARGUMENT,
                message=err,
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"dispatched": False, "wait": bool(wait)},
            )
            return res
        assert joints_vals is not None and timeout_val is not None

        details: dict[str, Any] = {"dof": 6, "wait": bool(wait)}
        if speed_val is not None:
            details["speed"] = speed_val
        if grip_val is not None:
            details["gripper"] = grip_val

        if not self.is_connected:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_CONNECTED,
                message="Alicia-M 机械臂未连接，未下发关节目标",
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res

        can_accept = getattr(self._ctrl, "can_accept_command", None)
        if callable(can_accept) and not can_accept():
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.QUEUE_FULL,
                message="底层指令队列已满或已关闭，未下发关节目标",
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res

        if speed_val is not None:
            self._ctrl.set_speed(speed_val, auto_schedule=True)

        extra_kw: dict[str, Any] = {"action_id": settlement.action_id} if getattr(self._ctrl, "supports_action_id", False) else {}
        return _dispatch_with_callback(
            settlement,
            lambda cb: self._ctrl.send_joint_target(
                joints_deg=joints_vals,
                gripper=grip_val,
                speed=speed_val,
                wait_done=wait,
                on_done=cb,
                **extra_kw,
            ),
            wait=wait,
            timeout_s=timeout_val,
            details=details,
            submit_msg="关节目标已提交（非等待调用）",
            success_msg="底层驱动报告关节运动完成（未核验编码器闭环误差）",
            fail_msg="底层控制器回调报告关节运动失败",
            timeout_msg=f"等待关节运动完成回调超时 ({timeout_val:.3f}s)，物理执行是否停止未知",
            reject_msg="底层控制器显式拒绝关节运动指令",
            reject_code_fn=lambda: _reject_code_for_ctrl(self._ctrl),
        )

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        res = self.move_joints_result(joints_deg, gripper=gripper, speed=speed, wait=wait, timeout_s=timeout_s)
        return res.submitted if not wait else res.succeeded

    def move_cartesian_result(
        self,
        xyz_m: Sequence[float],
        mode: str = "MoveL",
        arch_clearance_m: float = 0.06,
        gripper_end: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 20.0,
    ) -> ActionResult:
        """结构化笛卡尔运动单一执行路径（规划拦截、超时、明确失败与非等待提交解耦）。"""
        settlement = ActionSettlement("move_cartesian", source=ActionSource.REAL)
        xyz_vals, err = _parse_required_finite_seq(xyz_m, "xyz_m", expected_len=3)
        if err is None:
            clear_val, err = _parse_required_finite(arch_clearance_m, "arch_clearance_m", non_negative=True)
        else:
            clear_val = None
        if err is None:
            grip_val, err = _parse_optional_finite(gripper_end, "gripper_end")
        else:
            grip_val = None
        if err is None:
            speed_val, err = _parse_optional_finite(speed, "speed")
        else:
            speed_val = None
        if err is None:
            timeout_val, err = _parse_timeout_s(timeout_s, "timeout_s")
        else:
            timeout_val = None
        if err is not None:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.INVALID_ARGUMENT,
                message=err,
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"mode": str(mode), "dispatched": False, "wait": bool(wait)},
            )
            return res
        assert xyz_vals is not None and clear_val is not None and timeout_val is not None

        details: dict[str, Any] = {"mode": str(mode), "wait": bool(wait)}
        if speed_val is not None:
            details["speed"] = speed_val
        if grip_val is not None:
            details["gripper_end"] = grip_val

        if not self.is_connected:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_CONNECTED,
                message="Alicia-M 机械臂未连接，未下发笛卡尔路径",
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res

        can_accept = getattr(self._ctrl, "can_accept_command", None)
        if callable(can_accept) and not can_accept():
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.QUEUE_FULL,
                message=f"底层指令队列已满或已关闭，未下发 {mode} 路径",
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res

        ws_gen_raw = getattr(self._ctrl, "workspace_gen", None)
        ws_gen: Optional[int] = (
            int(ws_gen_raw)
            if isinstance(ws_gen_raw, (int, np.integer)) and not isinstance(ws_gen_raw, bool)
            else None
        )
        if speed_val is not None:
            self._ctrl.set_speed(speed_val, auto_schedule=True)
        planner = self._ensure_planner()
        tel = self._ctrl.get_telemetry()
        plan = planner.plan_cartesian(
            q_start_rad=np.deg2rad(tel.angles_deg),
            target_xyz=np.asarray(xyz_vals, dtype=np.float64),
            mode=mode,
            arch_clearance_m=clear_val,
            safety_block_enabled=self._safety.block_unsafe,
        )
        if not plan.ok:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.SAFETY_REJECTED,
                message=str(plan.reason),
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res

        q_path_deg = [np.rad2deg(q).tolist() for q in plan.q_path_rad]
        extra_kw: dict[str, Any] = {"action_id": settlement.action_id} if getattr(self._ctrl, "supports_action_id", False) else {}
        if ws_gen is not None:
            try:
                sig = inspect.signature(self._ctrl.stream_joint_path)
                if "workspace_gen" in sig.parameters or any(
                    p.kind == inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values()
                ):
                    extra_kw["workspace_gen"] = ws_gen
            except (TypeError, ValueError):
                pass
        return _dispatch_with_callback(
            settlement,
            lambda cb: self._ctrl.stream_joint_path(
                q_path_deg=q_path_deg,
                gripper_end=grip_val,
                speed=speed_val,
                on_done=cb,
                **extra_kw,
            ),
            wait=wait,
            timeout_s=timeout_val,
            details=details,
            submit_msg=f"{mode} 已下发",
            success_msg="到位",
            fail_msg="路径中断或执行失败",
            timeout_msg=f"等待 {mode} 完成回调超时 ({timeout_val:.3f}s)，物理执行是否停止未知",
            reject_msg=f"底层控制器显式拒绝 {mode} 路径指令",
            reject_code_fn=lambda: _reject_code_for_ctrl(self._ctrl),
        )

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
        res = self.move_cartesian_result(
            xyz_m,
            mode=mode,
            arch_clearance_m=arch_clearance_m,
            gripper_end=gripper_end,
            speed=speed,
            wait=wait,
            timeout_s=timeout_s,
        )
        return (res.submitted if not wait else res.succeeded), res.message

    def safe_park(self) -> bool:
        if not self.is_connected:
            return False
        self._ctrl.stop_adaptive_grasp()
        return self.move_joints(self._safety.safe_park_joints_deg, gripper=None, speed=15.0, wait=True)


@AdapterRegistry.register_gripper("alicia_m_gripper")
class AliciaMGripperAdapter(GripperAdapter):
    """Alicia-M 集成 M7 夹爪适配器（共享 ArmAdapter 串口，零串口冲突 + 零 -Z 下坠）。"""

    shares_arm_controller: bool = True

    def __init__(self, arm_adapter: Optional[AliciaMArmAdapter] = None, **_kw: Any) -> None:
        self._arm: Optional[AliciaMArmAdapter] = arm_adapter

    def bind_arm(self, arm_adapter: AliciaMArmAdapter) -> None:
        self._arm = arm_adapter

    def bind_tactile_source(self, source_fn: Callable[[], TactileFeatures]) -> None:
        if self._arm is not None:
            self._arm.controller.attach_tactile_source(source_fn)

    def connect(self, **kwargs: Any) -> Tuple[bool, str]:
        if "arm_adapter" in kwargs and isinstance(kwargs["arm_adapter"], AliciaMArmAdapter):
            self._arm = kwargs["arm_adapter"]
        if self._arm is None or not self._arm.is_connected:
            return False, "Alicia-M 夹爪需绑定已连接的 AliciaMArmAdapter"
        return True, "Alicia-M M7 集成夹爪在线 (含 12u 迟滞门控 + 锁存防下坠)"

    def disconnect(self) -> None:
        if self._arm is not None and self._arm._ctrl is not None:
            self._arm._ctrl.stop_adaptive_grasp()

    def get_state(self) -> GripperState:
        if self._arm is None or self._arm._ctrl is None:
            return GripperState()
        tel = self._arm._ctrl.get_telemetry()
        fc: GripperForceStatus = self._arm._ctrl.get_gripper_force_status()
        temp7 = float(tel.temperatures_c[6]) if len(tel.temperatures_c) > 6 else 0.0
        return GripperState(
            connected=bool(tel.connected),
            position=float(tel.gripper),
            opening_mm=round(float(tel.gripper) * 0.1, 1),
            torque_nm=0.0,
            temperature_c=temp7,
            force_ctrl_state=fc.state,
            force_mn=fc.force_mn,
            target_force_mn=fc.target_force_mn,
            kp_cmd=fc.kp7_cmd,
            slip_events=fc.slip_events,
            force_ctrl_msg=fc.message,
            timestamp=float(tel.timestamp),
        )

    def set_speed(self, gripper_speed: float) -> float:
        if self._arm is None:
            return float(np.clip(gripper_speed, 5.0, 300.0))
        return float(self._arm.controller.set_gripper_speed(gripper_speed))

    def set_position_result(
        self,
        pos_0_1000: float,
        speed: Optional[float] = None,
        wait: bool = False,
    ) -> ActionResult:
        """
        结构化夹爪位置设置单一执行路径（P0-03A）：
          - 未连接/参数非法：返回 `REJECTED`（零下发，`dispatched=False`，`execution_stopped=UNKNOWN`）；
          - `wait=False`：仅表示提交调用未显式拒绝，返回 `SUBMITTED` + `CompletionLevel.SUBMISSION`；
          - `wait=True`：提交返回前暂存回调，显式拒绝时绝不报成功；8.0s 内收到首次成功回调返回
            `SUCCEEDED` + `DRIVER_REPORTED`，失败回调返回 `FAILED` + `EXECUTION_FAILED`，
            超时返回 `TIMED_OUT` + `TIMEOUT` + `execution_stopped=UNKNOWN`；
          - 控制器/等待异常按 P0-01 契约向上传播，不伪造成功。
        """
        settlement = ActionSettlement("set_gripper_position", source=ActionSource.REAL)
        pos_val, err = _parse_required_finite(pos_0_1000, "pos_0_1000")
        if err is None:
            speed_val, err = _parse_optional_finite(speed, "speed")
        else:
            speed_val = None
        if err is not None:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.INVALID_ARGUMENT,
                message=err,
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={"dispatched": False, "wait": bool(wait)},
            )
            return res
        assert pos_val is not None

        details: dict[str, Any] = {"target_pos": pos_val, "wait": bool(wait)}
        if speed_val is not None:
            details["speed"] = speed_val

        if self._arm is None or not self._arm.is_connected:
            res, _ = settlement.settle(
                ActionStatus.REJECTED,
                completion_level=CompletionLevel.NONE,
                error_code=ActionErrorCode.NOT_CONNECTED,
                message="Alicia-M 机械臂未连接，未下发夹爪指令",
                execution_stopped=ExecutionStopped.UNKNOWN,
                details={**details, "dispatched": False},
            )
            return res

        ctrl = self._arm.controller
        if not getattr(ctrl, "stops_force_in_gripper_target", False):
            can_accept = getattr(ctrl, "can_accept_command", None)
            if callable(can_accept) and not can_accept():
                res, _ = settlement.settle(
                    ActionStatus.REJECTED,
                    completion_level=CompletionLevel.NONE,
                    error_code=ActionErrorCode.QUEUE_FULL,
                    message="底层指令队列已满或已关闭，未停止力控且未下发夹爪指令",
                    execution_stopped=ExecutionStopped.UNKNOWN,
                    details={**details, "dispatched": False},
                )
                return res
            ctrl.stop_adaptive_grasp()
        extra_kw: dict[str, Any] = {"action_id": settlement.action_id} if getattr(ctrl, "supports_action_id", False) else {}
        return _dispatch_with_callback(
            settlement,
            lambda cb: ctrl.send_joint_target(
                joints_deg=None,
                gripper=pos_val,
                speed=speed_val,
                wait_done=wait,
                on_done=cb,
                **extra_kw,
            ),
            wait=wait,
            timeout_s=8.0,
            details=details,
            submit_msg="夹爪指令已提交（非等待调用，未确认入队、执行或到位）",
            success_msg="底层驱动报告夹爪命令完成（未核验编码器/传感器物理到位）",
            fail_msg="底层控制器回调报告夹爪命令失败",
            timeout_msg="等待夹爪完成回调超时 (8.0s)，物理执行是否停止未知",
            reject_msg="底层控制器显式拒绝夹爪指令",
            reject_code_fn=lambda: _reject_code_for_ctrl(ctrl),
        )

    def set_position(self, pos_0_1000: float, speed: Optional[float] = None, wait: bool = False) -> bool:
        """
        开环设置夹爪目标位置 [0=全闭, 1000=全开]（兼容 bool 返回，委托单一执行路径 `set_position_result`）。

        返回语义边界：
          - `wait=False`：True 仅表示提交调用未显式拒绝，无法确认入队、执行或物理到位；
          - `wait=True`：仅表示底层控制器在超时前通过 `on_done(True)` 报告完成
            （当前 `RealRobotController` 为发帧+固定延时，未做编码器/传感器到位确认）。
        """
        res = self.set_position_result(pos_0_1000, speed=speed, wait=wait)
        return res.submitted if not wait else res.succeeded

    def start_adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        if self._arm is None or not self._arm.is_connected:
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="机械臂未连接")
        ctrl = self._arm.controller
        done = threading.Event()
        holder: List[Optional[GripperForceStatus]] = [None]
        cb_lock = threading.Lock()
        expired = False

        def _on_done(st: GripperForceStatus) -> None:
            with cb_lock:
                if expired or holder[0] is not None:
                    return
                holder[0] = st
            done.set()

        submitted = ctrl.start_adaptive_grasp(on_done=_on_done)
        if submitted is False:
            with cb_lock:
                expired = True
            base = self.get_state()
            base.force_ctrl_state = "SAFETY_STOP"
            base.force_ctrl_msg = "自适应抓取指令被底层队列拒绝"
            return base

        finished = bool(done.wait(timeout=timeout_s))
        with cb_lock:
            expired = True
            cb_st = holder[0]

        base = self.get_state()
        if not finished or cb_st is None:
            base.force_ctrl_state = "SAFETY_STOP"
            base.force_ctrl_msg = f"自适应抓取等待超时 ({timeout_s:.1f}s)，未收到本次抓取终态"
            return base
        base.force_ctrl_state = cb_st.state
        base.force_mn = cb_st.force_mn
        base.target_force_mn = cb_st.target_force_mn
        base.kp_cmd = cb_st.kp7_cmd
        base.slip_events = cb_st.slip_events
        base.force_ctrl_msg = cb_st.message
        return base

    def release(self, g_open: float = 950.0, wait: bool = True, timeout_s: float = 4.0) -> GripperState:
        if self._arm is None or not self._arm.is_connected:
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="机械臂未连接")
        ctrl = self._arm.controller
        done = threading.Event()
        holder: List[Optional[bool]] = [None]
        cb_lock = threading.Lock()
        expired = False

        def _on_done(ok: bool) -> None:
            with cb_lock:
                if expired or holder[0] is not None:
                    return
                holder[0] = bool(ok)
            done.set()

        supports_on_done = False
        try:
            sig = inspect.signature(ctrl.release_adaptive_grasp)
            supports_on_done = "on_done" in sig.parameters or any(
                p.kind == inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values()
            )
        except (TypeError, ValueError):
            supports_on_done = False

        if supports_on_done:
            submitted = ctrl.release_adaptive_grasp(g_open=g_open, on_done=_on_done if wait else None)
        else:
            submitted = ctrl.release_adaptive_grasp(g_open=g_open)

        if submitted is False:
            with cb_lock:
                expired = True
            base = self.get_state()
            base.force_ctrl_state = "SAFETY_STOP"
            base.force_ctrl_msg = "松爪释放指令被底层队列拒绝"
            return base

        if wait:
            if supports_on_done:
                finished = bool(done.wait(timeout=timeout_s))
                with cb_lock:
                    expired = True
                    rel_ok = holder[0]
                base = self.get_state()
                if not finished:
                    base.force_ctrl_state = "SAFETY_STOP"
                    base.force_ctrl_msg = f"松爪释放等待超时 ({timeout_s:.1f}s)，未确认本次释放完成"
                elif rel_ok is not True:
                    base.force_ctrl_state = "SAFETY_STOP"
                    base.force_ctrl_msg = "松爪释放执行失败或被取消"
                return base
            base = self.get_state()
            base.force_ctrl_state = "SAFETY_STOP"
            base.force_ctrl_msg = "底层控制器不支持 release 完成回调，无法确认本次释放完成"
            return base
        return self.get_state()

    def stop_force_control(self) -> None:
        if self._arm is not None and self._arm._ctrl is not None:
            self._arm._ctrl.stop_adaptive_grasp()
