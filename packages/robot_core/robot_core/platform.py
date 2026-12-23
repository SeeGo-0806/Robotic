"""
robot_core.platform — 跨机器 / 跨接口 / 跨系统统一机器人整机总控入口 (`RobotPlatform`)

独立安装后可用内置档案验证 Mock：
```python
from robot_core import RobotPlatform

with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
    ok, report = bot.connect(connect_cameras=True)
    if not ok:
        raise RuntimeError(report)
    state = bot.get_state_dict(include_images=True)
```
真实设备需要外部档案、对应的驱动及运行环境。
"""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Union

import yaml

# 导入内置适配器完成自动注册（轻量，不提前打开硬件或导入重 SDK）
import robot_core.adapters  # noqa: F401
from robot_core.action_result import (
    ActionErrorCode,
    ActionResult,
    ActionSource,
    ActionStatus,
    CompletionLevel,
    ExecutionStopped,
)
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
from robot_core.requirements import (
    CameraRequirement,
    DeviceCheckResult,
    DeviceStatus,
    FailureReason,
    PlatformReadinessResult,
    TactileRequirement,
    TaskDeviceRequirements,
    camera_device_key,
    validate_camera_frame,
    validate_tactile_frame,
    wait_for_valid_frame,
)
from robot_core.shutdown_policy import (
    ExitMotionDecision,
    ExitReason,
    HoldingStatus,
    ResourceCleanupRecord,
    ShutdownReport,
    TeardownStatus,
    _is_timestamp_fresh,
    assess_holding_status,
    evaluate_exit_policy,
)
from robot_core.types import (
    ArmState,
    CameraFrame,
    GripperState,
    RobotSnapshot,
    TactileFrame,
)


_PACKAGE = Path(__file__).resolve().parent
# A normal wheel owns its resources. Do not search site-packages/configs.
PROFILES_DIR = _PACKAGE / "profiles"
if not PROFILES_DIR.is_dir() and (_PACKAGE.parent / "pyproject.toml").is_file():
    PROFILES_DIR = _PACKAGE.parent / "configs" / "profiles"


def _profile_path(profile: Union[str, Path]) -> Path:
    path = Path(profile).expanduser()
    # A local file must not silently replace the named Mock profile.
    if str(profile) == path.name:
        default = PROFILES_DIR / path.name
        if default.is_file() or path.name == "mock_robot_dev.yaml":
            path = default
    if not path.is_file():
        raise FileNotFoundError(
            f"找不到机器人整机档案 {profile!s}（检查 {path.absolute()}，默认目录 {PROFILES_DIR}）。"
            "独立安装仅内置 mock_robot_dev.yaml，外部档案请传入明确的文件路径。"
        )
    return path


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
        *,
        park_on_exit: bool = False,
        borrowed_devices: Optional[Sequence[str]] = None,
    ) -> None:
        self.robot_id = str(robot_id)
        self.arm: Optional[ArmAdapter] = arm
        self.gripper: Optional[GripperAdapter] = gripper
        self.cameras: Dict[str, CameraAdapter] = dict(cameras or {})
        self.tactile: Optional[TactileAdapter] = tactile
        self.profile_cfg: Dict[str, Any] = dict(profile_cfg or {})
        self.last_connect_result: Optional[PlatformReadinessResult] = None
        self.last_readiness_result: Optional[PlatformReadinessResult] = None
        self.last_action_result: Optional[ActionResult] = None
        self.last_shutdown_result: Optional[ShutdownReport] = None
        self.last_estop_errors: List[str] = []
        self._rolled_back = False
        self._teardown_lock = threading.Lock()
        self._estop_latched = False
        self._exit_motion_inhibited = False
        self._park_on_exit = bool(park_on_exit)
        self._borrowed_devices = {str(k) for k in (borrowed_devices or ())}
        self._teardown_state: str = "idle"  # idle | in_progress | completed | incomplete
        self._teardown_owner_tid: Optional[int] = None
        self._teardown_done_evt: Optional[threading.Event] = None
        self._cleaned_resources: set[str] = set()
        self._session_gen: int = 0
        self._action_seq: int = 0
        self._in_flight_actions: Dict[int, str] = {}
        self._unresolved_by_resource: Dict[str, str] = {}
        self._shutting_down: bool = False
        self._pending_exit_reason: Optional[ExitReason] = None

    def request_park_on_exit(self, enabled: bool = True) -> None:
        """显式声明正常退出时是否请求停泊（默认 False：未请求时零停泊）。"""
        self._park_on_exit = bool(enabled)

    def inhibit_exit_motion(self, reason: str = "") -> None:
        """锁存禁止退出运动标志（急停、异常或人工干预后禁止任何自动停泊/松爪）。"""
        self._exit_motion_inhibited = True

    def mark_borrowed(self, *device_keys: str) -> None:
        """标记由外部借用的设备（例如 'arm'/'gripper'/'tactile'/'camera:wrist'），退出时不误关。"""
        for k in device_keys:
            self._borrowed_devices.add(str(k))

    def __enter__(self) -> "RobotPlatform":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        # A failed task connection already unwound its newly acquired resources.
        connected = self.last_connect_result
        if connected is not None and not connected.ok and self._rolled_back:
            return
        if exc_type is KeyboardInterrupt:
            reason = ExitReason.KEYBOARD_INTERRUPT
        elif exc_type is not None:
            reason = ExitReason.EXCEPTION
        elif self._estop_latched:
            reason = ExitReason.ESTOP
        else:
            reason = ExitReason.NORMAL
        self.shutdown(
            exit_reason=reason,
            park_first=(exc_type is None and self._park_on_exit),
            original_exception=exc_val,
        )

    @classmethod
    def from_profile(cls, profile: Union[str, Path, Dict[str, Any]]) -> "RobotPlatform":
        """
        从字典、显式路径或档案名装配平台。简写名优先查默认目录，独立安装只提供 Mock。
        """
        if isinstance(profile, dict):
            cfg = dict(profile)
        else:
            p = _profile_path(profile)
            cfg = yaml.safe_load(p.read_text(encoding="utf-8"))
            if not isinstance(cfg, dict):
                raise ValueError(f"机器人整机档案必须是 YAML 映射: {p}")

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

    def _task_devices(self, req: TaskDeviceRequirements):
        """Yield requested devices in dependency order. Only sensors have frame rules."""
        if req.wants_arm:
            yield "arm", self.arm, req.require_arm, None
        if req.tactile is not None:
            yield "tactile", self.tactile, req.tactile.required, req.tactile
        if req.wants_gripper:
            yield "gripper", self.gripper, req.require_gripper, None
        for camera in req.cameras:
            yield camera.device_key, self.cameras.get(camera.name), camera.required, camera

    @staticmethod
    def _online(key, device):
        if key == "gripper":
            return bool(getattr(device, "is_connected", True) and device.get_state().connected)
        return bool(device.is_connected)

    @staticmethod
    def _problem(key, required, reason, message):
        return DeviceCheckResult(
            device=key, required=required,
            status=DeviceStatus.FAILED if required else DeviceStatus.DEGRADED,
            reason=reason, message=str(message),
        )

    def _inspect_device(self, key, device, required, rule, *, wait, poll, clock, sleep_fn,
                        verify=True, message=""):
        """Use the same checks on first connection and before a later action."""
        if device is None:
            return self._problem(key, required, FailureReason.NOT_CONFIGURED, f"未配置 {key}")
        try:
            if not self._online(key, device):
                return self._problem(key, required, FailureReason.OFFLINE, f"{key} 离线")
            if rule is None or not verify:
                return DeviceCheckResult(key, required, DeviceStatus.READY,
                                         connected=True, message=message or f"{key} 在线")
            validate = validate_camera_frame if isinstance(rule, CameraRequirement) else validate_tactile_frame
            last = None
            if wait:
                valid, reason, age, msg, last = wait_for_valid_frame(
                    device.get_frame, lambda frame, now: validate(frame, rule, now=now),
                    timeout_s=rule.first_frame_timeout_s, poll_interval_s=poll,
                    clock=clock, sleep_fn=sleep_fn,
                )
            else:
                valid, reason, age, msg = validate(device.get_frame(), rule, now=clock())
        except Exception as exc:
            return self._problem(key, required, FailureReason.UNAVAILABLE, exc)
        status = DeviceStatus.READY if valid else (DeviceStatus.FAILED if required else DeviceStatus.DEGRADED)
        return DeviceCheckResult(
            key, required, status, reason, connected=True, frame_valid=valid,
            frame_age_s=age, message=msg, details={"last_reason": last.value} if last else {},
        )

    @staticmethod
    def _release_device(key, device):
        if key == "arm":
            device.disconnect(park_first=False)
        elif key == "gripper":
            try:
                device.stop_force_control()
            finally:
                device.disconnect()
        else:
            device.disconnect()

    def connect_with_requirements(
        self,
        requirements: TaskDeviceRequirements,
        *,
        arm_overrides: Optional[Dict[str, Any]] = None,
        tactile_overrides: Optional[Dict[str, Any]] = None,
        camera_overrides: Optional[Dict[str, Dict[str, Any]]] = None,
        verify_first_frame: bool = True,
        clock: Callable[[], float] = time.perf_counter,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> PlatformReadinessResult:
        """Preflight mandatory configuration, then acquire only requested resources."""
        req = requirements
        specs = list(self._task_devices(req))
        results = {}
        for key, device, required, _ in specs:
            if device is None:
                results[key] = self._problem(key, required, FailureReason.NOT_CONFIGURED, f"未配置 {key}")
        blocked = any(item.status == DeviceStatus.FAILED for item in results.values())
        self.last_readiness_result = None
        self._estop_latched = False
        self._exit_motion_inhibited = False
        self._pending_exit_reason = None
        with self._teardown_lock:
            self._session_gen += 1
            self._shutting_down = False
            self._in_flight_actions.clear()
            self._unresolved_by_resource.clear()
            self._teardown_state = "idle"
            self._teardown_owner_tid = None
            self._teardown_done_evt = None
            self._cleaned_resources.clear()
        acquired = []
        released = []
        cleanup_errors = {}

        def release(key, device):
            try:
                self._release_device(key, device)
            except Exception as exc:
                cleanup_errors[key] = str(exc)
            else:
                released.append(key)

        for key, device, required, rule in specs:
            if device is None:
                continue
            if blocked:
                results[key] = DeviceCheckResult(key, required, DeviceStatus.SKIPPED,
                                                  message="前置必需设备失败，跳过连接")
                continue
            if key == "arm":
                kwargs = arm_overrides or {}
            elif key == "tactile":
                kwargs = tactile_overrides or {}
            elif key == "gripper":
                kwargs = {"arm_adapter": self.arm} if self.arm is not None else {}
            else:
                kwargs = (camera_overrides or {}).get(rule.name, {})
            # Never disconnect a device already in use before this call.
            try:
                existing = self._online(key, device)
            except Exception as exc:
                results[key] = self._problem(key, required, FailureReason.UNAVAILABLE, exc)
                blocked = required
                continue
            try:
                ok, message = (True, f"{key} 已在线") if existing else device.connect(**kwargs)
            except Exception as exc:
                ok, message = False, str(exc)
            if not ok:
                result = self._problem(key, required, FailureReason.CONNECT_FAILED, message)
                # Even a failed connect may have started a camera or tactile worker.
                release(key, device)
            else:
                if not existing:
                    acquired.append((key, device))
                result = self._inspect_device(
                    key, device, required, rule, wait=True, verify=verify_first_frame,
                    poll=req.poll_interval_s, clock=clock, sleep_fn=sleep_fn, message=message,
                )
                if key == "gripper" and result.status == DeviceStatus.READY and req.tactile is not None:
                    if self.tactile is not None and hasattr(device, "bind_tactile_source"):
                        try:
                            device.bind_tactile_source(self.get_tactile_features)
                        except Exception as exc:
                            result = self._problem(key, required, FailureReason.UNAVAILABLE, exc)
            results[key] = result
            blocked = result.status == DeviceStatus.FAILED

        if blocked and req.release_on_failure:
            for key, device in reversed(acquired):
                release(key, device)
        self._rolled_back = blocked and req.release_on_failure and not cleanup_errors
        self.last_connect_result = PlatformReadinessResult(
            ok=not blocked, devices=results, released_devices=tuple(released),
            released_on_failure=self._rolled_back and bool(released),
            cleanup_errors=cleanup_errors,
        )
        return self.last_connect_result

    def check_readiness(
        self,
        requirements: TaskDeviceRequirements,
        *,
        wait_first_frame: bool = False,
        clock: Callable[[], float] = time.perf_counter,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> PlatformReadinessResult:
        """Read status only. Never connect, disconnect, park or send commands."""
        results = {
            key: self._inspect_device(key, device, required, rule, wait=wait_first_frame,
                                      poll=requirements.poll_interval_s, clock=clock, sleep_fn=sleep_fn)
            for key, device, required, rule in self._task_devices(requirements)
        }
        self.last_readiness_result = PlatformReadinessResult(
            ok=all(r.status != DeviceStatus.FAILED for r in results.values()), devices=results,
        )
        return self.last_readiness_result

    def connect(
        self,
        *,
        connect_cameras: bool = False,
        connect_tactile: bool = True,
        arm_overrides: Optional[Dict[str, Any]] = None,
        tactile_overrides: Optional[Dict[str, Any]] = None,
        camera_overrides: Optional[Dict[str, Dict[str, Any]]] = None,
        requirements: Optional[TaskDeviceRequirements] = None,
    ) -> Tuple[bool, Dict[str, str]]:
        """
        按安全顺序连接各子系统：机械臂 -> 压触皮肤 -> 夹爪（自动注入 50 Hz 压触源）-> 可选相机。
        保留旧二元返回 `(all_required_ok, status_report_dict)`，同时将结构化结果写入 `self.last_connect_result`。
        传入 `requirements` 时按任务必需/可选声明执行首帧校验与失败资源释放。
        """
        if requirements is not None:
            res = self.connect_with_requirements(
                requirements,
                arm_overrides=arm_overrides,
                tactile_overrides=tactile_overrides,
                camera_overrides=camera_overrides,
            )
            return res.ok, res.to_message_report()

        legacy_req = TaskDeviceRequirements(
            require_arm=self.arm is not None,
            require_gripper=self.gripper is not None,
            tactile=(
                TactileRequirement(required=False, first_frame_timeout_s=0.0)
                if (connect_tactile and self.tactile is not None)
                else None
            ),
            cameras=(
                tuple(
                    CameraRequirement(
                        name=cname,
                        required=False,
                        require_rgb=False,
                        require_depth=False,
                        first_frame_timeout_s=0.0,
                    )
                    for cname in self.cameras.keys()
                )
                if connect_cameras
                else ()
            ),
            release_on_failure=True,
        )
        res = self.connect_with_requirements(
            legacy_req,
            arm_overrides=arm_overrides,
            tactile_overrides=tactile_overrides,
            camera_overrides=camera_overrides,
            verify_first_frame=False,
        )
        return res.ok, res.to_message_report()

    def evaluate_exit_decision(
        self,
        *,
        exit_reason: ExitReason = ExitReason.DISCONNECT_REQUEST,
        park_requested: bool = False,
        explicit_empty_confirmed: bool = False,
        readiness_ok: Optional[bool] = None,
        max_feedback_age_s: float = 2.0,
    ) -> ExitMotionDecision:
        """
        基于当前实时设备状态（而非过期缓存）统一判定退出阶段是否允许停泊。
        绝不自动松爪，绝不凭夹爪开度推断空手。
        """
        arm_connected = False
        arm_enabled: Optional[bool] = None
        arm_busy: Optional[bool] = None
        arm_fresh = True
        now_s = time.perf_counter()

        if self.arm is not None:
            try:
                arm_connected = bool(self.arm.is_connected)
                ast = self.arm.get_state()
                if ast is not None:
                    arm_connected = arm_connected and bool(getattr(ast, "connected", True))
                    arm_enabled = bool(getattr(ast, "enabled", False))
                    arm_busy = bool(getattr(ast, "busy", False))
                    arm_ts = getattr(ast, "timestamp", 0.0)
                    arm_fresh = _is_timestamp_fresh(arm_ts, now_s=now_s, max_age_s=max_feedback_age_s)
                else:
                    arm_fresh = False
            except Exception:
                arm_connected = False
                arm_fresh = False

        grip_state = None
        if self.gripper is not None:
            try:
                grip_state = self.gripper.get_state()
            except Exception:
                grip_state = None

        tac_frame = None
        if self.tactile is not None:
            try:
                tac_frame = self.tactile.get_frame()
            except Exception:
                tac_frame = None

        holding_status, grip_fresh = assess_holding_status(
            grip_state,
            tac_frame,
            has_gripper=self.gripper is not None,
            has_tactile=self.tactile is not None,
            now_s=now_s,
            max_age_s=max_feedback_age_s,
            explicit_empty_confirmed=explicit_empty_confirmed,
        )

        if readiness_ok is None:
            eff_readiness_ok = (
                (self.last_connect_result is None or self.last_connect_result.ok)
                and (self.last_readiness_result is None or self.last_readiness_result.ok)
            )
        else:
            eff_readiness_ok = bool(readiness_ok)

        has_pending = self._has_pending_or_unresolved_actions()
        return evaluate_exit_policy(
            exit_reason=exit_reason,
            park_requested=bool(park_requested),
            arm_connected=arm_connected,
            arm_enabled=arm_enabled,
            arm_busy=True if has_pending else arm_busy,
            inhibit_motion=bool(self._estop_latched or self._exit_motion_inhibited or has_pending),
            holding_status=holding_status,
            feedback_fresh=bool(arm_fresh and grip_fresh),
            readiness_ok=eff_readiness_ok,
        )

    def shutdown(
        self,
        *,
        exit_reason: ExitReason = ExitReason.DISCONNECT_REQUEST,
        park_first: bool = False,
        explicit_empty_confirmed: bool = False,
        original_exception: Optional[BaseException] = None,
        readiness_ok: Optional[bool] = None,
    ) -> ShutdownReport:
        """
        统一平台退出与资源清理入口（C1/C2 强化）：
          - 按会话区分 idle / in_progress / completed / incomplete，绝不持锁执行外部设备回调；
          - 同线程回调重入立即返回（零自等待死锁），并发线程等待首轮清理结束并复用结果（零重复释放）；
          - 先禁止新业务请求，并在实际下发 arm.disconnect(park_first=...) 前最后一次复查急停与禁止状态；
          - 清理未完成时允许后续仅对未完成资源收尾，不用成功缓存掩盖错误。
        """
        t_start = time.monotonic()
        cur_tid = threading.get_ident()
        wait_evt: Optional[threading.Event] = None

        with self._teardown_lock:
            if self._teardown_state == "in_progress":
                if self._teardown_owner_tid == cur_tid:
                    # 回调重入：不阻塞等待同一线程，不重复执行释放
                    if self.last_shutdown_result is not None:
                        return self.last_shutdown_result
                    return ShutdownReport(
                        exit_reason=exit_reason,
                        status=TeardownStatus.PARTIAL,
                        park_requested=bool(park_first),
                        park_allowed=False,
                        park_executed=False,
                        park_confirmed=False,
                        holding_status=HoldingStatus.UNKNOWN,
                        manual_intervention_required=False,
                        physical_stop_confirmed=False,
                        motion_decision_reasons=("reentrant_shutdown_in_progress",),
                        started_at=t_start,
                        finished_at=time.monotonic(),
                        duration_s=0.0,
                        message="检测到同线程清理回调重入，已跳过重复执行",
                    )
                wait_evt = self._teardown_done_evt
            elif self._teardown_state == "completed":
                if self.last_shutdown_result is not None:
                    return self.last_shutdown_result
                return ShutdownReport(
                    exit_reason=exit_reason,
                    status=TeardownStatus.COMPLETED,
                    park_requested=bool(park_first),
                    park_allowed=False,
                    park_executed=False,
                    park_confirmed=False,
                    holding_status=HoldingStatus.UNKNOWN,
                    manual_intervention_required=False,
                    physical_stop_confirmed=False,
                    motion_decision_reasons=("already_disconnected",),
                    started_at=t_start,
                    finished_at=time.monotonic(),
                    duration_s=0.0,
                    message="本会话已完成资源清理（跳过重复断开）",
                )
            else:
                self._teardown_state = "in_progress"
                self._teardown_owner_tid = cur_tid
                self._teardown_done_evt = threading.Event()
                self._shutting_down = True

        if wait_evt is not None:
            wait_evt.wait(timeout=15.0)
            with self._teardown_lock:
                if self.last_shutdown_result is not None:
                    return self.last_shutdown_result
            return ShutdownReport(
                exit_reason=exit_reason,
                status=TeardownStatus.PARTIAL,
                park_requested=bool(park_first),
                park_allowed=False,
                park_executed=False,
                park_confirmed=False,
                holding_status=HoldingStatus.UNKNOWN,
                manual_intervention_required=True,
                physical_stop_confirmed=False,
                motion_decision_reasons=("concurrent_shutdown_wait_no_report",),
                started_at=t_start,
                finished_at=time.monotonic(),
                duration_s=max(0.0, time.monotonic() - t_start),
                message="等待并发退出完成但未获得清理报告",
            )

        try:
            decision = self.evaluate_exit_decision(
                exit_reason=exit_reason,
                park_requested=bool(park_first),
                explicit_empty_confirmed=explicit_empty_confirmed,
                readiness_ok=readiness_ok,
            )
            effective_park = bool(park_first and decision.allow_park)
            decision_reasons = list(decision.reasons)
            manual_needed = bool(decision.manual_intervention_required)
            eff_exit_reason = exit_reason

            records: List[ResourceCleanupRecord] = []
            errors: List[str] = []
            incomplete: List[str] = []
            park_executed = False
            park_confirmed = False
            newly_cleaned: List[str] = []

            # 1) 夹爪力控停止与断开（独立容错，不因 stop_force_control 抛错跳过后续断开）
            if self.gripper is not None:
                if "gripper" in self._borrowed_devices:
                    records.append(
                        ResourceCleanupRecord(
                            resource="gripper",
                            attempted=False,
                            completed=True,
                            skipped_reason="borrowed_device",
                        )
                    )
                else:
                    if "gripper.stop_force_control" not in self._cleaned_resources:
                        t0 = time.monotonic()
                        try:
                            self.gripper.stop_force_control()
                            newly_cleaned.append("gripper.stop_force_control")
                            records.append(
                                ResourceCleanupRecord(
                                    resource="gripper.stop_force_control",
                                    attempted=True,
                                    completed=True,
                                    duration_s=max(0.0, time.monotonic() - t0),
                                )
                            )
                        except Exception as exc:
                            errors.append(f"gripper.stop_force_control: {type(exc).__name__}: {exc}")
                            records.append(
                                ResourceCleanupRecord(
                                    resource="gripper.stop_force_control",
                                    attempted=True,
                                    completed=False,
                                    error=str(exc),
                                    error_type=type(exc).__name__,
                                    duration_s=max(0.0, time.monotonic() - t0),
                                )
                            )

                    if getattr(self.gripper, "shares_arm_controller", False):
                        records.append(
                            ResourceCleanupRecord(
                                resource="gripper.disconnect",
                                attempted=False,
                                completed=True,
                                skipped_reason="shared_arm_controller",
                            )
                        )
                    elif "gripper.disconnect" not in self._cleaned_resources:
                        t0 = time.monotonic()
                        try:
                            self.gripper.disconnect()
                            newly_cleaned.append("gripper.disconnect")
                            records.append(
                                ResourceCleanupRecord(
                                    resource="gripper.disconnect",
                                    attempted=True,
                                    completed=True,
                                    duration_s=max(0.0, time.monotonic() - t0),
                                )
                            )
                        except Exception as exc:
                            errors.append(f"gripper.disconnect: {type(exc).__name__}: {exc}")
                            records.append(
                                ResourceCleanupRecord(
                                    resource="gripper.disconnect",
                                    attempted=True,
                                    completed=False,
                                    error=str(exc),
                                    error_type=type(exc).__name__,
                                    duration_s=max(0.0, time.monotonic() - t0),
                                )
                            )

            # 2) 各相机独立断开
            for cname, cam in self.cameras.items():
                ckey = camera_device_key(cname)
                if ckey in self._borrowed_devices or cname in self._borrowed_devices:
                    records.append(
                        ResourceCleanupRecord(
                            resource=ckey,
                            attempted=False,
                            completed=True,
                            skipped_reason="borrowed_device",
                        )
                    )
                    continue
                if ckey in self._cleaned_resources:
                    continue
                t0 = time.monotonic()
                try:
                    cam.disconnect()
                    newly_cleaned.append(ckey)
                    records.append(
                        ResourceCleanupRecord(
                            resource=ckey,
                            attempted=True,
                            completed=True,
                            duration_s=max(0.0, time.monotonic() - t0),
                        )
                    )
                except Exception as exc:
                    errors.append(f"{ckey}: {type(exc).__name__}: {exc}")
                    records.append(
                        ResourceCleanupRecord(
                            resource=ckey,
                            attempted=True,
                            completed=False,
                            error=str(exc),
                            error_type=type(exc).__name__,
                            duration_s=max(0.0, time.monotonic() - t0),
                        )
                    )

            # 3) 压触传感器独立断开
            if self.tactile is not None:
                if "tactile" in self._borrowed_devices:
                    records.append(
                        ResourceCleanupRecord(
                            resource="tactile",
                            attempted=False,
                            completed=True,
                            skipped_reason="borrowed_device",
                        )
                    )
                elif "tactile" not in self._cleaned_resources:
                    t0 = time.monotonic()
                    try:
                        self.tactile.disconnect()
                        newly_cleaned.append("tactile")
                        records.append(
                            ResourceCleanupRecord(
                                resource="tactile",
                                attempted=True,
                                completed=True,
                                duration_s=max(0.0, time.monotonic() - t0),
                            )
                        )
                    except Exception as exc:
                        errors.append(f"tactile: {type(exc).__name__}: {exc}")
                        records.append(
                            ResourceCleanupRecord(
                                resource="tactile",
                                attempted=True,
                                completed=False,
                                error=str(exc),
                                error_type=type(exc).__name__,
                                duration_s=max(0.0, time.monotonic() - t0),
                            )
                        )

            # 4) 机械臂断开前最后一次复查：若清理回调期间触发急停/禁止/在途或未决动作，立即撤销停泊许可
            if effective_park and (
                self._estop_latched or self._exit_motion_inhibited or self._has_pending_or_unresolved_actions()
            ):
                effective_park = False
                manual_needed = True
                decision_reasons.append("inhibited_during_cleanup")
                if self._estop_latched and eff_exit_reason in (
                    ExitReason.NORMAL,
                    ExitReason.USER_QUIT,
                    ExitReason.DISCONNECT_REQUEST,
                ):
                    eff_exit_reason = ExitReason.ESTOP

            if self.arm is not None:
                if "arm" in self._borrowed_devices:
                    records.append(
                        ResourceCleanupRecord(
                            resource="arm",
                            attempted=False,
                            completed=True,
                            skipped_reason="borrowed_device",
                        )
                    )
                elif "arm" not in self._cleaned_resources:
                    t0 = time.monotonic()
                    try:
                        self.arm.disconnect(park_first=effective_park)
                        info = getattr(self.arm, "last_disconnect_info", None)
                        still_alive = False
                        arm_ok = True
                        arm_err: Optional[str] = None
                        if isinstance(info, dict):
                            still_alive = bool(info.get("thread_still_alive", False))
                            park_executed = bool(info.get("park_executed", effective_park))
                            park_confirmed = bool(info.get("park_confirmed", False))
                            for e in info.get("errors", ()) or ():
                                errors.append(f"arm: {e}")
                                arm_err = str(e)
                                arm_ok = False
                            if info.get("completed") is False and arm_ok:
                                arm_ok = False
                                errors.append("arm: disconnect_not_completed")
                                arm_err = "disconnect_not_completed"
                            if still_alive:
                                arm_ok = False
                                incomplete.append("arm.worker_thread")
                        else:
                            park_executed = bool(effective_park)
                            park_confirmed = bool(
                                effective_park and getattr(self.arm, "action_source", None) == ActionSource.MOCK
                            )
                        if arm_ok and not still_alive:
                            newly_cleaned.append("arm")
                        records.append(
                            ResourceCleanupRecord(
                                resource="arm",
                                attempted=True,
                                completed=arm_ok and not still_alive,
                                still_alive=still_alive,
                                error=arm_err,
                                duration_s=max(0.0, time.monotonic() - t0),
                            )
                        )
                    except Exception as exc:
                        errors.append(f"arm: {type(exc).__name__}: {exc}")
                        records.append(
                            ResourceCleanupRecord(
                                resource="arm",
                                attempted=True,
                                completed=False,
                                error=str(exc),
                                error_type=type(exc).__name__,
                                duration_s=max(0.0, time.monotonic() - t0),
                            )
                        )

            t_end = time.monotonic()
            if incomplete:
                status = TeardownStatus.INCOMPLETE_BLOCKED
                msg = f"退出清理未完成（存在阻塞未退出的句柄: {', '.join(incomplete)}）"
            elif errors:
                status = TeardownStatus.PARTIAL
                msg = f"退出清理完成但存在 {len(errors)} 项错误"
            elif effective_park and not park_confirmed:
                status = TeardownStatus.PARTIAL
                msg = "已执行断开，但停泊到位未获确认"
            else:
                status = TeardownStatus.COMPLETED
                msg = "已安全停泊并完成资源清理" if (effective_park and park_confirmed) else "已完成资源清理（未执行停泊）"

            report = ShutdownReport(
                exit_reason=eff_exit_reason,
                status=status,
                park_requested=bool(park_first),
                park_allowed=bool(effective_park),
                park_executed=park_executed,
                park_confirmed=park_confirmed,
                holding_status=decision.holding_status,
                manual_intervention_required=bool(manual_needed or bool(incomplete)),
                physical_stop_confirmed=False,
                motion_decision_reasons=tuple(decision_reasons),
                original_exception=str(original_exception) if original_exception is not None else None,
                original_exception_type=type(original_exception).__name__ if original_exception is not None else None,
                resources=records,
                incomplete_resources=incomplete,
                errors=errors,
                started_at=t_start,
                finished_at=t_end,
                duration_s=max(0.0, t_end - t_start),
                message=msg,
            )
            with self._teardown_lock:
                self._cleaned_resources.update(newly_cleaned)
                self.last_shutdown_result = report
                self._teardown_state = "completed" if (not errors and not incomplete) else "incomplete"
            return report
        finally:
            with self._teardown_lock:
                if self._teardown_owner_tid == cur_tid:
                    self._teardown_owner_tid = None
                    if self._teardown_state == "in_progress":
                        self._teardown_state = "incomplete"
                    if self._teardown_done_evt is not None:
                        self._teardown_done_evt.set()

    def disconnect(self, park_first: bool = True) -> None:
        """安全按序停止力控、相机、压触并断开机械臂（经统一退出策略把关，禁止不安全停泊）。"""
        reason = self._pending_exit_reason or ExitReason.DISCONNECT_REQUEST
        self._pending_exit_reason = None
        self.shutdown(exit_reason=reason, park_first=park_first)

    # ------------------------------------------------------------------
    # 统一上层调用接口（运动 / 最小充分力抓取 / 实时标准状态字典）
    # ------------------------------------------------------------------
    def set_speed(self, speed: float) -> Tuple[float, str]:
        if self.arm is None:
            return float(speed), "none"
        return self.arm.set_speed(speed)

    def set_gripper_speed(self, gripper_speed: float) -> float:
        if self.gripper is None:
            return float(max(5.0, min(300.0, float(gripper_speed))))
        return float(self.gripper.set_speed(gripper_speed))

    def _has_pending_or_unresolved_actions(self) -> bool:
        with self._teardown_lock:
            return bool(self._in_flight_actions or self._unresolved_by_resource)

    def _begin_business_action(self, resource: str, action_type: str) -> Optional[Tuple[int, int]]:
        """
        统一业务动作准入与在途登记（短临界区，绝不持锁调用外部适配器）：
          - 若平台已进入退出清理阶段 (`_shutting_down=True`)，立即返回 None 拒绝下发；
          - 否则原子登记在途令牌 `(token, session_gen)`，确保退出清理可立即感知未返回动作。
        """
        with self._teardown_lock:
            if self._shutting_down:
                return None
            self._action_seq += 1
            tok = self._action_seq
            sid = self._session_gen
            self._in_flight_actions[tok] = f"{resource}:{action_type}"
            return tok, sid

    def _end_action_with_result(
        self,
        token: int,
        session_gen: int,
        resource: str,
        result: ActionResult,
    ) -> ActionResult:
        self.last_action_result = result
        with self._teardown_lock:
            self._in_flight_actions.pop(token, None)
            if session_gen != self._session_gen:
                return result
            if result.status == ActionStatus.REJECTED:
                return result
            if result.status == ActionStatus.TIMED_OUT or (
                result.status
                in (
                    ActionStatus.SUBMITTED,
                    ActionStatus.ACCEPTED,
                    ActionStatus.RUNNING,
                    ActionStatus.FAILED,
                    ActionStatus.UNKNOWN,
                )
                and result.execution_stopped != ExecutionStopped.TRUE
            ):
                self._unresolved_by_resource[resource] = f"unresolved_action:{resource}:{result.action_type}:{result.status.value}"
            elif result.execution_stopped == ExecutionStopped.TRUE and result.status in (
                ActionStatus.SUCCEEDED,
                ActionStatus.CANCELLED,
            ):
                self._unresolved_by_resource.pop(resource, None)
        return result

    def _end_action_with_legacy(
        self,
        token: int,
        session_gen: int,
        resource: str,
        action_type: str,
        *,
        wait: bool,
        returned_ok: bool,
        raised: bool = False,
        pre_connected: bool = True,
    ) -> None:
        with self._teardown_lock:
            self._in_flight_actions.pop(token, None)
            if session_gen != self._session_gen:
                return
            if raised:
                self._unresolved_by_resource[resource] = f"unresolved_action:{resource}:{action_type}:exception"
            elif not wait and returned_ok:
                self._unresolved_by_resource[resource] = f"unresolved_action:{resource}:{action_type}:submitted_async"
            elif wait and not returned_ok and pre_connected:
                self._unresolved_by_resource[resource] = f"unresolved_action:{resource}:{action_type}:legacy_false_unknown"
            elif wait and returned_ok:
                self._unresolved_by_resource.pop(resource, None)

    @staticmethod
    def _can_use_structured(adapter: Any, legacy_name: str, result_name: str) -> bool:
        """
        优先复用结构化单次执行路径，保留完整 ActionResult 证据（区分零下发 REJECTED 与提交后 TIMED_OUT）。
        仅当调用方/测试显式在实例上覆写了旧方法，或传入非适配器 Mock 时回退旧入口。
        """
        if adapter is None:
            return False
        if legacy_name in getattr(adapter, "__dict__", {}):
            return False
        if not isinstance(adapter, (ArmAdapter, GripperAdapter)):
            return False
        return callable(getattr(adapter, result_name, None))

    def _record_action_result(self, result: ActionResult) -> ActionResult:
        self.last_action_result = result
        return result

    @staticmethod
    def _shutting_down_action(action_type: str, device_name: str) -> ActionResult:
        t0 = time.monotonic()
        return ActionResult(
            action_type=action_type,
            status=ActionStatus.REJECTED,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.CANCELLED,
            message="平台正在退出清理，拒绝新的业务动作",
            source=ActionSource.UNKNOWN,
            started_at=t0,
            finished_at=t0,
            execution_stopped=ExecutionStopped.UNKNOWN,
            details={"device": device_name, "dispatched": False, "shutting_down": True},
        )

    @staticmethod
    def _unavailable_action(action_type: str, device_name: str) -> ActionResult:
        t0 = time.monotonic()
        return ActionResult(
            action_type=action_type,
            status=ActionStatus.REJECTED,
            completion_level=CompletionLevel.NONE,
            error_code=ActionErrorCode.DEVICE_UNAVAILABLE,
            message=f"未配置{device_name}适配器",
            source=ActionSource.UNKNOWN,
            started_at=t0,
            finished_at=t0,
            execution_stopped=ExecutionStopped.UNKNOWN,
            details={"device": device_name, "dispatched": False},
        )

    def set_gripper_position_result(
        self,
        pos_0_1000: float,
        speed: Optional[float] = None,
        wait: bool = False,
    ) -> ActionResult:
        ticket = self._begin_business_action("gripper", "set_gripper_position")
        if ticket is None:
            return self._record_action_result(self._shutting_down_action("set_gripper_position", "gripper"))
        tok, sid = ticket
        if self.gripper is None:
            return self._end_action_with_result(tok, sid, "gripper", self._unavailable_action("set_gripper_position", "gripper"))
        try:
            res = self.gripper.set_position_result(pos_0_1000, speed=speed, wait=wait)
        except Exception:
            self._end_action_with_legacy(tok, sid, "gripper", "set_gripper_position", wait=wait, returned_ok=False, raised=True)
            raise
        return self._end_action_with_result(tok, sid, "gripper", res)

    def set_gripper_position(
        self,
        pos_0_1000: float,
        speed: Optional[float] = None,
        wait: bool = False,
    ) -> bool:
        if self._can_use_structured(self.gripper, "set_position", "set_position_result"):
            res = self.set_gripper_position_result(pos_0_1000, speed=speed, wait=wait)
            return res.submitted if not wait else res.succeeded
        ticket = self._begin_business_action("gripper", "set_gripper_position")
        if ticket is None:
            return False
        tok, sid = ticket
        if self.gripper is None:
            self._end_action_with_legacy(tok, sid, "gripper", "set_gripper_position", wait=wait, returned_ok=False, pre_connected=False)
            return False
        pre_conn = bool(getattr(self.gripper, "is_connected", True))
        try:
            ok = bool(self.gripper.set_position(pos_0_1000, speed=speed, wait=wait))
        except Exception:
            self._end_action_with_legacy(tok, sid, "gripper", "set_gripper_position", wait=wait, returned_ok=False, raised=True, pre_connected=pre_conn)
            raise
        self._end_action_with_legacy(tok, sid, "gripper", "set_gripper_position", wait=wait, returned_ok=ok, pre_connected=pre_conn)
        return ok

    def estop(self) -> None:
        """
        软件急停入口：
          - 立即锁存急停与禁止退出运动标志；
          - 夹爪力控停止失败绝不跳过机械臂急停；
          - 记录清理错误，不将软件急停等同于物理停止确认。
        """
        self._estop_latched = True
        self._exit_motion_inhibited = True
        errs: List[str] = []
        if self.gripper is not None:
            try:
                self.gripper.stop_force_control()
            except Exception as exc:
                errs.append(f"gripper.stop_force_control: {type(exc).__name__}: {exc}")
        if self.arm is not None:
            try:
                self.arm.estop()
            except Exception as exc:
                errs.append(f"arm.estop: {type(exc).__name__}: {exc}")
        self.last_estop_errors = errs

    def safe_park(self) -> bool:
        ticket = self._begin_business_action("arm", "safe_park")
        if ticket is None:
            return False
        tok, sid = ticket
        if self.arm is None:
            self._end_action_with_legacy(tok, sid, "arm", "safe_park", wait=True, returned_ok=False)
            return False
        try:
            if self.gripper is not None:
                self.gripper.stop_force_control()
            ok = bool(self.arm.safe_park())
        except Exception:
            self._end_action_with_legacy(tok, sid, "arm", "safe_park", wait=True, returned_ok=False, raised=True)
            raise
        self._end_action_with_legacy(tok, sid, "arm", "safe_park", wait=True, returned_ok=ok)
        return ok

    def move_joints_result(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> ActionResult:
        ticket = self._begin_business_action("arm", "move_joints")
        if ticket is None:
            return self._record_action_result(self._shutting_down_action("move_joints", "arm"))
        tok, sid = ticket
        if self.arm is None:
            return self._end_action_with_result(tok, sid, "arm", self._unavailable_action("move_joints", "arm"))
        try:
            res = self.arm.move_joints_result(joints_deg, gripper=gripper, speed=speed, wait=wait, timeout_s=timeout_s)
        except Exception:
            self._end_action_with_legacy(tok, sid, "arm", "move_joints", wait=wait, returned_ok=False, raised=True)
            raise
        return self._end_action_with_result(tok, sid, "arm", res)

    def move_joints(
        self,
        joints_deg: Sequence[float],
        gripper: Optional[float] = None,
        speed: Optional[float] = None,
        wait: bool = True,
        timeout_s: float = 15.0,
    ) -> bool:
        if self._can_use_structured(self.arm, "move_joints", "move_joints_result"):
            res = self.move_joints_result(joints_deg, gripper=gripper, speed=speed, wait=wait, timeout_s=timeout_s)
            return res.submitted if not wait else res.succeeded
        ticket = self._begin_business_action("arm", "move_joints")
        if ticket is None:
            return False
        tok, sid = ticket
        if self.arm is None:
            self._end_action_with_legacy(tok, sid, "arm", "move_joints", wait=wait, returned_ok=False, pre_connected=False)
            return False
        pre_conn = bool(getattr(self.arm, "is_connected", True))
        try:
            ok = bool(self.arm.move_joints(joints_deg, gripper=gripper, speed=speed, wait=wait, timeout_s=timeout_s))
        except Exception:
            self._end_action_with_legacy(tok, sid, "arm", "move_joints", wait=wait, returned_ok=False, raised=True, pre_connected=pre_conn)
            raise
        self._end_action_with_legacy(tok, sid, "arm", "move_joints", wait=wait, returned_ok=ok, pre_connected=pre_conn)
        return ok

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
        ticket = self._begin_business_action("arm", "move_cartesian")
        if ticket is None:
            return self._record_action_result(self._shutting_down_action("move_cartesian", "arm"))
        tok, sid = ticket
        if self.arm is None:
            return self._end_action_with_result(tok, sid, "arm", self._unavailable_action("move_cartesian", "arm"))
        try:
            res = self.arm.move_cartesian_result(
                xyz_m,
                mode=mode,
                arch_clearance_m=arch_clearance_m,
                gripper_end=gripper_end,
                speed=speed,
                wait=wait,
                timeout_s=timeout_s,
            )
        except Exception:
            self._end_action_with_legacy(tok, sid, "arm", "move_cartesian", wait=wait, returned_ok=False, raised=True)
            raise
        return self._end_action_with_result(tok, sid, "arm", res)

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
        if self._can_use_structured(self.arm, "move_cartesian", "move_cartesian_result"):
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
        ticket = self._begin_business_action("arm", "move_cartesian")
        if ticket is None:
            return False, "平台正在退出清理，拒绝新的业务动作"
        tok, sid = ticket
        if self.arm is None:
            self._end_action_with_legacy(tok, sid, "arm", "move_cartesian", wait=wait, returned_ok=False, pre_connected=False)
            return False, "未配置机械臂适配器"
        pre_conn = bool(getattr(self.arm, "is_connected", True))
        try:
            ok, msg = self.arm.move_cartesian(
                xyz_m,
                mode=mode,
                arch_clearance_m=arch_clearance_m,
                gripper_end=gripper_end,
                speed=speed,
                wait=wait,
                timeout_s=timeout_s,
            )
        except Exception:
            self._end_action_with_legacy(tok, sid, "arm", "move_cartesian", wait=wait, returned_ok=False, raised=True, pre_connected=pre_conn)
            raise
        self._end_action_with_legacy(tok, sid, "arm", "move_cartesian", wait=wait, returned_ok=bool(ok), pre_connected=pre_conn)
        return bool(ok), msg

    def zero_tactile(self, wait_s: float = 0.35) -> None:
        if self.tactile is not None and self.tactile.is_connected:
            self.tactile.zero(wait_s=wait_s)

    def adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        """执行最小充分力自适应压触抓取（柔触定初力 + 搬运防滑按需补力）。"""
        ticket = self._begin_business_action("gripper", "adaptive_grasp")
        if ticket is None:
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="平台正在退出清理，拒绝新的业务动作")
        tok, sid = ticket
        if self.gripper is None:
            self._end_action_with_legacy(tok, sid, "gripper", "adaptive_grasp", wait=True, returned_ok=False)
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="未配置夹爪适配器")
        try:
            st = self.gripper.start_adaptive_grasp(timeout_s=timeout_s)
        except Exception:
            self._end_action_with_legacy(tok, sid, "gripper", "adaptive_grasp", wait=True, returned_ok=False, raised=True)
            raise
        done_ok = str(getattr(st, "force_ctrl_state", "")).upper() in ("HOLDING", "EMPTY", "IDLE")
        self._end_action_with_legacy(tok, sid, "gripper", "adaptive_grasp", wait=True, returned_ok=done_ok)
        return st

    def release(self, g_open: float = 950.0, wait: bool = True, timeout_s: float = 4.0) -> GripperState:
        ticket = self._begin_business_action("gripper", "release")
        if ticket is None:
            return GripperState(force_ctrl_state="SAFETY_STOP", force_ctrl_msg="平台正在退出清理，拒绝新的业务动作")
        tok, sid = ticket
        if self.gripper is None:
            self._end_action_with_legacy(tok, sid, "gripper", "release", wait=wait, returned_ok=False)
            return GripperState()
        try:
            st = self.gripper.release(g_open=g_open, wait=wait, timeout_s=timeout_s)
        except Exception:
            self._end_action_with_legacy(tok, sid, "gripper", "release", wait=wait, returned_ok=False, raised=True)
            raise
        ok_rel = (not wait) or (str(getattr(st, "force_ctrl_state", "")).upper() == "IDLE")
        self._end_action_with_legacy(tok, sid, "gripper", "release", wait=wait, returned_ok=ok_rel)
        return st

    def get_snapshot(self) -> RobotSnapshot:
        """一次性采集整机所有子系统的标准化实时状态快照。"""
        arm_st = self.arm.get_state().at_snapshot_read() if self.arm is not None else ArmState()
        grip_st = self.gripper.get_state().at_snapshot_read() if self.gripper is not None else GripperState()
        tac_fr = self.tactile.get_frame().at_snapshot_read() if self.tactile is not None else TactileFrame()
        cam_frs = {name: cam.get_frame().at_snapshot_read() for name, cam in self.cameras.items()}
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
