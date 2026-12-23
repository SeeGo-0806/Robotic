"""
P0-02 离线单元测试：`robot_core` 通用任务必需设备声明、连接结果、首帧与运行中有效性检查。

全部使用纯 Python + NumPy 假适配器与可控时钟（零硬件、零 Studio/项目/OS 绑定、无真实睡眠）：
  1. 兼容旧二元返回 `ok, report = bot.connect(...)` 并同步输出结构化 `last_connect_result`；
  2. 复现 Mock 相机/压触离线场景：区分「请求连接（可选降级）」与「任务必需（返回 False）」；
  3. 覆盖四类核心任务场景（纯关节、视觉定位、视觉抓取、触觉抓取）的正例、缺失必需反例、可选降级与下游零调用；
  4. 明确区分 `NOT_CONFIGURED` / `CONNECT_FAILED` / `OFFLINE` / `FIRST_FRAME_TIMEOUT` / `INVALID_FRAME` / `STALE_FRAME`；
  5. 验证部分连接失败或首帧超时时，按逆序释放本次已占用资源，且机械臂强制 `park_first=False` 零运动触发；
  6. 验证运行中 `check_readiness(...)` 检出断流、帧过期与可选设备降级。
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

# 允许从任意工作目录直接运行本测试
_CORE_ROOT = Path(__file__).resolve().parents[1]
if str(_CORE_ROOT) not in sys.path:
    sys.path.insert(0, str(_CORE_ROOT))

from robot_core import (
    ArmAdapter,
    ArmState,
    CameraAdapter,
    CameraFrame,
    CameraIntrinsicsData,
    CameraRequirement,
    DeviceStatus,
    FailureReason,
    GripperAdapter,
    GripperState,
    RobotPlatform,
    TactileAdapter,
    TactileFrame,
    TactileRequirement,
    TaskDeviceRequirements,
    camera_device_key,
)


class FakeClock:
    """可控单调时钟，用于首帧超时与帧过期测试（零真实睡眠）。"""

    def __init__(self, start: float = 100.0) -> None:
        self.now: float = float(start)
        self.sleeps: List[float] = []

    def __call__(self) -> float:
        return self.now

    def sleep(self, dt: float) -> None:
        step = max(0.0, float(dt))
        self.sleeps.append(step)
        self.now += step if step > 0.0 else 0.01

    def advance(self, dt: float) -> None:
        self.now += float(dt)


class SpyArmAdapter(ArmAdapter):
    """可注入故障并记录连接/断开/运动调用的假机械臂适配器。"""

    def __init__(
        self,
        *,
        connect_ok: bool = True,
        connect_msg: str = "SpyArm online",
        connect_error: Optional[BaseException] = None,
        stay_online_after_connect: bool = True,
        disconnect_error: Optional[BaseException] = None,
    ) -> None:
        self._connect_ok = connect_ok
        self._connect_msg = connect_msg
        self._connect_error = connect_error
        self._stay_online = stay_online_after_connect
        self._disconnect_error = disconnect_error
        self._connected = False
        self.connect_calls: int = 0
        self.disconnect_calls: List[Dict[str, Any]] = []
        self.move_joints_calls: int = 0
        self.move_cartesian_calls: int = 0
        self.safe_park_calls: int = 0

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self.connect_calls += 1
        if self._connect_error is not None:
            raise self._connect_error
        if self._connect_ok:
            self._connected = self._stay_online
            return True, self._connect_msg
        self._connected = False
        return False, self._connect_msg

    def disconnect(self, park_first: bool = True) -> None:
        self.disconnect_calls.append({"park_first": bool(park_first)})
        if park_first and self._connected:
            self.safe_park()
        self._connected = False
        if self._disconnect_error is not None:
            raise self._disconnect_error

    @property
    def is_connected(self) -> bool:
        return self._connected

    def set_online(self, online: bool) -> None:
        self._connected = bool(online)

    def get_state(self) -> ArmState:
        return ArmState(connected=self._connected, enabled=self._connected, status_msg="online" if self._connected else "offline")

    def set_enabled(self, enabled: bool) -> None:
        pass

    def estop(self) -> None:
        pass

    def set_speed(self, speed: float) -> Tuple[float, str]:
        return float(speed), "spy"

    def move_joints(self, joints_deg: Sequence[float], gripper=None, speed=None, wait=True, timeout_s=15.0) -> bool:
        self.move_joints_calls += 1
        return self._connected

    def move_cartesian(self, xyz_m: Sequence[float], mode="MoveL", arch_clearance_m=0.06, gripper_end=None, speed=None, wait=True, timeout_s=20.0) -> Tuple[bool, str]:
        self.move_cartesian_calls += 1
        return self._connected, "ok" if self._connected else "offline"

    def safe_park(self) -> bool:
        self.safe_park_calls += 1
        return True


class SpyGripperAdapter(GripperAdapter):
    """可注入故障并记录生命周期与动作调用的假夹爪适配器。"""

    def __init__(
        self,
        *,
        connect_ok: bool = True,
        connect_msg: str = "SpyGripper online",
        disconnect_error: Optional[BaseException] = None,
    ) -> None:
        self._connect_ok = connect_ok
        self._connect_msg = connect_msg
        self._disconnect_error = disconnect_error
        self._connected = False
        self.connect_calls: int = 0
        self.disconnect_calls: int = 0
        self.stop_force_calls: int = 0
        self.set_position_calls: int = 0
        self.adaptive_grasp_calls: int = 0

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self.connect_calls += 1
        self._connected = bool(self._connect_ok)
        return self._connected, self._connect_msg

    def disconnect(self) -> None:
        self.disconnect_calls += 1
        self._connected = False
        if self._disconnect_error is not None:
            raise self._disconnect_error

    def set_online(self, online: bool) -> None:
        self._connected = bool(online)

    def get_state(self) -> GripperState:
        return GripperState(connected=self._connected, position=900.0)

    def set_position(self, pos_0_1000: float, speed: Optional[float] = None, wait: bool = False) -> bool:
        self.set_position_calls += 1
        return self._connected

    def start_adaptive_grasp(self, timeout_s: float = 8.0) -> GripperState:
        self.adaptive_grasp_calls += 1
        return GripperState(connected=self._connected, force_ctrl_state="HOLDING")

    def stop_force_control(self) -> None:
        self.stop_force_calls += 1


class SpyCameraAdapter(CameraAdapter):
    """可编程帧序列与时间戳的假相机适配器。"""

    def __init__(
        self,
        name: str = "wrist",
        *,
        connect_ok: bool = True,
        connect_msg: str = "SpyCam online",
        clock: Optional[FakeClock] = None,
        frame_factory: Optional[Callable[[int, float], CameraFrame]] = None,
    ) -> None:
        self._name = name
        self._connect_ok = connect_ok
        self._connect_msg = connect_msg
        self._clock = clock or FakeClock()
        self._frame_factory = frame_factory
        self._connected = False
        self.connect_calls: int = 0
        self.disconnect_calls: int = 0
        self.frame_calls: int = 0
        self.override_frame: Optional[CameraFrame] = None

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self.connect_calls += 1
        self._connected = bool(self._connect_ok)
        return self._connected, self._connect_msg

    def disconnect(self) -> None:
        self.disconnect_calls += 1
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def set_online(self, online: bool) -> None:
        self._connected = bool(online)

    def get_frame(self) -> CameraFrame:
        self.frame_calls += 1
        if self.override_frame is not None:
            return self.override_frame
        if self._frame_factory is not None:
            return self._frame_factory(self.frame_calls, self._clock())
        return CameraFrame(
            name=self._name,
            connected=self._connected,
            rgb=np.zeros((16, 16, 3), dtype=np.uint8) if self._connected else None,
            depth_m=np.full((16, 16), 0.35, dtype=np.float32) if self._connected else None,
            intrinsics=CameraIntrinsicsData(width=16, height=16, fx=100.0, fy=100.0, cx=8.0, cy=8.0),
            fps=30.0 if self._connected else 0.0,
            timestamp=self._clock() if self._connected else 0.0,
            status_msg="online" if self._connected else "offline",
        )


class SpyTactileAdapter(TactileAdapter):
    """可编程帧序列与时间戳的假压触适配器。"""

    def __init__(
        self,
        *,
        connect_ok: bool = True,
        connect_msg: str = "SpyTactile online",
        clock: Optional[FakeClock] = None,
        frame_factory: Optional[Callable[[int, float], TactileFrame]] = None,
    ) -> None:
        self._connect_ok = connect_ok
        self._connect_msg = connect_msg
        self._clock = clock or FakeClock()
        self._frame_factory = frame_factory
        self._connected = False
        self.connect_calls: int = 0
        self.disconnect_calls: int = 0
        self.frame_calls: int = 0
        self.override_frame: Optional[TactileFrame] = None

    def connect(self, **_kwargs: Any) -> Tuple[bool, str]:
        self.connect_calls += 1
        self._connected = bool(self._connect_ok)
        return self._connected, self._connect_msg

    def disconnect(self) -> None:
        self.disconnect_calls += 1
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def set_online(self, online: bool) -> None:
        self._connected = bool(online)

    def get_frame(self) -> TactileFrame:
        self.frame_calls += 1
        if self.override_frame is not None:
            return self.override_frame
        if self._frame_factory is not None:
            return self._frame_factory(self.frame_calls, self._clock())
        return TactileFrame(
            connected_left=self._connected,
            connected_right=self._connected,
            left_mn=np.zeros(60, dtype=np.float32),
            right_mn=np.zeros(60, dtype=np.float32),
            fps=60.0 if self._connected else 0.0,
            timestamp=self._clock() if self._connected else 0.0,
            source="mock" if self._connected else "disconnected",
            status_msg="online" if self._connected else "offline",
        )

    def zero(self, wait_s: float = 0.0) -> None:
        pass


class TestDeviceRequirementsAndReadiness(unittest.TestCase):
    """P0-02：通用任务必需设备声明、连接释放与运行中检查回归。"""

    def test_legacy_connect_binary_return_compatibility_and_offline_repro(self) -> None:
        arm = SpyArmAdapter()
        gripper = SpyGripperAdapter()
        cam_off = SpyCameraAdapter("wrist", connect_ok=False, connect_msg="camera offline")
        tac_off = SpyTactileAdapter(connect_ok=False, connect_msg="tactile offline")
        bot = RobotPlatform(
            robot_id="legacy_compat_bot",
            arm=arm,
            gripper=gripper,
            cameras={"wrist": cam_off},
            tactile=tac_off,
        )

        # 旧调用（未传 requirements）：保持旧二元返回兼容，但结构化结果明确标出可选降级原因
        ok_legacy, rep_legacy = bot.connect(connect_cameras=True, connect_tactile=True)
        self.assertIs(ok_legacy, True)
        self.assertIsInstance(rep_legacy, dict)
        self.assertIn("arm", rep_legacy)
        self.assertIn("gripper", rep_legacy)
        self.assertIn("tactile", rep_legacy)
        self.assertIn("camera:wrist", rep_legacy)
        self.assertIsNotNone(bot.last_connect_result)
        assert bot.last_connect_result is not None
        self.assertEqual(bot.last_connect_result.devices["camera:wrist"].status, DeviceStatus.DEGRADED)
        self.assertEqual(bot.last_connect_result.devices["camera:wrist"].reason, FailureReason.CONNECT_FAILED)
        self.assertEqual(bot.last_connect_result.devices["tactile"].status, DeviceStatus.DEGRADED)
        self.assertEqual(bot.last_connect_result.devices["tactile"].reason, FailureReason.CONNECT_FAILED)

        # 同一组离线设备，当任务声明相机与压触为必需时，connect(requirements=...) 必须返回 False
        req_strict = TaskDeviceRequirements(
            require_arm=True,
            require_gripper=True,
            tactile=TactileRequirement(required=True),
            cameras=(CameraRequirement(name="wrist", required=True, require_rgb=True, require_depth=True),),
        )
        ok_strict, rep_strict = bot.connect(requirements=req_strict)
        self.assertIs(ok_strict, False)
        self.assertIsInstance(rep_strict, dict)
        assert bot.last_connect_result is not None
        self.assertEqual(bot.last_connect_result.failed_required, ("tactile",))
        self.assertEqual(bot.last_connect_result.devices["tactile"].reason, FailureReason.CONNECT_FAILED)
        self.assertTrue(bot.last_connect_result.released_on_failure)
        # Legacy connection owns the arm. The failed retry must only unwind its own worker.
        self.assertEqual(bot.last_connect_result.released_devices, ("tactile",))
        self.assertTrue(bot.arm.is_connected)

    def test_pure_joint_task_degrades_optional_sensors_without_blocking(self) -> None:
        arm = SpyArmAdapter()
        cam_off = SpyCameraAdapter("wrist", connect_ok=False, connect_msg="camera offline")
        tac_off = SpyTactileAdapter(connect_ok=False, connect_msg="tactile offline")
        bot = RobotPlatform(robot_id="joint_only_bot", arm=arm, cameras={"wrist": cam_off}, tactile=tac_off)

        req = TaskDeviceRequirements(
            require_arm=True,
            tactile=TactileRequirement(required=False),
            cameras=(CameraRequirement(name="wrist", required=False),),
        )
        res = bot.connect_with_requirements(req)

        self.assertIs(res.ok, True)
        self.assertEqual(res.failed_required, ())
        self.assertEqual(set(res.degraded_optional), {"tactile", "camera:wrist"})
        self.assertEqual(res.devices["arm"].status, DeviceStatus.READY)
        self.assertIs(bot.move_joints([0.0, -45.0, -45.0, 0.0, -45.0, 0.0]), True)
        self.assertEqual(arm.move_joints_calls, 1)

    def test_vision_localization_positive_missing_config_and_invalid_depth(self) -> None:
        clock = FakeClock(200.0)
        cam_ok = SpyCameraAdapter("front_rgbd", clock=clock)
        arm = SpyArmAdapter()
        bot = RobotPlatform(robot_id="vision_bot", arm=arm, cameras={"front_rgbd": cam_ok})

        # 1) 正例：指定逻辑相机 + RGB + 有效深度 + 时效通过
        req_ok = TaskDeviceRequirements(
            cameras=(
                CameraRequirement(
                    name="front_rgbd",
                    required=True,
                    require_rgb=True,
                    require_depth=True,
                    min_valid_depth_ratio=0.5,
                    first_frame_timeout_s=0.5,
                    max_frame_age_s=1.0,
                ),
            ),
        )
        res_ok = bot.connect_with_requirements(req_ok, clock=clock, sleep_fn=clock.sleep)
        self.assertIs(res_ok.ok, True)
        self.assertEqual(res_ok.devices["camera:front_rgbd"].status, DeviceStatus.READY)
        self.assertIs(res_ok.devices["camera:front_rgbd"].frame_valid, True)
        self.assertEqual(arm.connect_calls, 0)  # 未声明 arm，不应触碰

        # 2) 反例：缺配置（未配置逻辑相机 overhead）-> 零硬件连接、下游执行为 0
        req_missing = TaskDeviceRequirements(
            require_arm=True,
            cameras=(CameraRequirement(name="overhead", required=True, require_depth=True),),
        )
        res_missing = bot.connect_with_requirements(req_missing, clock=clock, sleep_fn=clock.sleep)
        self.assertIs(res_missing.ok, False)
        self.assertEqual(res_missing.failed_required, ("camera:overhead",))
        self.assertEqual(res_missing.devices["camera:overhead"].reason, FailureReason.NOT_CONFIGURED)
        self.assertEqual(res_missing.devices["arm"].status, DeviceStatus.SKIPPED)
        self.assertEqual(arm.connect_calls, 0)
        self.assertEqual(arm.move_joints_calls, 0)

        # 3) 反例：深度全零/无效导致首帧超时
        def _bad_depth_frame(_idx: int, ts: float) -> CameraFrame:
            return CameraFrame(
                name="bad_depth",
                connected=True,
                rgb=np.zeros((8, 8, 3), dtype=np.uint8),
                depth_m=np.zeros((8, 8), dtype=np.float32),
                timestamp=ts,
            )

        cam_bad = SpyCameraAdapter("bad_depth", clock=clock, frame_factory=_bad_depth_frame)
        bot_bad = RobotPlatform(robot_id="bad_depth_bot", cameras={"bad_depth": cam_bad})
        req_bad = TaskDeviceRequirements(
            cameras=(
                CameraRequirement(
                    name="bad_depth",
                    required=True,
                    require_rgb=True,
                    require_depth=True,
                    first_frame_timeout_s=0.1,
                ),
            ),
            poll_interval_s=0.02,
        )
        res_bad = bot_bad.connect_with_requirements(req_bad, clock=clock, sleep_fn=clock.sleep)
        self.assertIs(res_bad.ok, False)
        self.assertEqual(res_bad.devices["camera:bad_depth"].reason, FailureReason.FIRST_FRAME_TIMEOUT)
        self.assertEqual(res_bad.devices["camera:bad_depth"].details.get("last_reason"), FailureReason.INVALID_FRAME.value)
        self.assertTrue(res_bad.released_on_failure)
        self.assertEqual(res_bad.released_devices, ("camera:bad_depth",))
        self.assertEqual(cam_bad.disconnect_calls, 1)

    def test_first_frame_succeeds_after_initial_warmup_polls(self) -> None:
        clock = FakeClock(300.0)

        def _warmup_frames(call_idx: int, ts: float) -> CameraFrame:
            if call_idx < 3:
                return CameraFrame(name="wrist", connected=True, rgb=None, depth_m=None, timestamp=0.0)
            return CameraFrame(
                name="wrist",
                connected=True,
                rgb=np.ones((8, 8, 3), dtype=np.uint8),
                depth_m=np.full((8, 8), 0.42, dtype=np.float32),
                timestamp=ts,
            )

        cam = SpyCameraAdapter("wrist", clock=clock, frame_factory=_warmup_frames)
        bot = RobotPlatform(robot_id="warmup_bot", cameras={"wrist": cam})
        req = TaskDeviceRequirements(
            cameras=(
                CameraRequirement(
                    name="wrist",
                    required=True,
                    require_rgb=True,
                    require_depth=True,
                    first_frame_timeout_s=0.5,
                    max_frame_age_s=0.5,
                ),
            ),
            poll_interval_s=0.05,
        )
        res = bot.connect_with_requirements(req, clock=clock, sleep_fn=clock.sleep)
        self.assertIs(res.ok, True)
        self.assertEqual(cam.frame_calls, 3)
        self.assertEqual(res.devices["camera:wrist"].status, DeviceStatus.READY)

    def test_partial_connect_failure_releases_acquired_resources_without_motion(self) -> None:
        clock = FakeClock(400.0)
        arm = SpyArmAdapter()
        gripper = SpyGripperAdapter()
        tactile = SpyTactileAdapter(clock=clock)
        cam_fail = SpyCameraAdapter("wrist", connect_ok=False, connect_msg="USB busy", clock=clock)
        bot = RobotPlatform(
            robot_id="partial_fail_bot",
            arm=arm,
            gripper=gripper,
            tactile=tactile,
            cameras={"wrist": cam_fail},
        )

        req = TaskDeviceRequirements(
            require_arm=True,
            require_gripper=True,
            tactile=TactileRequirement(required=True, first_frame_timeout_s=0.2),
            cameras=(CameraRequirement(name="wrist", required=True, require_rgb=True, require_depth=True),),
        )
        res = bot.connect_with_requirements(req, clock=clock, sleep_fn=clock.sleep)

        self.assertIs(res.ok, False)
        self.assertEqual(res.failed_required, ("camera:wrist",))
        self.assertEqual(res.devices["camera:wrist"].reason, FailureReason.CONNECT_FAILED)
        self.assertTrue(res.released_on_failure)
        # Even a failed camera connect may leave its acquisition thread running.
        self.assertEqual(res.released_devices, ("camera:wrist", "gripper", "tactile", "arm"))
        self.assertEqual(cam_fail.disconnect_calls, 1)
        # 机械臂必须 park_first=False，且零运动触发
        self.assertEqual(arm.disconnect_calls, [{"park_first": False}])
        self.assertEqual(arm.safe_park_calls, 0)
        self.assertEqual(arm.move_joints_calls, 0)
        self.assertEqual(arm.move_cartesian_calls, 0)
        self.assertEqual(gripper.stop_force_calls, 1)
        self.assertEqual(gripper.disconnect_calls, 1)
        self.assertEqual(gripper.set_position_calls, 0)
        self.assertEqual(gripper.adaptive_grasp_calls, 0)
        self.assertEqual(tactile.disconnect_calls, 1)

    def test_cleanup_continues_even_if_one_device_disconnect_raises(self) -> None:
        clock = FakeClock(500.0)
        arm = SpyArmAdapter()
        gripper = SpyGripperAdapter(disconnect_error=RuntimeError("gripper close err"))
        tactile = SpyTactileAdapter(clock=clock)
        cam_fail = SpyCameraAdapter("wrist", connect_ok=False, clock=clock)
        bot = RobotPlatform(
            robot_id="cleanup_resilience_bot",
            arm=arm,
            gripper=gripper,
            tactile=tactile,
            cameras={"wrist": cam_fail},
        )
        req = TaskDeviceRequirements(
            require_arm=True,
            require_gripper=True,
            tactile=TactileRequirement(required=True, first_frame_timeout_s=0.2),
            cameras=(CameraRequirement(name="wrist", required=True),),
        )
        res = bot.connect_with_requirements(req, clock=clock, sleep_fn=clock.sleep)
        self.assertIs(res.ok, False)
        self.assertFalse(res.released_on_failure)
        self.assertIn("gripper", res.cleanup_errors)
        self.assertEqual(res.released_devices, ("camera:wrist", "tactile", "arm"))
        self.assertEqual(tactile.disconnect_calls, 1)
        self.assertEqual(arm.disconnect_calls, [{"park_first": False}])

    def test_tactile_grasp_admission_blocks_downstream_on_invalid_or_missing_tactile(self) -> None:
        clock = FakeClock(600.0)
        arm = SpyArmAdapter()
        gripper = SpyGripperAdapter()

        # 仅单指在线，当要求双指在线时拒绝准入
        def _one_finger(_idx: int, ts: float) -> TactileFrame:
            return TactileFrame(
                connected_left=True,
                connected_right=False,
                left_mn=np.zeros(60, dtype=np.float32),
                right_mn=np.zeros(60, dtype=np.float32),
                timestamp=ts,
            )

        tactile = SpyTactileAdapter(clock=clock, frame_factory=_one_finger)
        bot = RobotPlatform(robot_id="tactile_bot", arm=arm, gripper=gripper, tactile=tactile)
        req = TaskDeviceRequirements(
            require_arm=True,
            require_gripper=True,
            tactile=TactileRequirement(required=True, require_both_fingers=True, first_frame_timeout_s=0.06),
            poll_interval_s=0.02,
        )

        res = bot.connect_with_requirements(req, clock=clock, sleep_fn=clock.sleep)
        if res.ok:
            bot.adaptive_grasp()
            bot.move_joints([0.0] * 6)

        self.assertIs(res.ok, False)
        self.assertEqual(res.failed_required, ("tactile",))
        self.assertEqual(res.devices["tactile"].reason, FailureReason.FIRST_FRAME_TIMEOUT)
        self.assertEqual(res.devices["tactile"].details.get("last_reason"), FailureReason.OFFLINE.value)
        self.assertEqual(arm.move_joints_calls, 0)
        self.assertEqual(gripper.adaptive_grasp_calls, 0)
        self.assertEqual(arm.disconnect_calls, [{"park_first": False}])

    def test_runtime_check_readiness_detects_stream_drop_stale_frame_and_optional_degradation(self) -> None:
        clock = FakeClock(1000.0)
        arm = SpyArmAdapter()
        gripper = SpyGripperAdapter()
        cam_req_dev = SpyCameraAdapter("wrist", clock=clock)
        cam_opt_dev = SpyCameraAdapter("aux", clock=clock)
        tactile = SpyTactileAdapter(clock=clock)
        bot = RobotPlatform(
            robot_id="runtime_bot",
            arm=arm,
            gripper=gripper,
            tactile=tactile,
            cameras={"wrist": cam_req_dev, "aux": cam_opt_dev},
        )
        req = TaskDeviceRequirements(
            require_arm=True,
            require_gripper=True,
            tactile=TactileRequirement(required=True, first_frame_timeout_s=0.2, max_frame_age_s=0.5),
            cameras=(
                CameraRequirement(
                    name="wrist",
                    required=True,
                    require_rgb=True,
                    require_depth=True,
                    first_frame_timeout_s=0.2,
                    max_frame_age_s=0.5,
                ),
                CameraRequirement(
                    name="aux",
                    required=False,
                    require_rgb=True,
                    require_depth=False,
                    first_frame_timeout_s=0.2,
                    max_frame_age_s=0.5,
                ),
            ),
        )

        # 初始连接全部就绪
        conn_res = bot.connect_with_requirements(req, clock=clock, sleep_fn=clock.sleep)
        self.assertIs(conn_res.ok, True)

        # 1) 可选相机运行中断流 -> 整体仍 ok=True，仅 aux 降级为 DEGRADED/OFFLINE
        cam_opt_dev.set_online(False)
        r1 = bot.check_readiness(req, clock=clock)
        self.assertIs(r1.ok, True)
        self.assertEqual(r1.degraded_optional, ("camera:aux",))
        self.assertEqual(r1.devices["camera:aux"].reason, FailureReason.OFFLINE)

        # 2) 必需相机帧冻结过期 -> 整体 ok=False，reason=STALE_FRAME
        frozen_ts = clock()
        cam_req_dev.override_frame = CameraFrame(
            name="wrist",
            connected=True,
            rgb=np.ones((8, 8, 3), dtype=np.uint8),
            depth_m=np.full((8, 8), 0.3, dtype=np.float32),
            timestamp=frozen_ts,
        )
        clock.advance(1.2)
        r2 = bot.check_readiness(req, clock=clock)
        self.assertIs(r2.ok, False)
        self.assertEqual(r2.failed_required, ("camera:wrist",))
        self.assertEqual(r2.devices["camera:wrist"].reason, FailureReason.STALE_FRAME)
        self.assertIsNotNone(r2.devices["camera:wrist"].frame_age_s)
        assert r2.devices["camera:wrist"].frame_age_s is not None
        self.assertGreater(r2.devices["camera:wrist"].frame_age_s, 0.5)

        # 3) 恢复相机，压触出现 NaN 帧 + 机械臂离线 -> 同时检出两项失败原因
        cam_req_dev.override_frame = None
        tactile.override_frame = TactileFrame(
            connected_left=True,
            connected_right=True,
            left_mn=np.array([float("nan")] * 60, dtype=np.float32),
            right_mn=np.zeros(60, dtype=np.float32),
            timestamp=clock(),
        )
        arm.set_online(False)
        r3 = bot.check_readiness(req, clock=clock)
        self.assertIs(r3.ok, False)
        self.assertEqual(set(r3.failed_required), {"arm", "tactile"})
        self.assertEqual(r3.devices["arm"].reason, FailureReason.OFFLINE)
        self.assertEqual(r3.devices["tactile"].reason, FailureReason.INVALID_FRAME)
        self.assertIs(bot.last_readiness_result, r3)

    def test_frame_after_deadline_cannot_pass(self) -> None:
        clock = FakeClock()
        def late_frame(index, ts):
            clock.advance(0.3)
            return CameraFrame(name="wrist", connected=True, timestamp=clock(),
                               rgb=np.ones((2, 2, 3), dtype=np.uint8))
        cam = SpyCameraAdapter("wrist", clock=clock, frame_factory=late_frame)
        bot = RobotPlatform("slow", cameras={"wrist": cam})
        req = TaskDeviceRequirements(cameras=(CameraRequirement("wrist", first_frame_timeout_s=0.1),))
        result = bot.connect_with_requirements(req, clock=clock, sleep_fn=clock.sleep)
        self.assertEqual(result.reasons["camera:wrist"], FailureReason.FIRST_FRAME_TIMEOUT)
        self.assertEqual(cam.disconnect_calls, 1)

    def test_failed_context_exit_never_parks_or_repeats_cleanup(self) -> None:
        arm = SpyArmAdapter()
        cam = SpyCameraAdapter("wrist", connect_ok=False)
        with RobotPlatform("failed", arm=arm, cameras={"wrist": cam}) as bot:
            req = TaskDeviceRequirements(require_arm=True, cameras=(CameraRequirement("wrist"),))
            self.assertFalse(bot.connect_with_requirements(req).ok)
        self.assertEqual(arm.disconnect_calls, [{"park_first": False}])
        self.assertEqual(cam.disconnect_calls, 1)

    def test_camera_device_key_normalization(self) -> None:
        self.assertEqual(camera_device_key("wrist"), "camera:wrist")
        self.assertEqual(camera_device_key("camera:wrist"), "camera:wrist")
        self.assertEqual(CameraRequirement(name="camera:top").name, "top")
        self.assertEqual(CameraRequirement(name="camera:top").device_key, "camera:top")


if __name__ == "__main__":
    unittest.main()
