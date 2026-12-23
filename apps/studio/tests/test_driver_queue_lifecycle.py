"""
P0-03B 离线故障注入测试：RealRobotController 双通道优先级队列与动作生命周期。

使用真实 `RealRobotController`、`DriverCommandQueue` 与假 SDK 设备（零串口、零硬件、无长时 sleep），
通过 Event/Barrier 确定性验证：
  1. 正常关节、夹爪、自定义任务与 action_id 轨迹关联；
  2. 队列满显式拒绝新项（零静默丢弃），且满队列下 estop / cancel_motion / disconnect 优先执行；
  3. 无设备、未使能、SDK 返回 False、SDK 抛异常均报失败（无伪成功且不杀工作线程）；
  4. 入队后执行前取消零下发、执行中取消中断、重复取消与迟到回调不二次结算；
  5. 回调抛错不阻断其余回调、回调内重入调用不死锁（证明锁外派发）；
  6. 断联/工作线程退出清理全部待结算项，重连绝不重放旧命令；
  7. adaptive_grasp / release 请求归属（覆盖/停止通知旧等待方，release 不误读旧 IDLE）；
  8. 并发竞态重复压力回归（20 轮）。
"""

from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "apps"), str(REPO_ROOT / "packages" / "robot_core")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="P0-03B 驱动队列与生命周期离线测试")

from studio.core.safety_guard import SafetyGuard
from studio.drivers.real_robot_worker import RealRobotController


class FakeSDKRobot:
    """可控假原厂 SDK 句柄（纯内存，零串口）。"""

    def __init__(self) -> None:
        self.set_state_calls: List[Dict[str, Any]] = []
        self.mit_calls: List[Any] = []
        self.disconnected: int = 0
        self.return_value: Any = True
        self.send_error: Optional[BaseException] = None
        self.on_set_state: Optional[Callable[[Dict[str, Any]], Any]] = None
        self._lock = threading.Lock()

    def set_robot_state(self, **kwargs: Any) -> Any:
        with self._lock:
            self.set_state_calls.append(dict(kwargs))
            err = self.send_error
            cb = self.on_set_state
            ret = self.return_value
        if err is not None:
            raise err
        if cb is not None:
            r = cb(kwargs)
            if r is not None:
                return r
        return ret

    def get_robot_state(self, *_a: Any, **_k: Any) -> Any:
        return None

    def get_pose(self) -> Any:
        return None

    def disconnect(self) -> None:
        self.disconnected += 1


def _start_fake_worker(
    ctrl: RealRobotController,
    fake_robot: Optional[FakeSDKRobot],
    *,
    enabled: bool = True,
    control_mode: str = "POS",
    gate_evt: Optional[threading.Event] = None,
) -> threading.Thread:
    """启动精简但走真实 `_cmd_queue` 消费分支的后台线程（隔离 alicia_m_sdk 串口连接）。"""
    ctrl._stop_evt.clear()
    ctrl._cancel_traj_evt.clear()
    ctrl._robot = fake_robot
    with ctrl._lock:
        ctrl._telemetry.connected = True
        ctrl._telemetry.enabled = enabled
        ctrl._telemetry.control_mode = control_mode
        ctrl._latched_target_deg = list(ctrl._telemetry.angles_deg)

    def _run() -> None:
        try:
            while not ctrl._stop_evt.is_set():
                if gate_evt is not None:
                    gate_evt.wait(timeout=2.0)
                qcmd = ctrl._cmd_queue.pop_next()
                if qcmd is None:
                    if ctrl._force_ctrl.is_active and ctrl._telemetry.enabled and ctrl._robot is not None:
                        ctrl._step_adaptive_gripper_once(0.02, send_frame=True)
                    time.sleep(0.002)
                    continue
                ctype = qcmd.cmd_type
                cmd = qcmd.payload
                if ctype == "shutdown":
                    ctrl._settle_active_force_cmd(
                        ctrl._force_ctrl.get_status(), succeeded=False, reason="shutdown"
                    )
                    ctrl._settle_active_release_cmd(False, reason="shutdown")
                    ctrl._force_ctrl.stop()
                    ctrl._stop_evt.set()
                    break
                elif ctype == "estop":
                    ctrl._settle_active_force_cmd(
                        ctrl._force_ctrl.get_status(), succeeded=False, reason="estop"
                    )
                    ctrl._settle_active_release_cmd(False, reason="estop")
                    ctrl._force_ctrl.stop()
                elif ctype == "adaptive_grasp_start":
                    if ctrl._cmd_queue.is_cancelled(qcmd):
                        ctrl._cmd_queue.complete_command(qcmd, qcmd.cancel_value, succeeded=False, reason="cancelled")
                        continue
                    ctrl._settle_active_force_cmd(
                        ctrl._force_ctrl.get_status(), succeeded=False, reason="superseded"
                    )
                    if not ctrl._telemetry.enabled or ctrl._robot is None:
                        ctrl._cmd_queue.complete_command(qcmd, qcmd.cancel_value, succeeded=False, reason="not_ready")
                        continue
                    with ctrl._lock:
                        ctrl._active_force_cmd = qcmd
                    ctrl._force_ctrl.start_grasp(float(ctrl._telemetry.gripper))
                elif ctype == "adaptive_grasp_release":
                    if ctrl._cmd_queue.is_cancelled(qcmd):
                        ctrl._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled")
                        continue
                    ctrl._settle_active_force_cmd(
                        ctrl._force_ctrl.get_status(), succeeded=False, reason="released"
                    )
                    if not ctrl._telemetry.enabled or ctrl._robot is None:
                        ctrl._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="not_ready")
                        continue
                    st0 = ctrl._force_ctrl.start_release(float(ctrl._telemetry.gripper), g_open=float(cmd.get("g_open", 950.0)))
                    if st0.state == "IDLE":
                        ok_r = ctrl._send_latched_gripper_only(float(cmd.get("g_open", 950.0)), speed=20.0)
                        ctrl._cmd_queue.complete_command(qcmd, ok_r, succeeded=ok_r, reason="already_open")
                    else:
                        with ctrl._lock:
                            ctrl._active_release_cmd = qcmd
                elif ctype == "adaptive_grasp_stop":
                    ctrl._settle_active_force_cmd(
                        ctrl._force_ctrl.get_status(), succeeded=False, reason="stop_adaptive_grasp"
                    )
                    ctrl._settle_active_release_cmd(False, reason="stop_adaptive_grasp")
                    ctrl._force_ctrl.stop()
                elif ctype == "move_target":
                    if ctrl._cmd_queue.is_cancelled(qcmd):
                        ctrl._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_before_exec")
                        continue
                    if not ctrl._telemetry.enabled or ctrl._robot is None:
                        ctrl._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="not_ready")
                        continue
                    q_tgt = cmd.get("joints_deg")
                    grip = cmd.get("gripper")
                    spd = float(cmd.get("speed") or ctrl._speed)
                    ok_m = False
                    try:
                        if q_tgt is not None:
                            ok_m = ctrl._execute_firmware_move(
                                q_tgt, gripper=grip, speed=spd, wait_done=bool(cmd.get("wait_done", False)), cmd=qcmd
                            )
                        elif grip is not None:
                            ok_m = ctrl._send_latched_gripper_only(grip, speed=spd)
                    except Exception:
                        ok_m = False
                    ctrl._cmd_queue.complete_command(qcmd, ok_m, succeeded=ok_m)
                elif ctype == "custom_task":
                    if ctrl._cmd_queue.is_cancelled(qcmd):
                        ctrl._cmd_queue.complete_command(qcmd, False, succeeded=False, reason="cancelled_before_exec")
                        continue
                    ok_ct = False
                    try:
                        cmd["fn"](ctrl._robot, ctrl)
                        ok_ct = True
                    except Exception:
                        ok_ct = False
                    ctrl._cmd_queue.complete_command(qcmd, ok_ct, succeeded=ok_ct)
        finally:
            ctrl._settle_active_force_cmd(ctrl._force_ctrl.get_status(), succeeded=False, reason="worker_exit")
            ctrl._settle_active_release_cmd(False, reason="worker_exit")
            ctrl._cmd_queue.fail_all_pending(reason="worker_exit", close_normal=True)
            with ctrl._lock:
                ctrl._telemetry.connected = False

    t = threading.Thread(target=_run, daemon=True, name="FakeWorkerP0_03B")
    ctrl._thread = t
    t.start()
    return t


class TestDriverQueueLifecycle(unittest.TestCase):
    """P0-03B 驱动队列、优先级控制与生命周期故障注入测试。"""

    def setUp(self) -> None:
        self.safety = SafetyGuard.load()

    def test_01_normal_dispatch_order_callback_and_action_id_trace(self) -> None:
        ctrl = RealRobotController(self.safety, queue_maxsize=8)
        robot = FakeSDKRobot()
        t = _start_fake_worker(ctrl, robot)
        try:
            done1 = threading.Event()
            done2 = threading.Event()
            results: List[tuple[str, bool]] = []

            ok1 = ctrl.send_joint_target(
                joints_deg=None,
                gripper=320.0,
                wait_done=True,
                on_done=lambda ok: (results.append(("g1", ok)), done1.set()),
                action_id="act-001",
            )
            ok2 = ctrl.send_joint_target(
                joints_deg=None,
                gripper=640.0,
                wait_done=True,
                on_done=lambda ok: (results.append(("g2", ok)), done2.set()),
                action_id="act-002",
            )
            self.assertTrue(ok1 and ok2)
            self.assertTrue(done1.wait(timeout=2.0))
            self.assertTrue(done2.wait(timeout=2.0))
            self.assertEqual(results, [("g1", True), ("g2", True)])
            self.assertEqual([c["gripper_value"] for c in robot.set_state_calls], [320.0, 640.0])

            trace = ctrl.get_command_trace()
            aids = [item["action_id"] for item in trace if item["action_id"] is not None]
            self.assertIn("act-001", aids)
            self.assertIn("act-002", aids)
        finally:
            ctrl.disconnect(park_first=False)
            t.join(timeout=2.0)

    def test_02_queue_full_explicitly_rejects_new_without_evicting_accepted(self) -> None:
        ctrl = RealRobotController(self.safety, queue_maxsize=4)
        callbacks: List[tuple[int, bool]] = []
        for i in range(4):
            ok = ctrl.send_joint_target(
                joints_deg=None,
                gripper=float(100 + i),
                wait_done=True,
                on_done=lambda res, idx=i: callbacks.append((idx, res)),
            )
            self.assertTrue(ok)

        # 第 5 条必须显式拒绝，不静默丢弃前 4 条
        ok_extra = ctrl.send_joint_target(
            joints_deg=None,
            gripper=999.0,
            wait_done=True,
            on_done=lambda res: callbacks.append((99, res)),
        )
        self.assertFalse(ok_extra)
        self.assertEqual(ctrl.last_reject_reason, "queue_full")
        self.assertEqual(ctrl._cmd_queue.qsize(), 4)
        self.assertEqual(callbacks, [])

        # 取消后前 4 条均各收到唯一一次 False 回调，且被拒绝的第 5 条未入队也未触发回调
        cancelled = ctrl._cmd_queue.cancel_motion("test_drain")
        self.assertEqual(cancelled, 4)
        self.assertEqual(callbacks, [(0, False), (1, False), (2, False), (3, False)])
        self.assertEqual(ctrl._cmd_queue.qsize(), 0)

    def test_03_estop_and_shutdown_succeed_under_full_queue_and_block_old_commands(self) -> None:
        ctrl = RealRobotController(self.safety, queue_maxsize=4)
        robot = FakeSDKRobot()
        gate = threading.Event()  # 暂停工作线程，构造满队列
        t = _start_fake_worker(ctrl, robot, gate_evt=gate)
        try:
            seen: List[tuple[int, bool]] = []
            for i in range(4):
                self.assertTrue(
                    ctrl.send_joint_target(
                        joints_deg=None,
                        gripper=float(200 + i),
                        wait_done=True,
                        on_done=lambda ok, idx=i: seen.append((idx, ok)),
                    )
                )
            self.assertFalse(ctrl.send_joint_target(joints_deg=None, gripper=888.0))

            # 满队列下 estop 仍立即可用并清退全部 4 条待执行动作
            ctrl.estop()
            self.assertEqual(seen, [(0, False), (1, False), (2, False), (3, False)])

            # 放行工作线程：被取消的 4 条不得下发任何夹爪帧
            gate.set()
            ctrl.disconnect(park_first=False)
            t.join(timeout=2.0)
            self.assertFalse(t.is_alive())
            self.assertEqual(robot.set_state_calls, [])
        finally:
            gate.set()
            ctrl.disconnect(park_first=False)

    def test_04_missing_robot_disabled_sdk_false_and_exception_never_report_true(self) -> None:
        # 1) 无设备 (_robot=None) -> False
        ctrl_none = RealRobotController(self.safety)
        self.assertFalse(ctrl_none._send_latched_gripper_only(300.0, 20.0))
        t0 = _start_fake_worker(ctrl_none, None, enabled=True)
        try:
            ev = threading.Event()
            out: List[bool] = []
            ctrl_none.send_joint_target(
                joints_deg=None, gripper=300.0, wait_done=True, on_done=lambda ok: (out.append(ok), ev.set())
            )
            self.assertTrue(ev.wait(timeout=2.0))
            self.assertEqual(out, [False])
        finally:
            ctrl_none.disconnect(park_first=False)
            t0.join(timeout=2.0)

        # 2) SDK 返回 False 与抛异常均返回 False，且工作线程保持存活继续服务下一条
        ctrl = RealRobotController(self.safety)
        robot = FakeSDKRobot()
        t1 = _start_fake_worker(ctrl, robot, enabled=True)
        try:
            robot.return_value = False
            ev1 = threading.Event()
            out1: List[bool] = []
            ctrl.send_joint_target(
                joints_deg=None, gripper=300.0, wait_done=True, on_done=lambda ok: (out1.append(ok), ev1.set())
            )
            self.assertTrue(ev1.wait(timeout=2.0))
            self.assertEqual(out1, [False])

            robot.return_value = True
            robot.send_error = RuntimeError("serial io error")
            ev2 = threading.Event()
            out2: List[bool] = []
            ctrl.send_joint_target(
                joints_deg=None, gripper=310.0, wait_done=True, on_done=lambda ok: (out2.append(ok), ev2.set())
            )
            self.assertTrue(ev2.wait(timeout=2.0))
            self.assertEqual(out2, [False])

            # 恢复后下一条正常成功（工作线程未因异常退出）
            robot.send_error = None
            ev3 = threading.Event()
            out3: List[bool] = []
            ctrl.send_joint_target(
                joints_deg=None, gripper=320.0, wait_done=True, on_done=lambda ok: (out3.append(ok), ev3.set())
            )
            self.assertTrue(ev3.wait(timeout=2.0))
            self.assertEqual(out3, [True])
        finally:
            ctrl.disconnect(park_first=False)
            t1.join(timeout=2.0)

    def test_05_cancel_before_execute_never_dispatches_and_duplicate_cancel_single_cb(self) -> None:
        ctrl = RealRobotController(self.safety)
        robot = FakeSDKRobot()
        gate = threading.Event()
        t = _start_fake_worker(ctrl, robot, gate_evt=gate)
        try:
            cb_calls: List[bool] = []
            ctrl.send_joint_target(
                joints_deg=[0.0, -75.0, -65.0, 0.0, -40.0, 0.0],
                gripper=500.0,
                wait_done=True,
                on_done=lambda ok: cb_calls.append(ok),
            )
            # 重复取消：回调仅触发一次
            ctrl.cancel_motion()
            ctrl.cancel_motion()
            gate.set()
            # 再提交一条正常命令以确认队列已继续前进
            ev_ok = threading.Event()
            ok_list: List[bool] = []
            ctrl.send_joint_target(
                joints_deg=None, gripper=700.0, wait_done=True, on_done=lambda ok: (ok_list.append(ok), ev_ok.set())
            )
            self.assertTrue(ev_ok.wait(timeout=2.0))
            self.assertEqual(cb_calls, [False])
            self.assertEqual(ok_list, [True])
            # 仅第二条夹爪命令下发过，第一条被取消命令零下发
            self.assertEqual(len(robot.set_state_calls), 1)
            self.assertEqual(robot.set_state_calls[0]["gripper_value"], 700.0)
        finally:
            gate.set()
            ctrl.disconnect(park_first=False)
            t.join(timeout=2.0)

    def test_06_throwing_and_reentrant_callbacks_no_deadlock_no_dropped_notifications(self) -> None:
        ctrl = RealRobotController(self.safety)
        second_called = threading.Event()
        reentered = threading.Event()

        def _bad_cb(_ok: bool) -> None:
            raise RuntimeError("user callback boom")

        def _reentrant_cb(_ok: bool) -> None:
            # 回调内部重入调用 cancel_motion 与查询队列，验证绝不持锁死锁
            ctrl.cancel_motion()
            _ = ctrl.can_accept_command()
            reentered.set()
            second_called.set()

        ctrl.send_joint_target(joints_deg=None, gripper=100.0, wait_done=True, on_done=_bad_cb)
        ctrl.send_joint_target(joints_deg=None, gripper=200.0, wait_done=True, on_done=_reentrant_cb)

        # 一次性清退两条：第一条抛错不得阻断第二条，且第二条重入不死锁
        ctrl.cancel_motion()
        self.assertTrue(second_called.wait(timeout=1.0))
        self.assertTrue(reentered.is_set())

    def test_07_reconnect_never_replays_old_commands(self) -> None:
        ctrl = RealRobotController(self.safety)
        old_cb: List[bool] = []
        ctrl.send_joint_target(joints_deg=None, gripper=123.0, wait_done=True, on_done=lambda ok: old_cb.append(ok))
        ctrl.disconnect(park_first=False)
        self.assertEqual(old_cb, [False])
        # 断开后新提交被拒绝
        self.assertFalse(ctrl.send_joint_target(joints_deg=None, gripper=456.0))

        # 模拟重连复位：旧命令已清空，不会重放
        ctrl._cmd_queue.reset_for_connect()
        robot = FakeSDKRobot()
        t = _start_fake_worker(ctrl, robot)
        try:
            ev = threading.Event()
            ctrl.send_joint_target(joints_deg=None, gripper=777.0, wait_done=True, on_done=lambda _ok: ev.set())
            self.assertTrue(ev.wait(timeout=2.0))
            self.assertEqual([c["gripper_value"] for c in robot.set_state_calls], [777.0])
        finally:
            ctrl.disconnect(park_first=False)
            t.join(timeout=2.0)

    def test_08_adaptive_grasp_superseded_and_release_ownership(self) -> None:
        ctrl = RealRobotController(self.safety)
        robot = FakeSDKRobot()
        t = _start_fake_worker(ctrl, robot)
        try:
            ev1 = threading.Event()
            st1: List[Any] = []
            self.assertTrue(ctrl.start_adaptive_grasp(on_done=lambda s: (st1.append(s), ev1.set())))

            # 第二条抓取取代第一条：第一条等待方必须收到终态通知，不得挂死
            ev2 = threading.Event()
            st2: List[Any] = []
            self.assertTrue(ctrl.start_adaptive_grasp(on_done=lambda s: (st2.append(s), ev2.set())))
            self.assertTrue(ev1.wait(timeout=2.0))
            self.assertEqual(len(st1), 1)

            # 停止力控后第二条也收到通知
            ctrl.stop_adaptive_grasp()
            self.assertTrue(ev2.wait(timeout=2.0))
            self.assertEqual(len(st2), 1)

            # release_adaptive_grasp 绑定自身 on_done，即使原本处于 IDLE 也真正发帧后才通知
            ev_rel = threading.Event()
            rel_out: List[bool] = []
            self.assertTrue(
                ctrl.release_adaptive_grasp(g_open=950.0, on_done=lambda ok: (rel_out.append(ok), ev_rel.set()))
            )
            self.assertTrue(ev_rel.wait(timeout=2.0))
            self.assertEqual(rel_out, [True])
            self.assertGreaterEqual(len(robot.set_state_calls), 1)
        finally:
            ctrl.disconnect(park_first=False)
            t.join(timeout=2.0)

    def test_09_concurrent_race_stress_20_rounds(self) -> None:
        """20 轮并发入队/取消/急停竞态压测：零死锁、零双重回调、零遗留等待方。"""
        for round_idx in range(20):
            ctrl = RealRobotController(self.safety, queue_maxsize=8)
            robot = FakeSDKRobot()
            t = _start_fake_worker(ctrl, robot)
            try:
                counts_lock = threading.Lock()
                cb_counts: Dict[int, int] = {}
                accepted_ids: List[int] = []
                barrier = threading.Barrier(3)

                def _producer() -> None:
                    barrier.wait(timeout=2.0)
                    for k in range(10):
                        def _cb(_ok: bool, cid: int = k) -> None:
                            with counts_lock:
                                cb_counts[cid] = cb_counts.get(cid, 0) + 1
                        ok = ctrl.send_joint_target(joints_deg=None, gripper=float(300 + k), wait_done=True, on_done=_cb)
                        if ok:
                            with counts_lock:
                                accepted_ids.append(k)

                def _canceller() -> None:
                    barrier.wait(timeout=2.0)
                    ctrl.cancel_motion()
                    ctrl.estop()

                tp = threading.Thread(target=_producer, daemon=True)
                tc = threading.Thread(target=_canceller, daemon=True)
                tp.start()
                tc.start()
                barrier.wait(timeout=2.0)
                tp.join(timeout=2.0)
                tc.join(timeout=2.0)
            finally:
                ctrl.disconnect(park_first=False)
                t.join(timeout=2.0)

            self.assertFalse(t.is_alive(), f"round {round_idx} worker hung")
            for cid in accepted_ids:
                self.assertEqual(
                    cb_counts.get(cid, 0),
                    1,
                    f"round {round_idx} cmd {cid} callback count={cb_counts.get(cid, 0)}",
                )


def _attach_device_cache(ctrl, robot):
    """Keep the production cache reader and supply timestamped synthetic SDK data."""
    import numpy as np
    from types import SimpleNamespace

    class Device:
        @property
        def joint_state(self):
            return SimpleNamespace(angles=np.deg2rad(ctrl._telemetry.angles_deg),
                                   velocities=[0.] * 6, gripper=ctrl._telemetry.gripper,
                                   timestamp=ctrl._wall_clock())

    robot._device = Device()
    del ctrl.read_fast_cached_state  # Remove this fixture's None stub, not a class method.


def _fixed_axis_pose_fixture(base_deg):
    """No MuJoCo in the lifecycle suite. Accept only its fixed five axes and 0–5° J1 arc."""
    import numpy as np

    def evaluate(model, data, q_rad, bounds):
        q = np.rad2deg(q_rad)
        ok = (model is None and data is None and q.shape == (6,)
              and -1e-8 <= q[0] <= 5.0 + 1e-8
              and np.allclose(q[1:], base_deg[1:], rtol=0., atol=1e-8))
        return bool(ok), "" if ok else "outside lifecycle fixture", {}
    return evaluate


class TestProductionWorkerLoopRegressions(unittest.TestCase):
    """P0-03B 015 修订回归：直接驱动生产 `RealRobotController._worker_loop` 覆盖 B1–B5 全部边界。"""

    def _make_prod_ctrl(self):
        from types import SimpleNamespace
        from unittest.mock import Mock

        ctrl = RealRobotController(SafetyGuard.load())
        robot = Mock()
        robot.control_mode.value = "POS"
        robot.set_robot_state.return_value = True
        ctrl._ensure_fk = Mock()
        ctrl.safety.evaluate_pose_under_workspace = _fixed_axis_pose_fixture([0., -55., -55., 0., -45., 0.])
        ctrl.compute_gravity_torque_7 = Mock(return_value=[0.0] * 7)
        ctrl.read_fast_cached_state = Mock(return_value=None)
        ctrl._telemetry.gripper = 500.0
        return ctrl, robot, SimpleNamespace

    def _run_prod_loop(self, ctrl, robot, *, cycles: int = 3, on_tick2=None):
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from robot_core import alicia_controller as worker_mod

        ticks = 0

        def _poll(**_kw):
            nonlocal ticks
            ticks += 1
            if ticks == 2 and on_tick2 is not None:
                on_tick2()
            if ticks > cycles:
                ctrl._stop_evt.set()

        ctrl._poll_once = _poll
        if robot.control_mode.value == 'MIT':
            _attach_device_cache(ctrl, robot)
        clock = Mock()
        clock.perf_counter.side_effect = (i * 0.02 for i in range(10000))
        sdk = SimpleNamespace(create_robot=lambda **_kw: robot, MitParams=lambda **kw: kw)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}), patch.object(worker_mod, "time", clock):
            ctrl._worker_loop("fake", "fake")

    def test_b1_cancel_stops_releasing_but_preserves_holding(self) -> None:
        ctrl, robot, _ = self._make_prod_ctrl()
        ev_rel: List[bool] = []
        self.assertTrue(ctrl.release_adaptive_grasp(900.0, on_done=ev_rel.append))
        snap = []

        def _cancel():
            ctrl.cancel_motion()
            snap.append(robot.set_robot_state.call_count)

        self._run_prod_loop(ctrl, robot, cycles=5, on_tick2=_cancel)
        self.assertEqual(ev_rel, [False])
        sent_g = [c.kwargs["gripper_value"] for c in robot.set_robot_state.call_args_list]
        self.assertTrue(snap and sent_g)
        self.assertFalse(any(g > sent_g[snap[0] - 1] for g in sent_g[snap[0] :]), sent_g)

        # 对照：处于 HOLDING 持物态时，cancel_motion 不得清空 HOLDING 导致意外松爪
        ctrl2, _, _ = self._make_prod_ctrl()
        ctrl2._force_ctrl.state = "HOLDING"
        ctrl2.cancel_motion()
        self.assertEqual(ctrl2._force_ctrl.state, "HOLDING")

    def test_b1_stop_cancels_pending_grasp_without_harming_other_cmds_or_new_grasp(self) -> None:
        from unittest.mock import patch

        ctrl, robot, _ = self._make_prod_ctrl()
        old_cb: List[Any] = []
        other_cb: List[bool] = []
        new_cb: List[Any] = []
        self.assertTrue(ctrl.start_adaptive_grasp(on_done=old_cb.append))
        self.assertTrue(ctrl.send_joint_target(joints_deg=None, gripper=420.0, wait_done=False, on_done=other_cb.append))
        ctrl.stop_adaptive_grasp()
        # 停止后再提交的新抓取应被正常执行
        self.assertTrue(ctrl.start_adaptive_grasp(on_done=new_cb.append))

        with patch.object(ctrl._force_ctrl, "start_grasp", wraps=ctrl._force_ctrl.start_grasp) as spy_start:
            self._run_prod_loop(ctrl, robot, cycles=2)

        self.assertEqual(len(old_cb), 1)
        self.assertEqual(other_cb, [True])
        self.assertEqual(spy_start.call_count, 1)  # 仅新抓取执行，旧抓取零启动
        self.assertEqual(len(new_cb), 1)  # 退出时新抓取也获得唯一结算

    def test_b2_failed_or_raising_joint_target_never_corrupts_latched_target(self) -> None:
        ctrl, robot, _ = self._make_prod_ctrl()
        ctrl._robot = robot
        ctrl._telemetry.control_mode = "POS"
        ctrl._latched_target_deg = [0.0] * 6

        # Out-of-limit examples must fail before the SDK. Use legal targets for transport faults.
        for invalid in ([10.] * 6, [12.] * 6):
            self.assertFalse(ctrl._execute_firmware_move(invalid, None, 10., wait_done=False))
        robot.set_robot_state.assert_not_called()
        # 1) SDK 返回 False
        robot.set_robot_state.side_effect = [False, True]
        self.assertFalse(ctrl._execute_firmware_move([3., -55., -55., 0., -45., 0.], None, 10.0, wait_done=False))
        self.assertTrue(ctrl._send_latched_gripper_only(500.0, 10.0))
        self.assertEqual(robot.set_robot_state.call_args.kwargs["target_joints"], [0.0] * 6)

        # 2) SDK 抛出异常
        robot.set_robot_state.side_effect = [RuntimeError("tx fail"), True]
        with self.assertRaises(RuntimeError):
            ctrl._execute_firmware_move([4., -55., -55., 0., -45., 0.], None, 10.0, wait_done=False)
        self.assertTrue(ctrl._send_latched_gripper_only(520.0, 10.0))
        self.assertEqual(robot.set_robot_state.call_args.kwargs["target_joints"], [0.0] * 6)

    def test_b2_and_b3_prod_joint_timeout_and_release_failures(self) -> None:
        from unittest.mock import Mock, patch

        # 关节内部超时返回 False
        ctrl, robot, SimpleNamespace = self._make_prod_ctrl()
        ctrl._telemetry.angles_deg = [0.0] * 6
        ctrl.safety = Mock(wraps=ctrl.safety, soft_min_deg=[-90.0] * 6, soft_max_deg=[90.0] * 6, real_max_speed=50.0)
        ctrl.safety.check_fk_pose_safety.return_value = SimpleNamespace(blocked=False, clamped_joints_deg=None)
        ev_j: List[bool] = []
        ctrl.send_joint_target([10.0] * 6, on_done=ev_j.append)
        self._run_prod_loop(ctrl, robot, cycles=250)
        self.assertEqual(ev_j, [False])

        # 释放 SDK 返回 False -> 立即回调 [False]
        ctrl2, robot2, _ = self._make_prod_ctrl()
        robot2.set_robot_state.return_value = False
        ev_r1: List[bool] = []
        ctrl2.release_adaptive_grasp(506.0, on_done=ev_r1.append)
        self._run_prod_loop(ctrl2, robot2, cycles=3)
        self.assertEqual(ev_r1, [False])

        # 释放 SDK 抛异常 -> 退出清理前已回调 [False]
        ctrl3, robot3, _ = self._make_prod_ctrl()
        robot3.set_robot_state.side_effect = RuntimeError("release io err")
        ev_r2: List[bool] = []
        before_exit: List[bool] = []
        orig_fail = ctrl3._cmd_queue.fail_all_pending

        def _spy_fail(*a, **kw):
            before_exit.extend(ev_r2)
            return orig_fail(*a, **kw)

        ctrl3.release_adaptive_grasp(506.0, on_done=ev_r2.append)
        with patch.object(ctrl3._cmd_queue, "fail_all_pending", _spy_fail):
            self._run_prod_loop(ctrl3, robot3, cycles=3)
        self.assertEqual(before_exit, [False])

    def test_b5_worker_init_failure_post_create_and_clean_reconnect(self) -> None:
        from types import SimpleNamespace
        from unittest.mock import Mock, patch

        ctrl, robot, _ = self._make_prod_ctrl()
        # 模拟 create_robot 成功后，初始化阶段 _poll_once 抛错
        ctrl._poll_once = Mock(side_effect=RuntimeError("poll init err"))
        ev_init: List[bool] = []
        self.assertTrue(ctrl.send_joint_target(gripper=450.0, on_done=ev_init.append))
        sdk = SimpleNamespace(create_robot=lambda **_kw: robot, MitParams=lambda **kw: kw)
        with patch.dict(sys.modules, {"alicia_m_sdk": sdk}):
            ctrl._worker_loop("fake", "fake")
        self.assertTrue(ctrl._cmd_queue.empty())
        self.assertEqual(ev_init, [False])
        robot.disconnect.assert_called_once()
        # 初始化失败后入口已关闭，重连复位后可重新受理新命令且不重放旧命令
        self.assertFalse(ctrl.send_joint_target(gripper=460.0))
        ctrl._cmd_queue.reset_for_connect()
        self.assertTrue(ctrl.send_joint_target(gripper=470.0))

    def test_r1_reentrant_cancel_in_superseded_callback_aborts_next_cmd(self) -> None:
        # 场景 A：旧抓取结束回调内触发 cancel_motion -> 已出队的 release 零发帧并回调 [False]
        ctrl, robot, _ = self._make_prod_ctrl()
        sent_g: List[float] = []

        def _rec_send(**kw):
            sent_g.append(float(kw["gripper_value"]))
            return True

        robot.set_robot_state.side_effect = _rec_send
        ev_rel: List[bool] = []
        ctrl.start_adaptive_grasp(on_done=lambda _st: ctrl.cancel_motion())
        ctrl.release_adaptive_grasp(506.0, on_done=ev_rel.append)
        self._run_prod_loop(ctrl, robot, cycles=2)
        self.assertEqual(sent_g, [])
        self.assertEqual(ev_rel, [False])

        # 场景 B：旧释放结束回调内触发 cancel_motion -> 手动夹爪接管零发帧并回调 [False]
        ctrl2, robot2, _ = self._make_prod_ctrl()
        sent_g2: List[float] = []

        def _rec_send2(**kw):
            sent_g2.append(float(kw["gripper_value"]))
            return True

        robot2.set_robot_state.side_effect = _rec_send2
        ev_manual: List[bool] = []
        ctrl2.release_adaptive_grasp(900.0, on_done=lambda _ok: ctrl2.cancel_motion())
        ctrl2.send_joint_target(gripper=400.0, wait_done=False, on_done=ev_manual.append)
        self._run_prod_loop(ctrl2, robot2, cycles=2)
        self.assertEqual(sent_g2, [])
        self.assertEqual(ev_manual, [False])

    def test_r2_manual_gripper_takeover_settles_active_release_before_worker_exit(self) -> None:
        from unittest.mock import patch

        ctrl, robot, _ = self._make_prod_ctrl()
        ev_rel: List[bool] = []
        ev_manual: List[bool] = []
        before_exit: List[bool] = []
        orig_fail = ctrl._cmd_queue.fail_all_pending

        def _spy_fail(*a, **kw):
            before_exit.extend(ev_rel)
            return orig_fail(*a, **kw)

        ctrl.release_adaptive_grasp(900.0, on_done=ev_rel.append)
        ctrl.send_joint_target(gripper=400.0, wait_done=False, on_done=ev_manual.append)
        with patch.object(ctrl._cmd_queue, "fail_all_pending", _spy_fail):
            self._run_prod_loop(ctrl, robot, cycles=2)

        self.assertEqual(before_exit, [False])
        self.assertEqual(ev_rel, [False])
        self.assertEqual(ev_manual, [True])

    def test_r3_stream_path_gripper_end_and_final_hold_rejection_fail_path(self) -> None:
        from unittest.mock import Mock, patch
        from robot_core import alicia_controller as worker_mod

        def _run_stream(gripper_end: Optional[float], accept_end: bool) -> List[bool]:
            ctrl, robot, _ = self._make_prod_ctrl()
            ctrl._telemetry.angles_deg = [0.0, -55.0, -55.0, 0.0, -45.0, 0.0]
            robot.control_mode.value = "MIT"
            robot.send_mit_command = Mock(return_value=True)
            robot.set_robot_state.side_effect = lambda **kw: accept_end
            ctrl.compute_full_feedforward_torque_7 = Mock(return_value=[0.0] * 7)
            ev: List[bool] = []
            ctrl.stream_joint_path(
                [[3.0, -55.0, -55.0, 0.0, -45.0, 0.0]],
                gripper_end=gripper_end,
                speed=50.0,
                on_done=ev.append,
            )
            with patch.object(worker_mod, "precise_wait_until"):
                self._run_prod_loop(ctrl, robot, cycles=2)
            self.assertGreater(robot.send_mit_command.call_count, 0)
            return ev

        self.assertEqual(_run_stream(650.0, False), [False])
        self.assertEqual(_run_stream(650.0, True), [True])
        self.assertEqual(_run_stream(None, False), [False])

    def test_r1_019_combined_takeover_short_path_and_holding_protection(self) -> None:
        from unittest.mock import Mock

        q = [0.0, -55.0, -55.0, 0.0, -45.0, 0.0]

        # 场景 A：普通固件小步进组合 move_target(joints_deg + gripper) 接管活跃释放 -> 仅发 400.0，旧释放 [False]，新动作 [True]
        ctrl, robot, SimpleNamespace = self._make_prod_ctrl()
        ctrl._telemetry.angles_deg = list(q)
        ctrl.safety = Mock(
            wraps=ctrl.safety,
            soft_min_deg=ctrl.safety.soft_min_deg,
            soft_max_deg=ctrl.safety.soft_max_deg,
            real_max_speed=ctrl.safety.real_max_speed,
        )
        ctrl.safety.check_fk_pose_safety.return_value = SimpleNamespace(blocked=False, clamped_joints_deg=None)
        old_a: List[bool] = []
        new_a: List[bool] = []
        ctrl.release_adaptive_grasp(900.0, on_done=old_a.append)
        ctrl.send_joint_target(joints_deg=q, gripper=400.0, on_done=new_a.append)
        self._run_prod_loop(ctrl, robot, cycles=15)
        targets_a = [c.kwargs["gripper_value"] for c in robot.set_robot_state.call_args_list]
        self.assertEqual((targets_a, old_a, new_a), ([400.0], [False], [True]))

        # 场景 B：MIT 短路径 (total_deg < 0.35) 带 gripper_end=400.0 接管活跃释放 -> 仅发 400.0，旧释放 [False]，新动作 [True]
        ctrl_b, robot_b, _ = self._make_prod_ctrl()
        ctrl_b._telemetry.angles_deg = list(q)
        robot_b.control_mode.value = "MIT"
        robot_b.send_mit_command = Mock(return_value=True)
        old_b: List[bool] = []
        new_b: List[bool] = []
        ctrl_b.release_adaptive_grasp(900.0, on_done=old_b.append)
        ctrl_b.stream_joint_path([q], gripper_end=400.0, speed=30.0, on_done=new_b.append)
        self._run_prod_loop(ctrl_b, robot_b, cycles=10)
        targets_b = [c.kwargs["gripper_value"] for c in robot_b.set_robot_state.call_args_list]
        self.assertEqual((targets_b, old_b, new_b), ([400.0], [False], [True]))

        # 场景 C：前置安全校验拒绝 (blocked=True) 不得意外打断活跃 HOLDING 力控
        from studio.drivers.real_robot_worker import TactileFeatures

        valid_tactile = lambda: TactileFeatures(
            valid=True,
            left_force_mn=350.0,
            right_force_mn=350.0,
            effective_force_mn=350.0,
            peak_taxel_mn=120.0,
            active_taxels=8,
            connected_left=True,
            connected_right=True,
        )
        ctrl_c, robot_c, _ = self._make_prod_ctrl()
        ctrl_c._telemetry.angles_deg = list(q)
        ctrl_c.attach_tactile_source(valid_tactile)
        ctrl_c._force_ctrl.state = "HOLDING"
        ctrl_c._force_ctrl.g_cmd = 500.0
        ctrl_c.safety = Mock(
            wraps=ctrl_c.safety,
            soft_min_deg=ctrl_c.safety.soft_min_deg,
            soft_max_deg=ctrl_c.safety.soft_max_deg,
            real_max_speed=ctrl_c.safety.real_max_speed,
        )
        ctrl_c.safety.evaluate_pose_under_workspace.return_value = (False, "synthetic fence rejection", {})
        ev_c: List[bool] = []
        state_at_cb_c: List[str] = []
        ctrl_c.send_joint_target(
            joints_deg=q,
            gripper=400.0,
            on_done=lambda ok: (ev_c.append(ok), state_at_cb_c.append(ctrl_c._force_ctrl.state)),
        )
        self._run_prod_loop(ctrl_c, robot_c, cycles=3)
        self.assertEqual(ev_c, [False])
        ctrl_c.safety.evaluate_pose_under_workspace.assert_called_once()
        self.assertEqual(state_at_cb_c, ["HOLDING"])
        self.assertEqual(ctrl_c._force_ctrl.state, "HOLDING")

        # 场景 D：纯关节运动 (gripper=None) 保留 HOLDING 持物态
        ctrl_d, robot_d, _ = self._make_prod_ctrl()
        ctrl_d._telemetry.angles_deg = list(q)
        ctrl_d.attach_tactile_source(valid_tactile)
        ctrl_d._force_ctrl.state = "HOLDING"
        ctrl_d._force_ctrl.g_cmd = 500.0
        ctrl_d.safety = Mock(
            wraps=ctrl_d.safety,
            soft_min_deg=ctrl_d.safety.soft_min_deg,
            soft_max_deg=ctrl_d.safety.soft_max_deg,
            real_max_speed=ctrl_d.safety.real_max_speed,
        )
        ctrl_d.safety.check_fk_pose_safety.return_value = SimpleNamespace(blocked=False, clamped_joints_deg=None)
        ev_d: List[bool] = []
        state_at_cb_d: List[str] = []
        ctrl_d.send_joint_target(
            joints_deg=q,
            gripper=None,
            on_done=lambda ok: (ev_d.append(ok), state_at_cb_d.append(ctrl_d._force_ctrl.state)),
        )
        self._run_prod_loop(ctrl_d, robot_d, cycles=3)
        self.assertEqual(ev_d, [True])
        self.assertEqual(state_at_cb_d, ["HOLDING"])
        self.assertEqual(ctrl_d._force_ctrl.state, "HOLDING")

    def test_r2_019_cancel_during_prepare_read_aborts_release_and_grasp(self) -> None:
        # 场景 A：释放读状态期间 cancel_motion -> 零发帧、[False]、无残留活动状态
        ctrl, robot, _ = self._make_prod_ctrl()
        entered_a, resume_a = threading.Event(), threading.Event()
        ev_a: List[bool] = []

        def _read_a():
            if not entered_a.is_set():
                entered_a.set()
                resume_a.wait(3.0)
            return None

        def _peer_a():
            if entered_a.wait(3.0):
                ctrl.cancel_motion()
            resume_a.set()

        ctrl.read_fast_cached_state.side_effect = _read_a
        ctrl.release_adaptive_grasp(506.0, on_done=ev_a.append)
        t_a = threading.Thread(target=_peer_a, daemon=True)
        t_a.start()
        try:
            self._run_prod_loop(ctrl, robot, cycles=4)
        finally:
            resume_a.set()
            t_a.join(3.0)
        self.assertEqual(robot.set_robot_state.call_count, 0)
        self.assertEqual(ev_a, [False])
        self.assertFalse(ctrl._force_ctrl.is_active)
        self.assertIsNone(ctrl._active_release_cmd)

        # 场景 B：抓取读状态期间 cancel_motion -> 零发帧、单次 SAFETY_STOP、无残留活动状态
        ctrl_b, robot_b, _ = self._make_prod_ctrl()
        entered_b, resume_b = threading.Event(), threading.Event()
        ev_b: List[Any] = []

        def _read_b():
            if not entered_b.is_set():
                entered_b.set()
                resume_b.wait(3.0)
            return None

        def _peer_b():
            if entered_b.wait(3.0):
                ctrl_b.cancel_motion()
            resume_b.set()

        ctrl_b.read_fast_cached_state.side_effect = _read_b
        ctrl_b.start_adaptive_grasp(on_done=ev_b.append)
        t_b = threading.Thread(target=_peer_b, daemon=True)
        t_b.start()
        try:
            self._run_prod_loop(ctrl_b, robot_b, cycles=4)
        finally:
            resume_b.set()
            t_b.join(3.0)
        self.assertEqual(robot_b.set_robot_state.call_count, 0)
        self.assertEqual(len(ev_b), 1)
        self.assertEqual(ev_b[0].state, "SAFETY_STOP")
        self.assertFalse(ctrl_b._force_ctrl.is_active)
        self.assertIsNone(ctrl_b._active_force_cmd)

        # 场景 C：抓取读状态期间 stop_adaptive_grasp -> 零发帧、单次 SAFETY_STOP、无残留活动状态
        ctrl_c, robot_c, _ = self._make_prod_ctrl()
        entered_c, resume_c = threading.Event(), threading.Event()
        ev_c: List[Any] = []

        def _read_c():
            if not entered_c.is_set():
                entered_c.set()
                resume_c.wait(3.0)
            return None

        def _peer_c():
            if entered_c.wait(3.0):
                ctrl_c.stop_adaptive_grasp()
            resume_c.set()

        ctrl_c.read_fast_cached_state.side_effect = _read_c
        ctrl_c.start_adaptive_grasp(on_done=ev_c.append)
        t_c = threading.Thread(target=_peer_c, daemon=True)
        t_c.start()
        try:
            self._run_prod_loop(ctrl_c, robot_c, cycles=4)
        finally:
            resume_c.set()
            t_c.join(3.0)
        self.assertEqual(robot_c.set_robot_state.call_count, 0)
        self.assertEqual(len(ev_c), 1)
        self.assertEqual(ev_c[0].state, "SAFETY_STOP")
        self.assertFalse(ctrl_c._force_ctrl.is_active)
        self.assertIsNone(ctrl_c._active_force_cmd)


if __name__ == "__main__":
    unittest.main(verbosity=2)
