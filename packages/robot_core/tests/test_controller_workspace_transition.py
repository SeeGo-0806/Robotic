"""R06-B2 deterministic offline tests for RealRobotController workspace transitions.

Uses fake alicia_m_sdk, frozen p2044_before model, Event/Barrier, controllable clocks,
and bounded waits. No hardware, serial, camera, tactile, or native SDK I/O.
"""
from __future__ import annotations

import json
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

from shared.env_guard import require_env

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = ROOT / "runtime_logs" / "p2044_before"
READY_DEG = [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]
READY_RAD = np.deg2rad(READY_DEG)
VIOLATE_018_RAD = np.array([
    -1.9035886784855647, -2.7025540359727875, -0.21174556480069517,
    2.439147677192987, 1.1624549694853723, -1.4863074170932864,
])


class _FakeMitParams:
    def __init__(self, pos_ref=0.0, vel_ref=0.0, t_ref=0.0, kp=0.0, kd=0.0):
        self.pos_ref = float(pos_ref)
        self.vel_ref = float(vel_ref)
        self.t_ref = float(t_ref)
        self.kp = float(kp)
        self.kd = float(kd)


class _FakeJointState:
    def __init__(self, angles_rad, vels_rad=None, gripper=1000.0, timestamp=100.0):
        self.angles = angles_rad
        self.velocities = vels_rad if vels_rad is not None else [0.0] * 6
        self.torques = [0.0] * 6
        self.kps = [150.0] * 7
        self.kds = [2.0] * 7
        self.temperatures = [30.0] * 7
        self.gripper = float(gripper)
        self.timestamp = float(timestamp) if isinstance(timestamp, (int, float)) and not isinstance(timestamp, bool) else timestamp


class _FakeRobot:
    def __init__(self, angles_rad, clock_fn, *, on_mit_send=None, on_set_state=None, on_poll=None):
        self._lock = threading.Lock()
        self.angles_rad = list(angles_rad)
        self.vels_rad = [0.0] * 6
        self.gripper = 1000.0
        self.clock_fn = clock_fn
        self.on_mit_send = on_mit_send
        self.on_set_state = on_set_state
        self.on_poll = on_poll
        self.mit_frames = []
        self.state_frames = []
        self.poll_count = 0
        self.control_mode = NS(value="mit")
        self.disconnected = False
        self.auto_advance_ts = False
        self.override_state = None
        self.use_override_once = False

    def get_robot_state(self, kind="all"):
        if kind == "version":
            return NS(serial_number="FAKE-B2", hardware_version="1.2", firmware_version="108")
        with self._lock:
            self.poll_count += 1
            if self.override_state is not None:
                st = self.override_state
                if self.use_override_once:
                    self.override_state = None
                return st
            if self.on_poll is not None:
                custom = self.on_poll(self.poll_count)
                if custom is not None:
                    return custom
            ts = self.clock_fn()
            if self.auto_advance_ts:
                ts = ts + self.poll_count * 0.001
            return _FakeJointState(list(self.angles_rad), list(self.vels_rad), self.gripper, timestamp=ts)

    def get_pose(self):
        return {"position": np.array([0.28, 0.0, 0.14]), "euler_xyz": np.zeros(3)}

    def initialize_mit_gains(self, **kw):
        return True

    def send_mit_command(self, params):
        with self._lock:
            self.mit_frames.append([float(p.pos_ref) for p in params])
            count = len(self.mit_frames)
        if self.on_mit_send is not None:
            return self.on_mit_send(count, params)
        return True

    def set_robot_state(self, **kw):
        with self._lock:
            self.state_frames.append(dict(kw))
            count = len(self.state_frames)
        if self.on_set_state is not None:
            return self.on_set_state(count, kw)
        return True

    def disconnect(self):
        self.disconnected = True


def _load_fixture():
    import mujoco

    model = mujoco.MjModel.from_binary_path(str(FIXTURE / "model.mjb"))
    data = mujoco.MjData(model)
    data.qpos[:] = np.load(FIXTURE / "qpos.npy", allow_pickle=False)
    guard_cfg = json.loads((FIXTURE / "guard.json").read_bytes())
    return model, data, guard_cfg


class ControllerWorkspaceTransitionTests(unittest.TestCase):
    def setUp(self):
        require_env("msdk", task_name="R06-B2 controller workspace transition")
        self._prev_sdk = sys.modules.get("alicia_m_sdk")
        sys.modules["alicia_m_sdk"] = NS(MitParams=_FakeMitParams)
        self.model, self.data, self.guard_cfg = _load_fixture()
        self.clock = {"wall": 100.0, "mono": 10.0}

    def tearDown(self):
        if self._prev_sdk is None:
            sys.modules.pop("alicia_m_sdk", None)
        else:
            sys.modules["alicia_m_sdk"] = self._prev_sdk

    def _make_ctrl(self, start_rad=READY_RAD, *, queue_maxsize=64, table_z=0.0,
                   connected=True, mode="MIT", on_mit_send=None, on_set_state=None, on_poll=None):
        from robot_core.alicia_controller import RealRobotController
        from robot_core.safety_guard import SafetyGuard

        guard = SafetyGuard(self.guard_cfg, table_z_m=table_z)
        fake = _FakeRobot(
            start_rad, lambda: self.clock["wall"],
            on_mit_send=on_mit_send, on_set_state=on_set_state, on_poll=on_poll,
        )
        fake.control_mode = NS(value=mode.lower())
        ctrl = RealRobotController(
            guard,
            queue_maxsize=queue_maxsize,
            scene_factory=lambda: (self.model, self.data),
            wall_clock=lambda: self.clock["wall"],
            mono_clock=lambda: self.clock["mono"],
        )
        ctrl._ensure_fk()
        ctrl._robot = fake
        ctrl._telemetry.connected = connected
        ctrl._telemetry.enabled = True
        ctrl._telemetry.control_mode = mode.upper()
        ctrl._latched_target_deg = list(np.rad2deg(start_rad))
        ctrl._telemetry.angles_deg = list(np.rad2deg(start_rad))
        ctrl._telemetry.target_angles_deg = list(np.rad2deg(start_rad))
        return ctrl, guard, fake

    def _advance_clock(self, dt=0.02):
        self.clock["wall"] += dt
        self.clock["mono"] += dt

    def test_idle_switch_connected_and_disconnected(self):
        # Disconnected: validates & commits bounds, keeps motion_enabled=False
        ctrl_off, guard_off, fake_off = self._make_ctrl(connected=False)
        res_off = ctrl_off.switch_workspace("tray", "Tray", -0.3, 0.4, -0.3, 0.3, 0.05)
        self.assertTrue(res_off.ok)
        self.assertEqual(res_off.state, "DISCONNECTED")
        self.assertTrue(res_off.bounds_committed)
        self.assertFalse(res_off.motion_enabled)
        self.assertFalse(res_off.physical_stop_confirmed)
        self.assertEqual(guard_off.table_z_m, 0.05)
        self.assertEqual(fake_off.mit_frames, [])
        self.assertEqual(fake_off.state_frames, [])

        # Connected idle: needs fresh post-switch feedback, resets latched target to measured
        ctrl, guard, fake = self._make_ctrl(connected=True)
        self._advance_clock(0.02)
        res = ctrl.switch_workspace("tray", "Tray", -0.3, 0.4, -0.3, 0.3, 0.05, feedback_timeout_s=0.3)
        self.assertTrue(res.ok, res.reason)
        self.assertEqual(res.state, "ACTIVE")
        self.assertTrue(res.cancel_confirmed)
        self.assertFalse(res.physical_stop_confirmed)
        self.assertTrue(res.bounds_committed)
        self.assertTrue(res.motion_enabled)
        self.assertEqual(guard.table_z_m, 0.05)
        self.assertEqual(fake.mit_frames, [])
        self.assertEqual(fake.state_frames, [])

    def test_full_queue_switch_and_high_priority_estop(self):
        ctrl, guard, fake = self._make_ctrl(queue_maxsize=2)
        cbs = []
        self.assertTrue(ctrl.send_joint_target(READY_DEG, on_done=lambda ok: cbs.append(("a", ok))))
        self.assertTrue(ctrl.stream_joint_path([[0.0] * 6], on_done=lambda ok: cbs.append(("b", ok))))
        self.assertFalse(ctrl.send_joint_target(READY_DEG))
        self.assertEqual(ctrl.last_reject_reason, "queue_full")

        self._advance_clock(0.02)
        res = ctrl.switch_workspace("ws_a", "A", -0.4, 0.5, -0.4, 0.4, 0.02)
        self.assertTrue(res.ok, res.reason)
        self.assertEqual(cbs, [("a", False), ("b", False)])
        self.assertEqual(ctrl._cmd_queue.qsize(), 0)
        self.assertEqual(res.details["cancelled_queued"], 2)

        # Fill queue again and verify high-priority estop still enqueues and cancels
        self.assertTrue(ctrl.send_joint_target(READY_DEG, on_done=lambda ok: cbs.append(("c", ok))))
        self.assertTrue(ctrl.send_joint_target(READY_DEG, on_done=lambda ok: cbs.append(("d", ok))))
        self.assertFalse(ctrl.send_joint_target(READY_DEG))
        ctrl.estop()
        self.assertEqual(cbs[2:], [("c", False), ("d", False)])
        self.assertEqual(ctrl._cmd_queue.control_qsize(), 1)
        self.assertEqual(fake.mit_frames, [])

    def test_dequeued_and_before_first_frame_cancel(self):
        ctrl, guard, fake = self._make_ctrl()
        cbs = []
        ok, cmd = ctrl._cmd_queue.enqueue_normal("stream_path", {"q_path_deg": [[0.0] * 6]}, on_done=cbs.append)
        self.assertTrue(ok)
        popped = ctrl._cmd_queue.pop_next()
        self.assertIs(popped, cmd)

        # Switch happens AFTER dequeue and BEFORE _execute_stream_path sends frame 1
        self._advance_clock(0.02)
        res = ctrl.switch_workspace("ws_b", "B", -0.4, 0.5, -0.4, 0.4, 0.02)
        self.assertTrue(res.ok)
        sent = ctrl._execute_stream_path([[0.0] * 6], None, 30.0, cmd=popped)
        ctrl._cmd_queue.complete_command(popped, sent, succeeded=sent)
        self.assertFalse(sent)
        self.assertEqual(fake.mit_frames, [])
        self.assertEqual(fake.state_frames, [])
        self.assertEqual(cbs, [False])

    def test_mit_streaming_both_b1_counterexamples(self):
        # B1 Case 1: pose already violates new raised table 0.18 m
        end1 = VIOLATE_018_RAD.copy(); end1[0] += 0.25
        for label, start_r, path_d, tz, expect_ok, expect_state, expect_code in [
            ("violate_now", VIOLATE_018_RAD, [np.rad2deg(end1).tolist()], 0.18, False, "FAULT", "POSE_VIOLATION"),
            ("safe_now_collide_later", READY_RAD, [[0.0] * 6], 0.19085603742848253, True, "ACTIVE", "NONE"),
        ]:
            with self.subTest(label=label):
                first_evt = threading.Event()
                release_evt = threading.Event()

                def on_mit(cnt, _p):
                    if cnt == 1:
                        first_evt.set()
                        release_evt.wait(timeout=2.0)

                ctrl, guard, fake = self._make_ctrl(start_rad=start_r, on_mit_send=on_mit)
                cbs = []
                ok, cmd = ctrl._cmd_queue.enqueue_normal("stream_path", {"q_path_deg": path_d}, on_done=cbs.append)
                self.assertTrue(ok)

                def run_stream():
                    r = ctrl._execute_stream_path(path_d, None, 30.0, cmd=cmd)
                    ctrl._cmd_queue.complete_command(cmd, r, succeeded=r)

                wt = threading.Thread(target=run_stream, daemon=True)
                wt.start()
                self.assertTrue(first_evt.wait(timeout=2.0))
                self._advance_clock(0.02)

                sr_holder = []
                st = threading.Thread(
                    target=lambda: sr_holder.append(
                        ctrl.switch_workspace(label, label, -0.42, 0.54, -0.46, 0.46, tz,
                                              cancel_timeout_s=1.0, feedback_timeout_s=0.4)
                    ),
                    daemon=True,
                )
                st.start()
                # Ensure switch entered switching/blocked state before releasing frame 1
                deadline = time.monotonic() + 1.0
                while ctrl.workspace_state != "SWITCHING" and time.monotonic() < deadline:
                    time.sleep(0.002)
                release_evt.set()
                wt.join(timeout=2.0)
                st.join(timeout=2.0)

                self.assertEqual(len(fake.mit_frames), 1)
                self.assertEqual(cbs, [False])
                sr = sr_holder[0]
                self.assertEqual(sr.ok, expect_ok)
                self.assertEqual(sr.state, expect_state)
                self.assertEqual(sr.error_code, expect_code)
                self.assertTrue(sr.bounds_committed)
                self.assertTrue(sr.cancel_confirmed)
                self.assertFalse(sr.physical_stop_confirmed)
                self.assertEqual(guard.table_z_m, tz)
                self.assertEqual(ctrl.can_accept_command(), expect_ok)

    def test_pos_blocking_send_cancel_timeout_and_no_false_confirm(self):
        entered = threading.Event()
        release = threading.Event()

        def on_state(cnt, _kw):
            entered.set()
            release.wait(timeout=2.0)
            return True

        ctrl, guard, fake = self._make_ctrl(mode="PV", on_set_state=on_state)
        cbs = []
        ok, cmd = ctrl._cmd_queue.enqueue_normal("move_target", {"joints_deg": [0.0] * 6}, on_done=cbs.append)
        self.assertTrue(ok)

        def run_pos():
            r = ctrl._execute_firmware_move([0.0] * 6, None, 20.0, wait_done=False, cmd=cmd)
            ctrl._cmd_queue.complete_command(cmd, r, succeeded=r)

        wt = threading.Thread(target=run_pos, daemon=True)
        wt.start()
        self.assertTrue(entered.wait(timeout=2.0))

        # Switch while POS SDK call is blocked -> MUST return CANCEL_TIMEOUT without committing bounds
        self._advance_clock(0.02)
        sr = ctrl.switch_workspace("new_ws", "New", -0.4, 0.5, -0.4, 0.4, 0.08, cancel_timeout_s=0.08)
        self.assertFalse(sr.ok)
        self.assertEqual(sr.error_code, "CANCEL_TIMEOUT")
        self.assertFalse(sr.cancel_confirmed)
        self.assertFalse(sr.physical_stop_confirmed)
        self.assertFalse(sr.bounds_committed)
        self.assertFalse(sr.motion_enabled)
        self.assertEqual(guard.table_z_m, 0.0)
        self.assertFalse(ctrl.can_accept_command())

        release.set()
        wt.join(timeout=2.0)
        # Late SDK return True must NOT produce a success callback or overwrite latched target!
        self.assertEqual(cbs, [False])
        self.assertEqual(ctrl.get_latched_target_deg(), READY_DEG)

    def test_last_frame_and_completion_callback_switch(self):
        # Switch fires between last frame and terminal settlement -> callback MUST be False once
        ctrl, guard, fake = self._make_ctrl()
        cbs = []
        ok, cmd = ctrl._cmd_queue.enqueue_normal("stream_path", {"q_path_deg": [READY_DEG]}, on_done=cbs.append)
        self.assertTrue(ok)
        # Simulate send returned True, then switch arrives before complete_command
        fake.send_mit_command([_FakeMitParams(pos_ref=x) for x in list(READY_RAD) + [1000.0]])
        self._advance_clock(0.02)
        sr = ctrl.switch_workspace("ws_last", "Last", -0.4, 0.5, -0.4, 0.4, 0.02)
        self.assertTrue(sr.ok)
        settled = ctrl._cmd_queue.complete_command(cmd, True, succeeded=True)
        dup = ctrl._cmd_queue.complete_command(cmd, True, succeeded=True)
        self.assertFalse(settled)
        self.assertFalse(dup)
        self.assertEqual(cbs, [False])

    def test_callback_reentrancy_and_duplicate_callback(self):
        ctrl, guard, fake = self._make_ctrl()
        events = []

        def reentrant_cb(ok):
            events.append(("cb", ok))
            # Reentrant cancel + switch + estop must never deadlock
            self.assertTrue(ctrl.cancel_motion(timeout_s=0.2))
            self._advance_clock(0.02)
            sr = ctrl.switch_workspace("ws_re", "RE", -0.4, 0.5, -0.4, 0.4, 0.02, cancel_timeout_s=0.2)
            events.append(("switch", sr.ok, sr.error_code))

        ok, cmd = ctrl._cmd_queue.enqueue_normal("move_target", {"joints_deg": READY_DEG}, on_done=reentrant_cb)
        self.assertTrue(ok)
        # Complete once, then try duplicate settlement
        ctrl._cmd_queue.complete_command(cmd, False, succeeded=False)
        ctrl._cmd_queue.complete_command(cmd, True, succeeded=True)
        self.assertEqual(sum(1 for e in events if e[0] == "cb"), 1)
        self.assertTrue(any(e[0] == "switch" and e[1] is True for e in events))

    def test_consecutive_abc_switches_and_stale_gen(self):
        ctrl, guard, fake = self._make_ctrl()
        g0 = ctrl.workspace_gen
        for name, tz in [("A", 0.01), ("B", 0.03), ("C", 0.05)]:
            self._advance_clock(0.02)
            sr = ctrl.switch_workspace(name, name, -0.4, 0.5, -0.4, 0.4, tz)
            self.assertTrue(sr.ok, sr.reason)
            self.assertEqual(guard.table_z_m, tz)
            self.assertGreater(ctrl.workspace_gen, g0)
            g0 = ctrl.workspace_gen
        # Old gen rejected; current gen accepted
        self.assertFalse(ctrl.stream_joint_path([READY_DEG], workspace_gen=0))
        self.assertEqual(ctrl.last_reject_reason, "workspace_gen_mismatch")
        self.assertTrue(ctrl.stream_joint_path([READY_DEG], workspace_gen=ctrl.workspace_gen))

    def test_feedback_validation_matrix_rejects_bad_samples(self):
        bad_cases = [
            ("missing_no_prior", False, 0.02, None, "FEEDBACK_MISSING"),
            ("missing_after_prior", True, 0.02, None, "FEEDBACK_NOT_NEW"),
            ("missing_ts", True, 0.02, _FakeJointState(READY_RAD, timestamp=None), "FEEDBACK_TIMESTAMP_MISSING"),
            ("zero_ts", True, 0.02, _FakeJointState(READY_RAD, timestamp=0.0), "FEEDBACK_TIMESTAMP_MISSING"),
            ("repeated_ts", True, 0.02, _FakeJointState(READY_RAD, timestamp=100.0), "FEEDBACK_REPEATED"),
            ("stale_ts", True, 0.5, _FakeJointState(READY_RAD, timestamp=100.1), "FEEDBACK_STALE"),
            ("future_ts", True, 0.02, _FakeJointState(READY_RAD, timestamp=100.5), "FEEDBACK_FUTURE"),
            ("len5_angles", True, 0.02, _FakeJointState([0.0] * 5, timestamp=100.02), "FEEDBACK_INVALID"),
            ("len7_angles", True, 0.02, _FakeJointState([0.0] * 7, timestamp=100.02), "FEEDBACK_INVALID"),
            ("nan_angles", True, 0.02, _FakeJointState([np.nan] * 6, timestamp=100.02), "FEEDBACK_INVALID"),
            ("bool_angles", True, 0.02, _FakeJointState([True] * 6, timestamp=100.02), "FEEDBACK_INVALID"),
        ]
        for label, seed_prior, dt, sample, expect_code in bad_cases:
            with self.subTest(label=label):
                self.clock = {"wall": 100.0, "mono": 10.0}
                ctrl, guard, fake = self._make_ctrl()
                if seed_prior:
                    # Seed pre-switch sample at ts=100.0
                    ctrl._poll_once(include_pose=False)
                self._advance_clock(dt)
                if sample is None:
                    fake.get_robot_state = lambda kind="all": None
                else:
                    fake.override_state = sample
                sr = ctrl.switch_workspace("ws_fb", "FB", -0.4, 0.5, -0.4, 0.4, 0.03,
                                           feedback_timeout_s=0.03, feedback_max_age_s=0.2)
                self.assertFalse(sr.ok)
                self.assertEqual(sr.error_code, expect_code)
                self.assertFalse(sr.bounds_committed)
                self.assertFalse(sr.motion_enabled)
                self.assertEqual(guard.table_z_m, 0.0)
                self.assertFalse(ctrl.can_accept_command())

    def test_invalid_bounds_and_disconnect_reconnect_no_resurrection(self):
        ctrl, guard, fake = self._make_ctrl()
        for label, args in [
            ("nan_z", ("b1", "b1", -0.3, 0.3, -0.3, 0.3, float("nan"))),
            ("disjoint", ("b2", "b2", 2.0, 3.0, -0.3, 0.3, 0.02)),
        ]:
            with self.subTest(label=label):
                sr = ctrl.switch_workspace(*args)
                self.assertFalse(sr.ok)
                self.assertEqual(sr.error_code, "INVALID_BOUNDS")
                self.assertFalse(sr.bounds_committed)
                self.assertEqual(guard.table_z_m, 0.0)
                self.assertEqual((guard.x_min, guard.x_max), (guard.global_x_min, guard.global_x_max))

        # Session change mid-switch -> old feedback cannot revive old switch
        ctrl2, guard2, fake2 = self._make_ctrl()
        def bump_session(cnt):
            if cnt == 1:
                with ctrl2._lock:
                    ctrl2._session_id += 1
            return None
        fake2.on_poll = bump_session
        self._advance_clock(0.02)
        sr2 = ctrl2.switch_workspace("ws_sc", "SC", -0.4, 0.5, -0.4, 0.4, 0.02, feedback_timeout_s=0.1)
        self.assertFalse(sr2.ok)
        self.assertEqual(sr2.error_code, "SESSION_CHANGED")
        self.assertFalse(sr2.bounds_committed)
        self.assertFalse(ctrl2.can_accept_command())

        # Disconnect then reset_for_connect clears stale queue & increments workspace_gen
        old_gen = ctrl2.workspace_gen
        ctrl2.disconnect(park_first=False, join_timeout_s=0.2)
        self.assertEqual(ctrl2.workspace_state, "DISCONNECTED")
        ctrl2._cmd_queue.reset_for_connect()
        self.assertGreater(ctrl2.workspace_gen, old_gen)
        self.assertTrue(ctrl2._cmd_queue.empty())

    def test_holding_preserved_without_release_and_combined_cancelled(self):
        # NEW-B2-02: HOLDING state preserved across valid switch without dropping or sending frames
        ctrl, guard, fake = self._make_ctrl()
        ctrl._force_ctrl.state = "HOLDING"
        ctrl._force_ctrl.g_cmd = 420.0
        self._advance_clock(0.02)
        sr = ctrl.switch_workspace("ws_hold", "Hold", -0.4, 0.5, -0.4, 0.4, 0.03)
        self.assertTrue(sr.ok, sr.reason)
        self.assertEqual(ctrl._force_ctrl.state, "HOLDING")
        self.assertEqual(fake.state_frames, [])
        self.assertEqual(fake.mit_frames, [])

        # While in FAULT (pose violation), _step_adaptive_gripper_once must NOT send frames or release
        ctrl._force_ctrl.state = "HOLDING"
        fake.angles_rad = list(VIOLATE_018_RAD)
        self._advance_clock(0.02)
        sr_fault = ctrl.switch_workspace("ws_hi", "Hi", -0.42, 0.54, -0.46, 0.46, 0.18)
        self.assertFalse(sr_fault.ok)
        self.assertEqual(sr_fault.error_code, "POSE_VIOLATION")
        self.assertEqual(ctrl._force_ctrl.state, "HOLDING")
        self.assertIsNone(ctrl._step_adaptive_gripper_once(0.02, send_frame=True))
        self.assertEqual(fake.state_frames, [])

        # NEW-B2-03: Combined move+gripper rejected during fault; explicit legal recovery re-enables only new requests
        self.assertFalse(ctrl.send_joint_target(READY_DEG, gripper=900.0))
        fake.angles_rad = list(READY_RAD)
        self._advance_clock(0.02)
        sr_ok = ctrl.switch_workspace("ws_rec", "Rec", -0.42, 0.54, -0.46, 0.46, 0.02)
        self.assertTrue(sr_ok.ok, sr_ok.reason)
        self.assertEqual(fake.state_frames, [])
        self.assertTrue(ctrl.send_joint_target(READY_DEG, gripper=500.0, workspace_gen=ctrl.workspace_gen))


    def test_firmware_move_in_flight_requires_settled_velocity(self):
        # NEW-B2-01 extra: if non-S-curve firmware move was in flight and velocity > 2 deg/s, stay blocked
        ctrl, guard, fake = self._make_ctrl(mode="PV")
        with ctrl._lock:
            ctrl._firmware_move_in_flight = True
        fake.vels_rad = [0.2, 0.0, 0.0, 0.0, 0.0, 0.0]  # ~11.46 deg/s
        self._advance_clock(0.02)
        sr_move = ctrl.switch_workspace("ws_fw", "FW", -0.4, 0.5, -0.4, 0.4, 0.02, feedback_timeout_s=0.04)
        self.assertFalse(sr_move.ok)
        self.assertEqual(sr_move.error_code, "FIRMWARE_STOP_UNCONFIRMED")
        self.assertFalse(sr_move.bounds_committed)
        self.assertFalse(ctrl.can_accept_command())

        # Once velocity settles and explicit retry occurs, switch succeeds
        fake.vels_rad = [0.0] * 6
        self._advance_clock(0.02)
        sr_ok = ctrl.switch_workspace("ws_fw", "FW", -0.4, 0.5, -0.4, 0.4, 0.02, feedback_timeout_s=0.1)
        self.assertTrue(sr_ok.ok, sr_ok.reason)
        self.assertTrue(sr_ok.motion_enabled)


if __name__ == "__main__":
    unittest.main(verbosity=2)
