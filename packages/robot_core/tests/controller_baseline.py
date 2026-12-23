"""P2-02/4. Only run as a fresh msdk process with -I -S -B. Default includes all gates."""
import sys

if __name__ != "__main__" or not (sys.flags.isolated and sys.flags.no_site and
                                  sys.dont_write_bytecode and not sys.flags.optimize):
    raise SystemExit("Run controller_baseline.py only as python -I -S -B in runtime_logs")

import argparse
import faulthandler
from importlib.util import spec_from_file_location, module_from_spec
import json
import os
import platform
from pathlib import Path
import re
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
if Path.cwd().resolve() != ROOT / "runtime_logs":
    raise SystemExit("Set-Location C:/Robotic/runtime_logs")
if os.getenv("ROBOTIC_SKIP_ENV_CHECK") == "1":
    raise SystemExit("Environment guard may not be skipped")

# No .pth execution, driver imports or device enumeration. Only the fake SDK
# placed in sys.modules by the test fixtures can satisfy worker imports.
DENY = {"serial", "alicia_m_sdk", "tactile_sdk", "pyrealsense2", "synriard",
        "hid", "usb", "win32file", "mujoco", "PySide6"}
violations = []


class DeviceBlocker:
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split(".")[0] in DENY:
            violations.append(fullname)
            raise ImportError("offline only: " + fullname)


def audit(event, args):
    if event == "open":
        name = str(args[0]).replace("\\", "/").upper()
        if not (name.startswith(("//./", "//?/", "/DEV/TTY")) or
                re.fullmatch(r"COM\d+:?", name)):
            return
    elif event not in {"socket.connect", "subprocess.Popen", "os.system"}:
        return
    violations.append(event)
    raise PermissionError(event)


if DENY.intersection(sys.modules):
    raise SystemExit("driver already loaded")
sys.meta_path.insert(0, DeviceBlocker())
sys.addaudithook(audit)
# On Windows platform.machine() otherwise shells out to "ver" during NumPy imports.
if sys.platform == "win32":
    win = sys.getwindowsversion()
    platform.win32_ver = lambda: (str(win.major), f"{win.major}.{win.minor}.{win.build}", "", "")
sys.path.extend(str(p) for p in [ROOT, ROOT / "packages/robot_core",
                                 Path(sys.executable).parent / "Lib/site-packages"])
from shared.env_guard import require_env
require_env("msdk", task_name="P2-02 controller mock baseline")

parser = argparse.ArgumentParser()
parser.add_argument("--group", choices=["baseline", "gate", "all", "edges", "regression"], default="all")
parser.add_argument("--queue-only", action="store_true",
                    help="Validate the core queue with Studio and hardware modules blocked.")
parser.add_argument("--dynamics", metavar="NEW_LOG_NAME", help="Run CPU-only numerical comparison")
parser.add_argument("--core-fixture", metavar="LOG_NAME", help="Read a frozen model without Studio")
args = parser.parse_args()

if args.dynamics:
    if args.queue_only or args.group != "all":
        parser.error("Use --dynamics separately")
    DENY.remove("mujoco")  # CPU model only. All hardware and UI guards remain active.
    if args.core_fixture:
        DENY.update({"studio", "apps", "projects"})
    import runpy
    runpy.run_path(str(Path(__file__).with_name("dynamics_cases.py")))["check"](ROOT, args)
    assert not violations and not DENY.intersection(sys.modules), violations
    print("PASS offline dynamics and FK, no driver imports")
    sys.exit(0)
if args.core_fixture:
    parser.error("--core-fixture requires --dynamics")

if args.queue_only:
    DENY.update({"studio", "apps", "projects"})
    from robot_core import command_queue as core

    assert Path(core.__file__).resolve() == ROOT / "packages/robot_core/robot_core/command_queue.py"
    q = core.DriverCommandQueue(maxsize=1)
    calls = []
    accepted, cmd = q.enqueue_normal("move_target", on_done=calls.append)
    assert accepted and isinstance(cmd, core.QueuedCommand)
    assert q.enqueue_normal("move_target") == (False, None)
    assert q.last_reject_reason == "queue_full"
    stop = q.enqueue_control("estop", cancel_pending_motion=True)
    assert q.pop_next() is stop and q.pop_next() is None
    assert not q.complete_command(cmd, True)
    assert calls == [False] and cmd.state == "CANCELLED"
    ok, active = q.enqueue_normal("stream_path", on_done=calls.append)
    assert ok and q.pop_next() is active
    q.cancel_motion()
    assert q.complete_command(active, True, succeeded=True)
    assert active.state == "CANCELLED" and calls == [False, False]
    q.fail_all_pending()
    assert not q.can_accept_normal()
    q.reset_for_connect()
    assert q.empty() and q.can_accept_normal()
    assert not DENY.intersection(sys.modules) and not violations
    print(json.dumps(dict(queue=core.__file__, callbacks=calls, passed=True,
                          blocked=violations, loaded=sorted(DENY.intersection(sys.modules)))))
    sys.exit(0)

sys.path.insert(1, str(ROOT / "apps"))
from studio.tests import test_driver_queue_lifecycle as queue_cases
from studio.tests import test_driver_shutdown_lifecycle as shutdown
from studio.drivers.command_queue import DriverCommandQueue
from studio.drivers.real_robot_worker import TactileFeatures
from robot_core import alicia_controller as worker
from studio.drivers import real_robot_worker as compat_worker
assert issubclass(compat_worker.RealRobotController, worker.RealRobotController)
assert compat_worker.RobotTelemetry is worker.RobotTelemetry
from contextlib import nullcontext

from robot_core import command_queue as core
from studio.drivers import command_queue as legacy

assert legacy.DriverCommandQueue is worker.DriverCommandQueue is core.DriverCommandQueue
assert legacy.QueuedCommand is worker.QueuedCommand is core.QueuedCommand
assert legacy.MOTION_COMMAND_TYPES is core.MOTION_COMMAND_TYPES

from robot_core import motion, force_control
from studio.core import smooth_motion
from studio.tactile import gripper_force_ctrl

for source, compat, names in (
    (motion, smooth_motion, ("DEFAULT_FRICTION_RAMP_S", "DEFAULT_MAX_ACCEL_RAD_S2",
                             "DEFAULT_MAX_JERK_RAD_S3", "MultiAxisSCurveTrajectory", "user_speed_to_rad_s")),
    (force_control, gripper_force_ctrl, ("AdaptiveTactileGripperController", "GripperForceStatus",
                                        "TactileFeatures", "TactileGraspProfile", "TactileGraspProfileManager")),
):
    for symbol in names:
        assert getattr(worker, symbol) is getattr(compat, symbol) is getattr(source, symbol), symbol


def load_cases(name):
    spec = spec_from_file_location(name, Path(__file__).with_name(name + ".py"))
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


policy = load_cases("test_shutdown_policy")
bridge = load_cases("test_alicia_queue_bridge")
prod = queue_cases.TestProductionWorkerLoopRegressions()
observations = {}


def record(name, **fields):
    if name in observations:
        raise ValueError(name)
    observations[name] = fields


def trace(ctrl, action):
    return [row["event"] for row in ctrl.get_command_trace() if row["action_id"] == action]


def park(case, mode):
    """POS disconnect with pre-send telemetry at the target. Inject failures only after send."""
    ctrl = shutdown.TestDriverShutdownLifecycle()._make_ctrl()
    robot = shutdown._make_fake_robot(angles_deg=ctrl.safety.safe_park_joints_deg, gripper=420.)
    normal = robot.get_robot_state.return_value
    reads = []

    def read(key):
        if key == "all" and robot.set_robot_state.called:
            reads.append(key)
            if mode == "missing":
                return None
        return SimpleNamespace(**vars(normal), timestamp=time.time())

    robot.get_robot_state.side_effect = read
    if mode == "reject":
        robot.set_robot_state.return_value = False
    if mode == "raise":
        robot.set_robot_state.side_effect = OSError("fake park")
    sdk = SimpleNamespace(create_robot=lambda **kw: robot)
    with patch.dict(sys.modules, alicia_m_sdk=sdk):
        ok, msg = ctrl.connect("FAKE", "fake", timeout_sec=3.)
        case.assertTrue(ok, msg)
        ctrl.disconnect(park_first=(mode != "skip"), join_timeout_s=5.)
    info = ctrl.last_disconnect_info
    sent = [call.kwargs["gripper_value"] for call in robot.set_robot_state.call_args_list]
    record("park_" + mode, executed=info["park_executed"], confirmed=info["park_confirmed"],
           complete=info["completed"], gripper=sent, post_send_reads=len(reads),
           fresh_after_send=0 if mode == "missing" else len(reads))
    robot.disconnect.assert_called_once()
    case.assertTrue(info["completed"])
    case.assertEqual(info["park_executed"], mode != "skip")
    case.assertEqual(sent, [] if mode == "skip" else [420.])
    if mode in ("missing", "success"):
        case.assertGreaterEqual(len(reads), 1)
    case.assertEqual(info["park_confirmed"], mode == "success")


class Baseline(unittest.TestCase):
    def test_queue_pressure_callbacks_and_reset(self):
        ctrl, _, _ = prod._make_prod_ctrl()
        self.assertIs(type(ctrl._cmd_queue), DriverCommandQueue)
        q = DriverCommandQueue(2)
        calls = []

        def reenter(value):
            calls.append(("first", value, q.qsize()))
            raise RuntimeError("fake callback")

        ok1, first = q.enqueue_normal("move_target", on_done=reenter, action_id="A")
        ok2, second = q.enqueue_normal("stream_path", on_done=lambda v: calls.append(("second", v)))
        self.assertTrue(ok1 and ok2)
        self.assertEqual(q.enqueue_normal("move_target"), (False, None))
        self.assertEqual(q.last_reject_reason, "queue_full")
        stop = q.enqueue_control("estop", cancel_pending_motion=True)
        self.assertIs(q.pop_next(), stop)
        self.assertIsNone(q.pop_next())
        self.assertFalse(q.complete_command(first, True))
        self.assertFalse(q.complete_command(second, True))
        self.assertEqual(calls, [("first", False, 0), ("second", False)])
        self.assertEqual((first.state, second.state), ("CANCELLED", "CANCELLED"))
        ok, active = q.enqueue_normal("move_target", on_done=lambda v: calls.append(("active", v)))
        self.assertTrue(ok)
        self.assertIs(q.pop_next(), active)
        q.fail_all_pending()
        self.assertFalse(q.complete_command(active, True))
        self.assertEqual(calls[2:], [("active", False)])
        self.assertFalse(q.can_accept_normal())
        q.reset_for_connect()
        self.assertTrue(q.can_accept_normal() and q.empty())
        record("queue", calls=calls, states=[first.state, second.state, active.state])

    def test_fifo_reject_raise_and_duplicate_cancel(self):
        ctrl, robot, _ = prod._make_prod_ctrl()
        calls = []
        robot.set_robot_state.side_effect = [True, False, OSError("fake gripper")]
        for action in ("before_cancel", "ok", "reject", "exception"):
            self.assertTrue(ctrl.send_joint_target(gripper=420., action_id=action,
                            on_done=lambda value, key=action: calls.append((key, value))))
            if action == "before_cancel":
                ctrl.cancel_motion()
                ctrl.cancel_motion()
        prod._run_prod_loop(ctrl, robot)
        record("fifo", callbacks=calls, sends=robot.set_robot_state.call_count,
               trace={a: trace(ctrl, a) for a, _ in calls})
        self.assertEqual(calls, [("before_cancel", False), ("ok", True),
                                 ("reject", False), ("exception", False)])
        self.assertEqual(robot.set_robot_state.call_count, 3)
        for key, result in calls:
            self.assertEqual(trace(ctrl, key)[-1], "cancelled" if key == "before_cancel"
                             else ("completed" if result else "failed"))

    def test_force_invalid_and_source_exception(self):
        for mode in ("invalid", "exception"):
            with self.subTest(mode=mode):
                ctrl, robot, _ = prod._make_prod_ctrl()
                calls = []

                def source():
                    if mode == "exception":
                        raise OSError("fake tactile")
                    return TactileFeatures(valid=False)

                ctrl.attach_tactile_source(source)
                self.assertTrue(ctrl.start_adaptive_grasp(lambda s: calls.append(s.state), action_id=mode))
                prod._run_prod_loop(ctrl, robot)
                record("force_" + mode, calls=calls, sends=robot.set_robot_state.call_count,
                       trace=trace(ctrl, mode))
                self.assertEqual(calls, ["SAFETY_STOP"])
                self.assertEqual(trace(ctrl, mode)[-1], "failed")
                robot.set_robot_state.assert_not_called()

    def test_park_matrix(self):
        for mode in ("success", "reject", "raise", "skip"):
            with self.subTest(mode=mode):
                park(self, mode)


class Gate(unittest.TestCase):
    def test_no_confirmation_without_fresh_telemetry(self):
        park(self, "missing")

    def cancel_in_feedforward(self, mode):
        ctrl, robot, _ = prod._make_prod_ctrl()
        calls, at_cancel = [], []
        preparing = threading.Event()
        cancelled = threading.Event()
        errors = []

        def cancel_on_request():
            if not preparing.wait(3.):
                errors.append("no preparation")
                return
            at_cancel.append(robot.set_robot_state.call_count)
            try:
                if ctrl.cancel_motion() is not True:
                    errors.append("cancellation not acknowledged")
            except Exception as exc:
                errors.append(str(exc))
            else:
                cancelled.set()

        def cancel_before_send(_):
            preparing.set()
            if not cancelled.wait(3.):
                errors.append("cancel did not return before send")
                raise TimeoutError(errors[-1])
            return [0.] * 7

        ctrl.compute_gravity_torque_7.side_effect = cancel_before_send
        if mode == "release":
            self.assertTrue(ctrl.release_adaptive_grasp(900., on_done=calls.append, action_id="cancel"))
        else:
            self.assertTrue(ctrl.send_joint_target(gripper=420., wait_done=False,
                            on_done=None if mode == "async" else calls.append, action_id="cancel"))
        other = threading.Thread(target=cancel_on_request, name="mock-cancel", daemon=True)
        other.start()
        try:
            prod._run_prod_loop(ctrl, robot, cycles=6)
        finally:
            other.join(timeout=4.)
        self.assertFalse(other.is_alive())
        self.assertEqual(errors, [])
        self.assertTrue(cancelled.is_set())
        actual = (at_cancel, robot.set_robot_state.call_count, calls, trace(ctrl, "cancel")[-1])
        record("cancel_" + mode, prior=actual[0], sends=actual[1], callbacks=calls,
               cancel_returned_before_resume=cancelled.is_set(),
               trace=trace(ctrl, "cancel"))
        self.assertEqual(actual, ([0], 0, [] if mode == "async" else [False], "cancelled"))

    def test_cancel_during_gripper_preparation(self):
        self.cancel_in_feedforward("manual")

    def test_cancel_gripper_without_callback(self):
        self.cancel_in_feedforward("async")

    def test_cancel_during_force_release_preparation(self):
        self.cancel_in_feedforward("release")


def run():
    suite = unittest.TestSuite()
    loader = unittest.defaultTestLoader
    if args.group == "edges":
        suite.addTests(loader.loadTestsFromModule(load_cases("controller_fault_cases")))
    if args.group == "regression":
        for module in (queue_cases, shutdown, bridge, policy):
            suite.addTests(loader.loadTestsFromModule(module))
    if args.group in ("baseline", "all"):
        suite.addTests(loader.loadTestsFromTestCase(Baseline))
        # Selected controller contracts only, not the full P0 regression suite.
        for cls, methods in [
            (type(prod), ["test_b1_cancel_stops_releasing_but_preserves_holding",
                          "test_b2_and_b3_prod_joint_timeout_and_release_failures",
                          "test_r2_019_cancel_during_prepare_read_aborts_release_and_grasp"]),
            (shutdown.TestDriverShutdownLifecycle,
             ["test_02_blocked_sdk_timeout_preserves_handle_blocks_reconnect_and_unblocks_cleanly",
              "test_03_reentrant_disconnect_from_callback_no_self_join_deadlock",
              "test_04_full_queue_shutdown_settles_all_pending_once_zero_dispatch"]),
            (policy.TestShutdownPolicyCore,
             ["test_02_abnormal_exception_ctrl_c_estop_never_park_and_preserve_original_exc",
              "test_04_holding_suspected_stale_and_opening_only_never_park"]),
            (bridge.TestAliciaQueueBridge,
             ["test_queue_full_rejects_sync_and_async_without_partial_stop",
              "test_adaptive_grasp_timeout_never_returns_stale_holding"]),
        ]:
            suite.addTests(cls(method) for method in methods)
    if args.group in ("gate", "all"):
        suite.addTests(loader.loadTestsFromTestCase(Gate))
    faulthandler.dump_traceback_later(60, exit=True)
    if args.group == "regression":
        # Legacy queue cases supply a fake robot but leave FK/gravity unbound.
        with (patch.object(queue_cases.RealRobotController, "compute_gravity_torque_7",
                           return_value=[0.] * 7),
              patch.object(worker, "windows_high_res_timer", nullcontext)):
            result = unittest.TextTestRunner(verbosity=2).run(suite)
    else:
        result = unittest.TextTestRunner(verbosity=2).run(suite)
    faulthandler.cancel_dump_traceback_later()
    loaded = sorted(DENY.intersection(sys.modules))
    passed = result.wasSuccessful() and not (violations or loaded or result.skipped)
    print(json.dumps(dict(group=args.group, passed=passed, tests=result.testsRun,
                          queue_module=DriverCommandQueue.__module__,
                          failed=[test.id() for test, _ in result.failures + result.errors],
                          blocked=violations, loaded=loaded, samples=observations),
                     sort_keys=True, ensure_ascii=True), file=sys.stderr)
    return 0 if passed else 1


sys.exit(run())
