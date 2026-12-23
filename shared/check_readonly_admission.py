"""Offline Windows L1 read-only admission gate for C:/Robotic (always fail-closed)."""
import ast
import hashlib
import os
import re
import sys
import types
from pathlib import Path

ROOT = Path("C:/Robotic")
EXPECTED_PY = Path("C:/AGY/Miniconda3/envs/msdk/python.exe")
SELF_REL = "shared/check_readonly_admission.py"
L0_SCRIPT_REL = "shared/check_before_lab.py"
L0_SCRIPT_SHA256 = "2DD4929DA4A6843926969E5A939E7D0FBB69CFCF5D97A4F349F43FC0A059C139"
CONN_REL = "tutorials/vendor_sdk/Alicia-M-SDK/alicia_m_sdk/_internal/connection.py"
DEVICE_REL = "tutorials/vendor_sdk/Alicia-M-SDK/alicia_m_sdk/hardware/device.py"
CTRL_REL = "packages/robot_core/robot_core/alicia_controller.py"
MAX_FILE_BYTES = 10 * 1024 * 1024
HEX64 = re.compile(r"[0-9A-F]{64}")
RESERVED = frozenset(
    {"CON", "PRN", "AUX", "NUL", *(f"COM{i}" for i in range(1, 10)), *(f"LPT{i}" for i in range(1, 10))}
)
NOTE = (
    "NOTE: Offline L1 admission check only; no device I/O, port enumeration, "
    "SDK import, network, connection, or motion permission granted."
)
POLICY_BLOCKERS = (
    (
        "POLICY_NO_PASSIVE_READONLY_PATH",
        "No accepted passive zero-write read-only transport path exists for Alicia-M; "
        "connection remains unconditionally blocked even if L0 passes or inspected patterns disappear.",
    ),
    (
        "POLICY_NO_FIRMWARE_BINDING",
        "No verified hardware/firmware binding record is accepted for L1 read-only admission.",
    ),
    (
        "POLICY_NO_ONSITE_SIGNOFF",
        "No on-site safety sign-off exists authorizing live connection or hardware interaction.",
    ),
)


def _norm(path):
    return os.path.normcase(str(path))


def _ascii_one_line(text):
    return " ".join(str(text).splitlines()).encode("ascii", "replace").decode("ascii").strip()


def _fmt_lines(lines):
    return ",".join(str(n) for n in sorted(set(lines)))


def _safe_file(root, rel):
    if type(rel) is not str or not rel or "\\" in rel or ":" in rel or rel[0] == "/" or rel[-1] == "/":
        raise ValueError(f"unsafe path: {rel!r}")
    if any(ord(c) < 32 for c in rel):
        raise ValueError(f"control char in path: {rel!r}")
    cur = root
    for part in rel.split("/"):
        if part in ("", ".", "..") or part != part.strip() or part.endswith("."):
            raise ValueError(f"unsafe segment: {rel!r}")
        if part.split(".", 1)[0].upper() in RESERVED:
            raise ValueError(f"reserved name: {rel!r}")
        cur = cur / part
        if cur.is_symlink() or _norm(cur.resolve(strict=True)) != _norm(cur):
            raise ValueError(f"symlink or redirected path: {rel}")
    if not cur.is_file():
        raise ValueError(f"not a regular file: {rel}")
    return cur


def _read_bytes_capped(path, label):
    with path.open("rb") as fh:
        raw = fh.read(MAX_FILE_BYTES + 1)
    if len(raw) > MAX_FILE_BYTES:
        raise ValueError(f"file exceeds size limit ({MAX_FILE_BYTES} bytes): {label}")
    return raw


def _read_ast(root, rel):
    path = _safe_file(root, rel)
    raw = _read_bytes_capped(path, rel)
    text = raw.decode("utf-8")
    return ast.parse(text, filename=rel)


def _check_runtime_env():
    if os.name != "nt" or sys.platform != "win32":
        raise RuntimeError("Windows only")
    if len(sys.argv) != 1:
        raise ValueError("CLI arguments are forbidden")
    if os.environ.get("ROBOTIC_SKIP_ENV_CHECK", "").strip():
        raise RuntimeError("ROBOTIC_SKIP_ENV_CHECK is forbidden")
    f = sys.flags
    if not (f.isolated and f.no_site and f.dont_write_bytecode and f.utf8_mode):
        raise RuntimeError("requires python flags: -I -S -B -X utf8")
    if (
        _norm(os.path.abspath(sys.executable)) != _norm(os.path.abspath(str(EXPECTED_PY)))
        or _norm(Path(sys.executable).resolve(strict=True)) != _norm(EXPECTED_PY.resolve(strict=True))
    ):
        raise RuntimeError("must run with C:/AGY/Miniconda3/envs/msdk/python.exe")
    root_real = ROOT.resolve(strict=True)
    if ROOT.is_symlink() or not root_real.is_dir() or _norm(root_real) != _norm("C:\\Robotic"):
        raise RuntimeError("invalid C:/Robotic root")
    self_path = _safe_file(root_real, SELF_REL)
    if (
        Path(__file__).is_symlink()
        or _norm(os.path.abspath(__file__)) != _norm(self_path)
        or _norm(Path(__file__).resolve(strict=True)) != _norm(self_path)
    ):
        raise RuntimeError("invalid script location")
    return root_real, self_path


def _verify_and_run_l0(root_real, self_path):
    if not HEX64.fullmatch(L0_SCRIPT_SHA256):
        raise ValueError("L0 script SHA256 pin is invalid")
    l0_path = _safe_file(root_real, L0_SCRIPT_REL)
    if _norm(l0_path.parent) != _norm(self_path.parent):
        raise RuntimeError("check_before_lab.py must reside in the same directory")
    l0_bytes = _read_bytes_capped(l0_path, L0_SCRIPT_REL)
    digest = hashlib.sha256(l0_bytes).hexdigest().upper()
    if digest != L0_SCRIPT_SHA256:
        raise ValueError(f"check_before_lab.py SHA256 mismatch: expected {L0_SCRIPT_SHA256}, got {digest}")
    l0_mod = types.ModuleType("_verified_check_before_lab")
    l0_mod.__file__ = str(l0_path)
    l0_mod.__package__ = ""
    code = compile(l0_bytes, str(l0_path), "exec")
    exec(code, l0_mod.__dict__)
    run_l0 = getattr(l0_mod, "_run_l0", None)
    if not callable(run_l0):
        raise RuntimeError("check_before_lab.py missing callable _run_l0()")
    count = run_l0()
    if type(count) is not int or count <= 0:
        raise RuntimeError(f"unexpected _run_l0() return value: {count!r}")
    return count


def _top_level_func(tree, name):
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == name:
            return node
    return None


def _top_level_class(tree, name):
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == name:
            return node
    return None


def _class_method(cls_node, name):
    for node in cls_node.body:
        if isinstance(node, ast.FunctionDef) and node.name == name:
            return node
    return None


def _find_attr_calls(node, obj_name, attr_name):
    lines = []
    for sub in ast.walk(node):
        if (
            isinstance(sub, ast.Call)
            and isinstance(sub.func, ast.Attribute)
            and isinstance(sub.func.value, ast.Name)
            and sub.func.value.id == obj_name
            and sub.func.attr == attr_name
        ):
            lines.append(sub.lineno)
    return sorted(set(lines))


def _find_name_calls(node, func_name):
    lines = []
    for sub in ast.walk(node):
        if isinstance(sub, ast.Call) and isinstance(sub.func, ast.Name) and sub.func.id == func_name:
            lines.append(sub.lineno)
    return sorted(set(lines))


def _is_time_time_call(expr):
    return (
        isinstance(expr, ast.Call)
        and isinstance(expr.func, ast.Attribute)
        and isinstance(expr.func.value, ast.Name)
        and expr.func.value.id == "time"
        and expr.func.attr == "time"
        and not expr.args
        and not expr.keywords
    )


def _find_param_default(func_node, param_name):
    pos_args = list(func_node.args.posonlyargs) + list(func_node.args.args)
    defaults = list(func_node.args.defaults)
    offset = len(pos_args) - len(defaults)
    for idx, arg in enumerate(pos_args):
        if arg.arg == param_name:
            default_idx = idx - offset
            return True, (defaults[default_idx] if default_idx >= 0 else None)
    for arg, default in zip(func_node.args.kwonlyargs, func_node.args.kw_defaults):
        if arg.arg == param_name:
            return True, default
    return False, None


def _inspect_connection_py(root_real):
    blockers = []
    try:
        tree = _read_ast(root_real, CONN_REL)
    except Exception as exc:
        return [("SDK_CONNECTION_FILE_ERROR", f"{CONN_REL} unavailable or unparseable: {_ascii_one_line(exc)}")]

    connect_fn = _top_level_func(tree, "connect_once")
    auto_aim_fn = _top_level_func(tree, "auto_detect_aim")
    sync_fn = _top_level_func(tree, "sync_control_mode")

    if connect_fn is None:
        blockers.append(
            (
                "SDK_CONNECTION_SOURCE_DRIFT",
                f"{CONN_REL} source changed: connect_once() not found; unverified source drift blocks L1 admission.",
            )
        )
        return blockers

    start_lines = _find_attr_calls(connect_fn, "device", "start")
    if start_lines:
        blockers.append(
            (
                "SDK_CONNECT_DEVICE_START",
                f"{CONN_REL}:{_fmt_lines(start_lines)} calls device.start() inside connect_once(), "
                "starting background serial polling that actively writes query frames.",
            )
        )
    else:
        blockers.append(
            (
                "SDK_CONNECT_DEVICE_START_DRIFT",
                f"{CONN_REL} source changed: expected device.start() call in connect_once() not found; "
                "cannot clear block on removed pattern.",
            )
        )

    saw_connect = _find_attr_calls(connect_fn, "device", "send_and_wait")
    saw_aim = _find_attr_calls(auto_aim_fn, "device", "send_and_wait") if auto_aim_fn is not None else []
    if saw_connect and saw_aim:
        blockers.append(
            (
                "SDK_CONNECT_SEND_AND_WAIT",
                f"{CONN_REL}:{_fmt_lines(saw_aim + saw_connect)} calls device.send_and_wait() "
                "in auto_detect_aim()/connect_once(), transmitting active handshake/version frames over serial.",
            )
        )
    else:
        if saw_connect or saw_aim:
            blockers.append(
                (
                    "SDK_CONNECT_SEND_AND_WAIT",
                    f"{CONN_REL}:{_fmt_lines(saw_aim + saw_connect)} calls device.send_and_wait(), "
                    "transmitting active serial frames during handshake.",
                )
            )
        blockers.append(
            (
                "SDK_CONNECT_SEND_AND_WAIT_DRIFT",
                f"{CONN_REL} source changed: expected device.send_and_wait() calls in connect_once() "
                "and auto_detect_aim() changed or disappeared; cannot clear block on source drift.",
            )
        )

    sync_calls = _find_name_calls(connect_fn, "sync_control_mode")
    switch_calls = _find_attr_calls(sync_fn, "joint_ctrl", "switch_mode") if sync_fn is not None else []
    if sync_calls and sync_fn is not None and switch_calls:
        blockers.append(
            (
                "SDK_CONNECT_SYNC_CONTROL_MODE",
                f"{CONN_REL}:{_fmt_lines(sync_calls)} calls sync_control_mode() "
                f"(joint_ctrl.switch_mode at line {_fmt_lines(switch_calls)}), "
                "which queries motor params and can actively rewrite firmware control mode during connect.",
            )
        )
    else:
        if sync_calls or switch_calls:
            blockers.append(
                (
                    "SDK_CONNECT_SYNC_CONTROL_MODE",
                    f"{CONN_REL}:{_fmt_lines(sync_calls + switch_calls)} retains partial sync_control_mode/"
                    "switch_mode active handshake path.",
                )
            )
        blockers.append(
            (
                "SDK_CONNECT_SYNC_CONTROL_MODE_DRIFT",
                f"{CONN_REL} source changed: expected sync_control_mode() -> joint_ctrl.switch_mode() "
                "handshake path changed or disappeared; cannot clear block on source drift.",
            )
        )

    return blockers


def _inspect_device_py(root_real):
    blockers = []
    try:
        tree = _read_ast(root_real, DEVICE_REL)
    except Exception as exc:
        return [("SDK_DEVICE_FILE_ERROR", f"{DEVICE_REL} unavailable or unparseable: {_ascii_one_line(exc)}")]

    dev_cls = _top_level_class(tree, "Device")
    if dev_cls is None:
        return [
            (
                "SDK_DEVICE_SOURCE_DRIFT",
                f"{DEVICE_REL} source changed: class Device not found; unverified source drift blocks L1 admission.",
            )
        ]

    start_fn = _class_method(dev_cls, "start")
    poll_fn = _class_method(dev_cls, "_poll_loop")
    starts_poll = False
    if start_fn is not None:
        has_poll_target = any(
            isinstance(sub, ast.Attribute)
            and isinstance(sub.value, ast.Name)
            and sub.value.id == "self"
            and sub.attr == "_poll_loop"
            for sub in ast.walk(start_fn)
        )
        has_poll_start = any(
            isinstance(sub, ast.Call)
            and isinstance(sub.func, ast.Attribute)
            and sub.func.attr == "start"
            and isinstance(sub.func.value, ast.Attribute)
            and isinstance(sub.func.value.value, ast.Name)
            and sub.func.value.value.id == "self"
            and sub.func.value.attr == "_poll_thread"
            for sub in ast.walk(start_fn)
        )
        starts_poll = has_poll_target and has_poll_start
    poll_sends = _find_attr_calls(poll_fn, "self", "send_frame") if poll_fn is not None else []
    if starts_poll and poll_sends:
        blockers.append(
            (
                "SDK_DEVICE_POLL_LOOP_TX",
                f"{DEVICE_REL}:{_fmt_lines(poll_sends)} Device.start() launches _poll_loop() calling "
                "self.send_frame() periodically over serial (active TX, not passive read-only).",
            )
        )
    else:
        blockers.append(
            (
                "SDK_DEVICE_POLL_LOOP_DRIFT",
                f"{DEVICE_REL} source changed: expected Device.start() -> _poll_loop() -> self.send_frame() "
                "active polling TX path changed or disappeared; cannot clear block on source drift.",
            )
        )

    handle_fn = _class_method(dev_cls, "_handle_joint_state")
    ts_lines = []
    if handle_fn is not None:
        for sub in ast.walk(handle_fn):
            if isinstance(sub, ast.Call) and isinstance(sub.func, ast.Name) and sub.func.id == "JointState":
                for kw in sub.keywords:
                    if kw.arg == "timestamp" and _is_time_time_call(kw.value):
                        ts_lines.append(getattr(kw, "lineno", sub.lineno))
    if ts_lines:
        blockers.append(
            (
                "SDK_DEVICE_HOST_TIMESTAMP",
                f"{DEVICE_REL}:{_fmt_lines(ts_lines)} stamps JointState(timestamp=time.time()) in "
                "Device._handle_joint_state(), using non-monotonic host wall-clock time instead of "
                "a firmware or monotonic timestamp (vulnerable to host clock jumps and stale-frame ordering errors).",
            )
        )
    else:
        blockers.append(
            (
                "SDK_DEVICE_HOST_TIMESTAMP_DRIFT",
                f"{DEVICE_REL} source changed: expected JointState(timestamp=time.time()) in "
                "Device._handle_joint_state() not found; cannot clear block on source drift.",
            )
        )

    return blockers


def _inspect_controller_py(root_real):
    try:
        tree = _read_ast(root_real, CTRL_REL)
    except Exception as exc:
        return [("CONTROLLER_FILE_ERROR", f"{CTRL_REL} unavailable or unparseable: {_ascii_one_line(exc)}")]

    ctrl_cls = _top_level_class(tree, "RealRobotController")
    if ctrl_cls is None:
        return [
            (
                "CONTROLLER_SOURCE_DRIFT",
                f"{CTRL_REL} source changed: class RealRobotController not found; "
                "unverified source drift blocks L1 admission.",
            )
        ]

    disc_fn = _class_method(ctrl_cls, "disconnect")
    if disc_fn is None:
        return [
            (
                "CONTROLLER_SOURCE_DRIFT",
                f"{CTRL_REL} source changed: RealRobotController.disconnect() not found; "
                "unverified source drift blocks L1 admission.",
            )
        ]

    found, default_node = _find_param_default(disc_fn, "park_first")
    if found and isinstance(default_node, ast.Constant) and default_node.value is True:
        return [
            (
                "CONTROLLER_DEFAULT_PARK_FIRST",
                f"{CTRL_REL}:{disc_fn.lineno} defines RealRobotController.disconnect(park_first=True) "
                "by default, which queues an active park motion on disconnect/teardown.",
            )
        ]

    return [
        (
            "CONTROLLER_DEFAULT_PARK_FIRST_DRIFT",
            f"{CTRL_REL}:{disc_fn.lineno} source changed: expected RealRobotController.disconnect(..., "
            "park_first=True) default not found; cannot clear block on source drift.",
        )
    ]


def _emit_blocked(l0_status, blockers, l0_files=None):
    parts = ["L1 BLOCKED", f"L0={l0_status}"]
    if l0_files is not None:
        parts.append(f"L0_FILES_VERIFIED={l0_files}")
    parts.extend(
        (
            f"BLOCKERS={len(blockers)}",
            "DEVICE_IO=NONE",
            "CONNECT=BLOCKED",
            "MOTION=BLOCKED",
            "SCOPE=OFFLINE_ADMISSION_CHECK_ONLY",
        )
    )
    print(" | ".join(parts))
    for code, reason in blockers:
        print(f"BLOCKER[{_ascii_one_line(code)}]: {_ascii_one_line(reason)}")
    print(NOTE)
    return 1


def main():
    try:
        root_real, self_path = _check_runtime_env()
    except BaseException as exc:
        msg = f"exited ({exc.code})" if isinstance(exc, SystemExit) else (str(exc) or type(exc).__name__)
        blockers = [("RUNTIME_ENV", f"Environment guard rejected execution: {msg}"), *POLICY_BLOCKERS]
        return _emit_blocked("BLOCKED", blockers)

    blockers = []
    l0_status = "BLOCKED"
    l0_files = None
    try:
        l0_files = _verify_and_run_l0(root_real, self_path)
        l0_status = "PASS"
    except BaseException as exc:
        msg = f"env_guard exited ({exc.code})" if isinstance(exc, SystemExit) else (str(exc) or type(exc).__name__)
        blockers.append(("L0_GATE", f"L0 verification failed: {msg}"))

    try:
        blockers.extend(_inspect_connection_py(root_real))
        blockers.extend(_inspect_device_py(root_real))
        blockers.extend(_inspect_controller_py(root_real))
    except BaseException as exc:
        msg = str(exc) or type(exc).__name__
        blockers.append(("STATIC_AUDIT_ERROR", f"Unexpected static inspection error: {msg}"))

    blockers.extend(POLICY_BLOCKERS)
    return _emit_blocked(l0_status, blockers, l0_files=l0_files)


if __name__ == "__main__":
    raise SystemExit(main())
