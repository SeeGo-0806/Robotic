"""Read-only subprocess. Tripwires cover Python entry points, not arbitrary native code."""
import hashlib
import json
import os
from pathlib import Path
import re
import runpy
import sys

ROOT = Path(__file__).resolve().parent


class ReadOnly:
    forbidden = {"serial", "alicia_m_sdk", "pyrealsense2", "tactile_sdk", "synriard",
                 "studio", "cv2", "hid", "usb", "win32file"}
    calls = 0

    def deny(self, *args, **kwargs):
        self.calls += 1
        raise PermissionError("read-only replay")

    def find_spec(self, fullname, *args):
        if fullname.split(".")[0] in self.forbidden:
            self.deny()

    def audit(self, event, args):
        if event == "open":
            path, _, flags = args
            name = str(path).upper().replace(chr(92), "/")
            if name.startswith(("//./", "//?/", "/DEV/TTY")) or re.fullmatch(r"COM\d+:?", name):
                self.deny()
            if (flags & (os.O_WRONLY | os.O_RDWR | os.O_APPEND | os.O_TRUNC | os.O_CREAT)
                    or str(path).lower().endswith((".yaml", ".yml", ".onnx"))):
                self.deny()
        if event in {"os.remove", "os.rename", "os.mkdir", "os.rmdir", "os.truncate", "os.link",
                     "os.symlink", "os.system", "subprocess.Popen", "socket.connect"}:
            self.deny()

    def install(self):
        if self.forbidden.intersection(sys.modules):
            self.deny()
        sys.meta_path.insert(0, self)
        from robot_core import RobotPlatform, adapters
        for cls in (RobotPlatform, adapters.MockArmAdapter, adapters.MockGripperAdapter,
                    adapters.MockCameraAdapter, adapters.MockTactileAdapter,
                    adapters.AliciaMArmAdapter, adapters.AliciaMGripperAdapter,
                    adapters.RealSenseD405Adapter, adapters.SynriaTactileAdapter):
            cls.__init__ = self.deny
            cls.connect = self.deny
        RobotPlatform.from_profile = self.deny
        sys.addaudithook(self.audit)


def verify(folder, kind, pins):
    names = {"inputs.json", "manifest.json", "metrics.json", "events.jsonl"}
    names.update({"observation.npz", "COMMITTED"} if kind == "location" else {"task.py.txt"})
    if folder.is_symlink() or set(pins) != names or {p.name for p in folder.iterdir()} != names:
        raise ValueError("unexpected recording files")
    for name in sorted(names):
        path = folder / name
        if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != pins[name]:
            raise ValueError("recording digest mismatch: " + name)


def compute(spec):
    guard = ReadOnly()
    guard.install()
    kind = spec["recording_type"]
    folder = ROOT / "recording"
    verify(folder, kind, spec["recording"])
    sys.path.insert(0, str(ROOT))
    task = runpy.run_path(str(ROOT / "task.py"))
    if kind == "location":
        result = task["location"](folder)
    elif kind == "trace":
        result = task["trace"](folder, runpy.run_path(str(ROOT / "run.py"))["comparable"])
    else:
        raise ValueError("unknown replay type")
    verify(folder, kind, spec["recording"])
    if guard.calls:
        raise RuntimeError("forbidden operation attempted")
    return dict(result, hardware_calls=guard.calls)


if __name__ == "__main__":
    if not sys.flags.isolated or not sys.dont_write_bytecode:
        raise SystemExit("use run.py")
    if sys.prefix != sys.base_prefix:
        os.environ.pop("CONDA_DEFAULT_ENV", None)
    runpy.run_path(str(ROOT / "env_guard.py"))["require_env"](
        ("msdk", ".venv"), task_name="Read-only replay", allow_remote_linux=True)
    try:
        print(json.dumps(compute(json.load(sys.stdin)), allow_nan=False))
    except Exception as exc:
        print(f"{type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
