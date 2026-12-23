"""CLI-only Replay regression. All modified bytes belong to new test fixtures."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import shutil
import subprocess
import sys
import tempfile
import unittest

APP = Path(__file__).resolve().parents[1]
ROOT = APP.parents[1]
CREATE = APP / "create.py"


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def files(folder):
    return {p.name: digest(p) for p in folder.iterdir() if p.is_file()}


class Replay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if sys.prefix != sys.base_prefix:
            os.environ.pop("CONDA_DEFAULT_ENV", None)
        runpy.run_path(str(ROOT / "shared/env_guard.py"))["require_env"](
            ("msdk", ".venv"), task_name="Replay integration", allow_remote_linux=True)
        cls.work = Path(tempfile.mkdtemp(prefix="replay_cli_", dir=ROOT / "runtime_logs"))
        print("Evidence", cls.work, flush=True)
        cls.demo = cls.work / "fixture"
        cls.invoke(CREATE, cls.demo, "--template", "replay")
        cls.pinch = cls.output(cls.invoke(CREATE, cls.work / "pinch", "--template", "pinch"))

    @classmethod
    def invoke(cls, *args, code=0):
        p = subprocess.run([sys.executable, "-I", "-B", "-X", "utf8", *map(str, args)],
                           cwd=cls.work, capture_output=True, encoding="utf8", timeout=60)
        with (cls.work / "commands.jsonl").open("a", encoding="utf8") as f:
            print(json.dumps([p.args, p.returncode, p.stdout, p.stderr]), file=f)
        if p.returncode != code:
            raise AssertionError((p.args, p.returncode, p.stdout, p.stderr))
        return p.stdout

    @staticmethod
    def output(text):
        return Path(next(line[4:] for line in text.splitlines() if line.startswith("run=")))

    def replay(self, src, code=0):
        dst = self.work / self._testMethodName
        before = files(src)
        text = self.invoke(CREATE, dst, "--template", "replay", "--source", src, code=code)
        self.assertEqual(files(src), before)
        if code == 2:
            self.assertFalse(dst.exists())
            return
        out = self.output(text)
        self.assertEqual(read(out / "manifest.json")["source"], "replay")
        self.assertEqual(read(out / "metrics.json")["actions"], 0)
        self.assertNotIn('"step": "action"', (out / "events.jsonl").read_text(encoding="utf8"))
        return dst, out

    def test_demo_and_portable_copy(self):
        copy = self.work / "standalone"
        shutil.copytree(self.demo, copy, ignore=shutil.ignore_patterns("runtime_logs"))
        source = self.demo / "recording"
        before = files(source)
        one, = (self.demo / "runtime_logs/runs").iterdir()
        two = self.output(self.invoke(copy / "run.py"))
        self.assertTrue(json.loads(self.invoke(copy / "run.py", "--compare", one, two))["match"])
        self.invoke(copy / "test_task.py")
        self.assertEqual(files(copy / "recording"), before)
        result = read(two / "metrics.json")["result"]
        self.assertEqual(result["hardware_calls"], 0)
        for x, expected in zip(result["surface_m"], [.326, -.002, .060]):
            self.assertAlmostEqual(x, expected, places=7)

    def test_trace(self):
        project, out = self.replay(self.pinch)
        self.assertEqual(read(out / "manifest.json")["parent_run_id"], self.pinch.name)
        result = read(out / "metrics.json")["result"]
        self.assertEqual(result["samples"], 2)
        self.assertEqual(result["hardware_calls"], 0)
        self.assertEqual(result["final_feedback"], read(self.pinch / "metrics.json")["result"])
        self.invoke(project / "test_task.py")
        diff = self.invoke(project / "run.py", "--compare", out, self.pinch, code=1)
        self.assertFalse(json.loads(diff)["match"])

    def test_invalid_modes(self):
        self.invoke(CREATE, self.work / "bad", "--template", "replay", "--profile", "mock6", code=2)
        self.invoke(CREATE, self.work / "bad", "--source", self.pinch, code=2)
        self.invoke(CREATE, self.pinch / "bad", "--template", "replay", "--source", self.pinch, code=2)
        self.assertFalse((self.pinch / "bad").exists())

    def test_no_fallback(self):
        p = self.work / "incomplete"
        p.mkdir()
        self.replay(p, code=2)

    def test_changed_observation(self):
        p = self.work / "bad_observation"
        shutil.copytree(self.demo / "recording", p)
        with (p / "observation.npz").open("ab") as f:
            f.write(b"changed")
        _, out = self.replay(p, code=1)
        self.assertIn("digest mismatch", read(out / "manifest.json")["error"])

    def test_reject_wrong_surface(self):
        p = self.work / "bad_location"
        shutil.copytree(self.demo / "recording", p)
        event = read(p / "events.jsonl")
        event["surface_m"][0] += .01
        (p / "events.jsonl").write_text(json.dumps(event), encoding="utf8")
        meta = read(p / "manifest.json")
        meta["files"]["events.jsonl"] = digest(p / "events.jsonl")
        (p / "manifest.json").write_text(json.dumps(meta), encoding="utf8")
        (p / "COMMITTED").write_text(digest(p / "manifest.json"), encoding="ascii")
        _, out = self.replay(p, code=1)
        self.assertIn("surface_m mismatch", read(out / "manifest.json")["error"])

    def test_feedback_mismatch(self):
        p = self.work / "bad_feedback"
        shutil.copytree(self.pinch, p)
        metrics = read(p / "metrics.json")
        metrics["result"]["position_0_1000"] = 400
        (p / "metrics.json").write_text(json.dumps(metrics), encoding="utf8")
        meta = read(p / "manifest.json")
        meta["metrics_sha256"] = digest(p / "metrics.json")
        (p / "manifest.json").write_text(json.dumps(meta), encoding="utf8")
        _, out = self.replay(p, code=1)
        self.assertIn("feedback mismatch", read(out / "manifest.json")["error"])

    def test_failed_source(self):
        p = self.output(self.invoke(CREATE, self.work / "failure", "--template", "pinch",
                                    "--profile", "mock7", code=1))
        _, out = self.replay(p, code=1)
        self.assertIn("only completed", read(out / "manifest.json")["error"])

    def test_pinned_copy(self):
        p, _ = self.replay(self.demo / "recording")
        with (p / "recording/inputs.json").open("ab") as f:
            f.write(b" ")
        out = self.output(self.invoke(p / "run.py", code=1))
        self.assertIn("recording digest", read(out / "manifest.json")["error"])
        self.invoke(p / "run.py", "--profile", "mock7", code=1)

    def test_guard(self):
        checks = """
import runpy,sys
from pathlib import Path
ns=runpy.run_path(str(Path(sys.argv[1]) / 'replay_worker.py'))
guard=ns['ReadOnly']()
guard.install()
from robot_core import RobotPlatform,adapters
for call in [RobotPlatform,adapters.MockArmAdapter,adapters.MockGripperAdapter,
             lambda:sys.audit('open','COM9','r',0),adapters.AliciaMArmAdapter,adapters.RealSenseD405Adapter,
             adapters.SynriaTactileAdapter,lambda:__import__('serial'),
             lambda:sys.audit('open','synthetic','w',1),lambda:sys.audit('subprocess.Popen','fake')]:
    try:
        call()
    except PermissionError:
        continue
    raise AssertionError('allowed')
assert guard.calls==10
"""
        self.invoke("-c", checks, self.demo)
