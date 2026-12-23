"""Integration and fault injection for generated projects. Evidence is retained."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

APP = Path(__file__).resolve().parents[1]
ROOT = APP.parents[1]
CREATE = APP / "create.py"


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Experiments(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if sys.prefix != sys.base_prefix:
            os.environ.pop("CONDA_DEFAULT_ENV", None)
        runpy.run_path(str(ROOT / "shared/env_guard.py"))["require_env"](
            ("msdk", ".venv"), task_name="Offline experiments", allow_remote_linux=True)
        cls.work = Path(tempfile.mkdtemp(prefix="p203_", dir=ROOT / "runtime_logs"))
        print("Evidence", cls.work, flush=True)
        cls.generate = staticmethod(runpy.run_path(str(CREATE))["generate"])

    def launch(self, *args, code=0):
        proc = subprocess.run([sys.executable, "-I", "-B", "-X", "utf8", *map(str, args)],
                              cwd=self.work, capture_output=True, encoding="utf8", timeout=60)
        with (self.work / "commands.jsonl").open("a", encoding="utf8") as stream:
            print(json.dumps([proc.args, proc.returncode, proc.stdout, proc.stderr]), file=stream)
        self.assertEqual(proc.returncode, code, proc.stdout + proc.stderr)
        return proc.stdout

    def check(self, out, status="passed"):
        m = read(out / "manifest.json")
        metrics = read(out / "metrics.json")
        self.assertEqual(m["run_id"], out.name)
        self.assertEqual(m["inputs_sha256"], digest(out / "inputs.json"))
        self.assertEqual(m["task_sha256"], digest(out / "task.py.txt"))
        self.assertEqual(m["status"], status)
        self.assertEqual(metrics["successes"], int(status == "passed"))
        self.assertEqual(m["source"], "mock")
        self.assertIn(status, (out / "report.md").read_text(encoding="utf8"))
        events = [json.loads(s) for s in (out / "events.jsonl").read_bytes().splitlines()]
        self.assertEqual(events[-1]["status"], status)
        self.assertTrue(all(ev["trial_id"] == out.name for ev in events))
        actions = [ev for ev in events if ev["step"] == "action"]
        self.assertEqual(len(actions), metrics["actions"])
        self.assertTrue(all(a["source"] == "mock" for a in actions))
        if status == "passed":
            self.assertGreater(len(actions), 0)
            self.assertTrue(all(a["status"] == "succeeded" for a in actions))
            self.assertTrue(events[-2]["ok"])
        return m, metrics, events

    def output(self, stdout):
        return Path(next(s[4:] for s in stdout.splitlines() if s.startswith("run=")))

    def case(self, template="joint"):
        project = self.work / self._testMethodName
        self.generate(project, template, "mock6")
        return project

    def test_joint_swap_and_rerun(self):
        p = self.work / "swap"
        p.mkdir()
        first = self.output(self.launch(CREATE, p))
        m, metrics, _ = self.check(first)
        self.assertEqual((m["dof"], m["adapter"]), (6, "MockArmAdapter"))
        self.assertEqual(metrics["result"]["joint_positions_deg"], [5] * 6)
        snapshot = {f: digest(f) for f in first.iterdir()}
        second = self.output(self.launch(p / "run.py", "--profile", "mock7"))
        m2, metrics, _ = self.check(second)
        self.assertEqual((m2["dof"], m2["adapter"]), (7, "SevenAxisMock"))
        self.assertEqual(metrics["result"]["joint_positions_deg"], [5] * 7)
        self.assertEqual(m["task_sha256"], m2["task_sha256"])
        self.assertNotEqual(first, second)
        self.launch(p / "test_task.py")
        self.assertEqual(snapshot, {f: digest(f) for f in first.iterdir()})
        self.assertEqual(read(p / "experiment.json")["profile"], "mock6")

    def test_pinch_and_incompatible_arm(self):
        p = self.work / "pinch"
        first = self.output(self.launch(CREATE, p, "--template", "pinch"))
        _, metrics, _ = self.check(first)
        self.assertEqual(metrics["actions"], 2)
        self.assertEqual(metrics["result"]["position_0_1000"], 500)
        self.launch(p / "test_task.py")
        out = self.output(self.launch(p / "run.py", "--profile", "mock7", code=1))
        m, metrics, events = self.check(out, "failed")
        self.assertIn("arm requires", m["error"])
        self.assertEqual((metrics["actions"], len(events)), (0, 1))

    def test_no_overwrite(self):
        p = self.case()
        original = {f: digest(f) for f in p.rglob("*") if f.is_file()}
        self.launch(CREATE, p, "--template", "pinch", code=2)
        self.assertEqual(original, {f: digest(f) for f in p.rglob("*") if f.is_file()})
        self.launch(CREATE, self.work / "bad name", code=2)
        self.launch(CREATE, self.work / "CON", code=2)

    def test_concurrent_creation(self):
        from concurrent.futures import ThreadPoolExecutor
        p = self.work / "concurrent"
        def make(template):
            try:
                self.generate(p, template, "mock6")
                return template
            except FileExistsError:
                return None
        with ThreadPoolExecutor(2) as pool:
            winner, = filter(None, pool.map(make, ["pinch", "joint"]))
        self.assertEqual(read(p / "experiment.json")["task"], winner)
        self.assertEqual(digest(p / "task.py"), digest(APP / "templates" / (winner + ".py")))

    def test_device_mismatch_before_connect(self):
        from robot_core import RobotPlatform
        p = self.case("pinch")
        cases = [({}, "missing device: arm"), ({"arm": "mock_arm"}, "missing device: gripper"),
                 ({"arm": "mock_arm", "gripper": "vacuum"}, "gripper requires"),
                 ({"arm": "alicia_m", "gripper": "mock_parallel"}, "arm requires"),
                 ({"arm": "mock_arm", "port": "COM9"}, "unexpected device")]
        with patch.object(RobotPlatform, "connect_with_requirements") as connect:
            for i, (profile, message) in enumerate(cases):
                name = f"variant{i}"
                (p / "profiles" / (name + ".json")).write_text(json.dumps(profile), encoding="utf8")
                m, metrics, _ = self.direct(p, override=name)
                self.assertIn(message, m["error"])
                self.assertEqual(metrics["actions"], 0)
            connect.assert_not_called()

    def direct(self, p, override=None, code=1):
        runs = p / "runtime_logs/runs"
        old = set(runs.glob("*"))
        self.assertEqual(runpy.run_path(str(p / "run.py"))["trial"](override), code)
        out, = set(runs.glob("*")) - old
        return self.check(out, {1:"failed", 130:"interrupted", 0:"passed"}[code])

    def test_bad_configuration(self):
        p = self.case()
        path = p / "experiment.json"
        cfg = read(path)
        invalid = [dict(mode="real"), dict(mode="replay"), dict(offset_deg=True),
                   dict(offset_deg=181), dict(offset_deg=float("nan")), dict(profile="../mock6"),
                   dict(task="pinch"), dict(schema=2), dict(extra=1)]
        for text in [json.dumps({**cfg, **change}) for change in invalid] + ['{"mode":"real","mode":"mock"}', '[']:
            path.write_text(text, encoding="utf8")
            m, _, events = self.direct(p)
            self.assertEqual((m["stage"], len(events)), ("configuration", 1))

    def test_missing_profile(self):
        p = self.case()
        m, _, _ = self.direct(p, "absent")
        self.assertIn("absent.json", m["error"])

    def test_wrong_actual_dof(self):
        from robot_core import RobotPlatform
        from robot_core.adapters.mock_sim import MockArmAdapter
        p = self.case("pinch")
        other = MockArmAdapter(dof=7)
        other.connect()
        with patch.object(MockArmAdapter, "get_state", return_value=other.get_state()), \
                patch.object(RobotPlatform, "move_joints_result") as move:
            m, _, _ = self.direct(p)
            self.assertIn("6-axis", m["error"])
            move.assert_not_called()

    def test_write_failure_no_completion_marker(self):
        p = self.case()
        write = Path.write_text
        def fault(path, *args, **kwargs):
            if path.name == "report.md":
                raise OSError("injected disk error")
            return write(path, *args, **kwargs)
        with patch.object(Path, "write_text", fault), self.assertRaisesRegex(OSError, "disk error"):
            self.direct(p, code=0)
        out, = (p / "runtime_logs/runs").iterdir()
        self.assertFalse((out / "manifest.json").exists())

    def test_connection_rejection(self):
        from robot_core import RobotPlatform
        from robot_core.adapters.mock_sim import MockArmAdapter
        p = self.case()
        with patch.object(MockArmAdapter, "connect", return_value=(False, "offline")), \
                patch.object(RobotPlatform, "move_joints_result") as move:
            m, _, events = self.direct(p)
            self.assertIn("arm", m["error"])
            self.assertFalse(events[0]["ok"])
            move.assert_not_called()

    def test_failure_blocks_gripper(self):
        from robot_core import RobotPlatform
        from robot_core.adapters.mock_sim import MockArmAdapter
        p = self.case("pinch")
        rejected = MockArmAdapter().move_joints_result([0])
        with patch.object(RobotPlatform, "move_joints_result", return_value=rejected), \
                patch.object(RobotPlatform, "set_gripper_position_result") as grip:
            m, metrics, events = self.direct(p)
            self.assertEqual(m["stage"], "task")
            self.assertEqual(metrics["actions"], 1)
            self.assertEqual(events[1]["status"], "rejected")
            self.assertTrue(events[-2]["ok"])
            grip.assert_not_called()

    def test_interrupted(self):
        from robot_core import RobotPlatform
        p = self.case()
        with patch.object(RobotPlatform, "move_joints_result", side_effect=KeyboardInterrupt):
            _, metrics, events = self.direct(p, code=130)
            self.assertTrue(metrics["interrupted"])
            self.assertTrue(events[-2]["ok"])

    def test_shutdown_incomplete(self):
        from robot_core import RobotPlatform
        p = self.case()
        with patch.object(RobotPlatform, "shutdown"):
            m, _, _ = self.direct(p)
            self.assertIn("incomplete shutdown", m["error"])

    def test_changed_input_and_feedback(self):
        p = self.case()
        cfg = read(p / "experiment.json")
        cfg["offset_deg"] = -3.5
        (p / "experiment.json").write_text(json.dumps(cfg), encoding="utf8")
        _, metrics, _ = self.direct(p, code=0)
        self.assertEqual(metrics["result"]["joint_positions_deg"], [-3.5]*6)

    def test_read_only_comparison(self):
        p = self.case()
        one = self.direct(p, code=0)[0]
        two = self.direct(p, code=0)[0]
        seven = self.direct(p, override="mock7", code=0)[0]
        failed = self.direct(p, override="unknown")[0]
        runs = p / "runtime_logs/runs"
        left, right, other, rejected = [runs / m["run_id"] for m in (one, two, seven, failed)]
        (p / "task.py").write_text("raise AssertionError('must not run')", encoding="utf8")
        (p / "experiment.json").write_text("invalid", encoding="utf8")
        cmd = [p / "run.py", "--compare", left]
        self.assertTrue(json.loads(self.launch(*cmd, right))["match"])
        self.assertIn("dof", json.loads(self.launch(*cmd, other, code=1))["differences"])
        self.launch(*cmd, rejected, code=2)
        with (right / "metrics.json").open("ab") as stream:
            stream.write(b" ")
        self.launch(*cmd, right, code=2)
        self.assertEqual(len(list(runs.iterdir())), 4)
