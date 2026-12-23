"""Offline smoke test of this project's current configuration."""
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parent


class Experiment(unittest.TestCase):
    def test_default_profile(self):
        proc = subprocess.run([sys.executable, "-I", "-B", "-X", "utf8", str(ROOT / "run.py")],
                              capture_output=True, encoding="utf8", timeout=30)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        out = Path(next(s[4:] for s in proc.stdout.splitlines() if s.startswith("run=")))
        manifest = json.loads((out / "manifest.json").read_bytes())
        mode = json.loads((ROOT / "experiment.json").read_bytes())["mode"]
        self.assertEqual(manifest["source"], mode)
        if mode == "replay":
            metrics = json.loads((out / "metrics.json").read_bytes())
            self.assertEqual(metrics["actions"], 0)
            self.assertEqual(metrics["result"]["hardware_calls"], 0)
            self.assertTrue(manifest["parent_run_id"])
        self.assertEqual(manifest["status"], "passed")
        self.assertEqual(manifest["inputs_sha256"], hashlib.sha256((out / "inputs.json").read_bytes()).hexdigest())
        self.assertEqual(json.loads((out / "metrics.json").read_bytes())["successes"], 1)


if __name__ == "__main__":
    if sys.prefix != sys.base_prefix:
        os.environ.pop("CONDA_DEFAULT_ENV", None)
    runpy.run_path(str(ROOT / "env_guard.py"))["require_env"](
        ("msdk", ".venv"), task_name="Offline trial smoke test", allow_remote_linux=True)
    unittest.main()
