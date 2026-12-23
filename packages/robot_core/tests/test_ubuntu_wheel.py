"""Offline gate tests. Never spawn a real installer or create a virtual environment."""
import json
from pathlib import Path
from subprocess import CompletedProcess, CalledProcessError
import unittest
from unittest.mock import MagicMock, patch

import verify_ubuntu_wheel as u


class UbuntuGate(unittest.TestCase):
    def setUp(self):
        self.host = dict(system="linux", distro="ubuntu", version="24.04", wsl=False, container=False)
        self.deps = MagicMock()
        self.names = [f"{k}-{v}-cp312-cp312-manylinux_2_28_x86_64.whl" for k, v in u.DEPS.items()]

    def screen(self, names):
        paths = []
        for name in names:
            wheel = MagicMock()
            wheel.name = name
            paths.append(wheel)
        self.deps.glob.return_value = paths
        return u.blockers(self.host, self.deps)

    def test_filename_candidates_only(self):
        self.assertEqual(self.screen(self.names), [])

    def test_other_hosts(self):
        for update in (dict(version="22.04"), dict(distro="debian"), dict(system="win32"),
                       dict(wsl=True), dict(container=True)):
            with self.subTest(update=update), patch.dict(self.host, update):
                self.assertTrue(self.screen(self.names))

    def test_windows_cache_and_wrong_version(self):
        self.assertEqual(len(self.screen([n.replace("manylinux_2_28", "win") for n in self.names])), 3)
        self.assertEqual(len(self.screen([n.replace("2.4.6", "2.4.5") for n in self.names])), 1)
        self.assertEqual(len(self.screen([])), 3)

    def test_corruption(self):
        manifest = {k: u.digest(b"ok") for k in (u.PROBE, u.SCRIPT, "shared/env_guard.py",
                                                  "shared/__init__.py", "requirements.txt")}
        manifest[u.WHEEL] = u.SHA
        def read(path):
            if path.name == "manifest.json":
                return json.dumps(manifest).encode()
            return b"bad" if path.name == u.WHEEL else b"ok"
        with patch.object(Path, "read_bytes", read), self.assertRaisesRegex(ValueError, "Changed file"):
            u.verify_files(Path("kit"))

    def test_wrong_manifest(self):
        with patch.object(Path, "read_bytes", return_value=b"{}"), self.assertRaisesRegex(ValueError, "manifest"):
            u.verify_files(Path("kit"))

    def simulate(self, passed=13, leak=False, fail=False):
        out = Path("simulated").resolve()
        kit = Path("kit").resolve()
        report = dict(passed=passed, import_path=str(out / "venv/lib/robot_core/__init__.py"),
                      sys_path=[str(kit)] if leak else [])
        outputs = ["", "", "OK", "[]", json.dumps(report)]
        calls = []
        def mock_run(argv, **kw):
            calls.append(argv)
            self.assertNotIn("PYTHONPATH", kw["env"])
            self.assertEqual(kw["cwd"], out / "consumer")
            self.assertEqual(argv[1:3], ["-I", "-B"])
            if "install" in argv:
                for flag in ("--no-index", "--no-deps", "--only-binary=:all:", str(kit / u.WHEEL)):
                    self.assertIn(flag, argv)
                self.assertEqual(Path(argv[0]), out / "venv/bin/python")
            if argv[-1] == "-":
                self.assertEqual(kw["input"], b"probe")
            code = 1 if fail and "install" in argv else 0
            return CompletedProcess(argv, code, outputs.pop(0).encode(), b"")
        with patch.object(Path, "mkdir"), patch.object(Path, "open"), \
                patch.object(Path, "read_bytes", return_value=b"probe"), \
                patch.object(u.subprocess, "run", side_effect=mock_run):
            result = u.install(kit, Path("cache"), out)
        self.assertEqual(len(calls), 5)
        return result

    def test_offline_commands(self):
        self.assertEqual(self.simulate()["contract"]["passed"], 13)

    def test_incomplete_or_leaking_consumer(self):
        for case in (dict(passed=12), dict(leak=True)):
            with self.subTest(case=case), self.assertRaises(ValueError):
                self.simulate(**case)

    def test_install_failure(self):
        with self.assertRaises(CalledProcessError):
            self.simulate(fail=True)
