"""Build and test a normal install. Only the parent process may use the workspace."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile
from contextlib import nullcontext
import zipfile

from shared.env_guard import require_env

ROOT = Path(__file__).resolve().parents[1]
PROFILE = "mock_robot_dev.yaml"


def inspect_wheel(wheel):
    with zipfile.ZipFile(wheel) as archive:
        files = archive.namelist()
        resource = f"robot_core/profiles/{PROFILE}"
        expected = (ROOT / "configs" / "profiles" / PROFILE).read_bytes()
        if files.count(resource) != 1 or archive.read(resource) != expected:
            raise ValueError("Missing or changed Mock profile")
        for name in files:
            if name == resource or name.split("/")[0].endswith(".dist-info"):
                continue
            if not (name.startswith("robot_core/") and name.endswith(".py")
                    and (ROOT / name).is_file() and archive.read(name) == (ROOT / name).read_bytes()):
                raise ValueError(f"Unexpected payload: {name}")
        return files


def main():
    require_env("msdk", task_name="P2-01 wheel verification", allow_remote_linux=True)
    parser = argparse.ArgumentParser()
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--d405-only", action="store_true", help="Run just D405 consumer and fake SDK checks")
    scope.add_argument("--synria-only", action="store_true", help="Run just Synria consumer and fake SDK checks")
    parser.add_argument("--wheelhouse", type=Path, help="Local binary dependencies for offline runs")
    parser.add_argument("--keep-work", action="store_true")
    args = parser.parse_args()
    links = ["--no-index", "--find-links", str(args.wheelhouse.resolve())] if args.wheelhouse else []
    env = os.environ.copy()
    for key in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV", "PIP_TARGET", "PIP_PREFIX", "PIP_USER"):
        env.pop(key, None)
    env["PIP_CONFIG_FILE"] = os.devnull
    env["PYTHONNOUSERSITE"] = "1"
    logs = ROOT.parents[1] / "runtime_logs"
    logs.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="p201_evidence_", dir=logs))
    print("Evidence:", out, flush=True)

    scratch = (nullcontext(tempfile.mkdtemp(prefix="p201_", dir=logs)) if args.keep_work
               else tempfile.TemporaryDirectory(prefix="p201_", dir=logs))
    with scratch as td:
        work = Path(td)
        source = work / "source"
        shutil.copytree(ROOT, source, ignore=shutil.ignore_patterns(
            "__pycache__", "*.egg-info", "dist", "build", ".venv", ".git"))
        # Verify that newly added local profiles are not included by a wildcard.
        (source / "configs/profiles/local_only.yaml").write_text("robot_id: local", encoding="utf-8")

        def run(py, *args, cwd=work, stdin=None):
            result = subprocess.run([str(py), "-I", "-B", "-X", "utf8", *args], env=env,
                                    input=stdin, cwd=cwd, stdout=subprocess.PIPE, check=True)
            return result.stdout.decode("utf-8", errors="replace").strip()

        def create_env(name):
            directory = work / name
            run(sys.executable, "-m", "venv", str(directory))
            return directory / ("Scripts/python.exe" if os.name == "nt" else "bin/python")

        pip = ["-m", "pip", "--isolated", "--disable-pip-version-check"]
        builder = create_env("build_env")
        run(builder, *pip, "install", *links, "--only-binary=:all:", "--upgrade", "setuptools>=64", "wheel")
        run(builder, *pip, "wheel", *links, "--no-build-isolation", "--no-deps",
            "--wheel-dir", str(out), str(source))
        wheel, = out.glob("*.whl")
        files = inspect_wheel(wheel)
        clean = create_env("consumer")
        run(clean, *pip, "install", *links, "--only-binary=:all:", str(wheel))
        check = run(clean, *pip, "check")
        probe = (ROOT / "tests/wheel_contract.py").read_bytes()
        # Never add the repository or test directory to the consumer's sys.path.
        cwd = work / "unrelated" / "nested"
        cwd.mkdir(parents=True)
        selection = []
        if args.d405_only or args.synria_only:
            device = "d405" if args.d405_only else "synria"
            fixture = f"test_{device}_boundary.py"
            shutil.copyfile(ROOT / "tests" / fixture, cwd / fixture)
            selection = [f"--{device}-only"]
        report = json.loads(run(clean, "-", *selection, cwd=cwd, stdin=probe))
        workspace = ROOT.parents[1]
        if {workspace, ROOT, workspace / "apps"} & {Path(p).resolve() for p in report["sys_path"]}:
            raise RuntimeError("Source directory leaked into consumer sys.path")
        if not selection:
            # Use the same installed artifact for all checks. Leave the frozen
            # 046 consumer contract (also used in Ubuntu preflight) untouched.
            report["extra_checks"] = {}
            for device in ("d405", "synria"):
                fixture = f"test_{device}_boundary.py"
                shutil.copyfile(ROOT / "tests" / fixture, cwd / fixture)
                extra = json.loads(run(clean, "-", f"--{device}-only", cwd=cwd, stdin=probe))
                if extra["import_path"] != report["import_path"]:
                    raise RuntimeError("Installed package changed between checks")
                report["extra_checks"][device] = extra["passed"]
            safety_probe = (ROOT / "tests/wheel_table_guard.py").read_bytes()
            report["extra_checks"]["table_guard"] = json.loads(
                run(clean, "-", cwd=cwd, stdin=safety_probe))
        evidence = {
            "scope": f"{device}_only" if selection else "base",
            "wheel": wheel.name, "sha256": hashlib.sha256(wheel.read_bytes()).hexdigest(),
            "files": files, "platform": platform.platform(), "python": sys.version,
            "builder": json.loads(run(builder, *pip, "list", "--format=json")),
            "consumer": json.loads(run(clean, *pip, "list", "--format=json")),
            "pip_check": check, **report,
        }
        (out / "evidence.json").write_text(json.dumps(evidence, indent=2), encoding="utf-8")
        print("PASS", wheel.name, evidence["sha256"], report["import_path"])


if __name__ == "__main__":
    main()
