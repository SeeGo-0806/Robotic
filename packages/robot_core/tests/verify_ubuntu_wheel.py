"""Package and verify the accepted 046 wheel offline. No rebuild or system install."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

HERE = Path(__file__).resolve().parent
WHEEL = "robot_core-1.0.1-py3-none-any.whl"
SHA = "c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909"
PROBE = "wheel_contract.py"
SCRIPT = "verify_ubuntu_wheel.py"
DEPS = {"numpy": "2.4.6", "scipy": "1.17.1", "pyyaml": "6.0.5"}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def prepare(source, dest):
    wheel = (source / WHEEL).read_bytes()
    meta = json.loads((source / "evidence.json").read_bytes())
    versions = {p["name"].lower(): p["version"] for p in meta["consumer"]}
    if (digest(wheel) != SHA or meta["sha256"] != SHA or meta["wheel"] != WHEEL
            or meta["scope"] != "base" or meta["passed"] != 13
            or any(versions.get(k) != v for k, v in DEPS.items())):
        raise ValueError("Wrong 046 artifact or consumer baseline")
    files = {WHEEL: wheel, PROBE: (HERE / PROBE).read_bytes(),
             SCRIPT: (HERE / SCRIPT).read_bytes(),
             "shared/env_guard.py": (HERE.parents[2] / "shared/env_guard.py").read_bytes(),
             "shared/__init__.py": b"",
             "requirements.txt": "".join(f"{k}=={v}\n" for k, v in DEPS.items()).encode()}
    dest.mkdir(parents=True, exist_ok=False)
    (dest / "shared").mkdir()
    for name, data in files.items():
        (dest / name).write_bytes(data)
    hashes = {k: digest(v) for k, v in files.items()}
    (dest / "manifest.json").write_text(json.dumps(hashes, indent=2), encoding="utf8")
    return hashes


def verify_files(folder):
    manifest = json.loads((folder / "manifest.json").read_bytes())
    expected = {WHEEL, PROBE, SCRIPT, "shared/env_guard.py", "shared/__init__.py", "requirements.txt"}
    if set(manifest) != expected or manifest[WHEEL] != SHA:
        raise ValueError("Unexpected bundle manifest")
    for name, sha in manifest.items():
        if digest((folder / name).read_bytes()) != sha:
            raise ValueError("Changed file: " + name)
    return manifest


def host():
    linux = sys.platform == "linux"
    release = platform.freedesktop_os_release() if linux else {}
    return dict(system=sys.platform, distro=release.get("ID"), version=release.get("VERSION_ID"),
                kernel=platform.release(), machine=platform.machine(), python=sys.version,
                wsl=bool(os.getenv("WSL_INTEROP") or "microsoft" in platform.release().lower()),
                container=bool(os.getenv("container") or (linux and any(Path(s).exists()
                    for s in ("/.dockerenv", "/run/.containerenv", "/run/systemd/container")))))


def blockers(h, deps):
    issues = []
    if (h["system"], h["distro"], h["version"]) != ("linux", "ubuntu", "24.04"):
        issues.append("requires Ubuntu 24.04")
    if h["wsl"] or h["container"]:
        issues.append("WSL/container detected")
    # Filename screening only. pip resolves actual interpreter, ABI and platform compatibility.
    names = [p.name.lower() for p in deps.glob("*.whl") if p.is_file()]
    for k, v in DEPS.items():
        if not any(n.startswith(f"{k}-{v}-") and "linux" in n.split("-")[-1] for n in names):
            issues.append(f"missing Linux wheel: {k}=={v}")
    return issues


def install(folder, deps, out):
    env = {k: v for k, v in os.environ.items()
           if not k.startswith(("PYTHON", "PIP_")) and k != "VIRTUAL_ENV"}
    env["PIP_CONFIG_FILE"] = os.devnull
    work = out / "consumer"
    work.mkdir()

    def run(python, *args, stdin=None):
        command = [str(python), "-I", "-B", "-X", "utf8", *args]
        proc = subprocess.run(command, input=stdin, capture_output=True, cwd=work, env=env, timeout=240)
        with (out / "commands.jsonl").open("a", encoding="utf8") as log:
            print(json.dumps(dict(argv=command, code=proc.returncode,
                                  stdout=proc.stdout.decode("utf8", "replace"),
                                  stderr=proc.stderr.decode("utf8", "replace"))), file=log)
        proc.check_returncode()
        return proc.stdout.decode("utf8")

    run(sys.executable, "-S", "-m", "venv", str(out / "venv"))
    python = out / "venv/bin/python"
    pip = ["-m", "pip", "--isolated", "--disable-pip-version-check", "--no-cache-dir"]
    run(python, *pip, "install", "--no-index", "--only-binary=:all:", "--no-deps",
        "--find-links", str(deps), "--report", str(out / "install.json"),
        str(folder / WHEEL), *(f"{k}=={v}" for k, v in DEPS.items()))
    check = run(python, *pip, "check")
    packages = json.loads(run(python, *pip, "list", "--format=json"))
    report = json.loads(run(python, "-", stdin=(folder / PROBE).read_bytes()))
    if (report["passed"] != 13 or not Path(report["import_path"]).resolve().is_relative_to(out / "venv")
            or folder in {Path(s).resolve() for s in report["sys_path"]}):
        raise ValueError("Incomplete or contaminated consumer")
    return dict(pip_check=check, packages=packages, contract=report)


def main():
    if not (sys.flags.isolated and sys.flags.no_site and sys.dont_write_bytecode):
        raise SystemExit("Run with python -I -S -B")
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--prepare", type=Path, metavar="EVIDENCE_DIR")
    modes.add_argument("--check", type=Path, metavar="WHEELHOUSE")
    modes.add_argument("--run", type=Path, metavar="WHEELHOUSE")
    parser.add_argument("--out", type=Path, required=True, help="New output directory")
    args = parser.parse_args()
    sys.path.insert(0, str(HERE.parents[2] if args.prepare else HERE))
    from shared.env_guard import require_env
    require_env("msdk", task_name="Ubuntu wheel portability", allow_remote_linux=True)
    out = args.out.resolve()
    if args.prepare:
        print(json.dumps(prepare(args.prepare, out), indent=2))
        return 0
    out.mkdir(parents=True, exist_ok=False)
    evidence = dict(status="blocked", native_host_verified=False, wheel_sha256=SHA)
    try:
        evidence["files"] = verify_files(HERE)
        deps = (args.run or args.check).resolve()
        evidence["host"] = host()
        evidence["issues"] = blockers(evidence["host"], deps)
        if evidence["issues"]:
            return 2
        if args.check:
            evidence["status"] = "preflight_only"
        else:
            evidence.update(install(HERE, deps, out))
            evidence["status"] = "ubuntu_userland_mock_pass"
        return 0
    except Exception as exc:
        evidence["error"] = f"{type(exc).__name__}: {exc}"
        return 1
    finally:
        payload = json.dumps(evidence, indent=2)
        (out / "result.json").write_text(payload, encoding="utf8")
        print(payload)


if __name__ == "__main__":
    sys.exit(main())
