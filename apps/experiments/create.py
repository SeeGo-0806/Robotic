"""Create a standalone offline experiment and execute its first trial."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import runpy
import subprocess
import sys

HERE = Path(__file__).resolve().parent
GUARD = HERE.parents[1] / "shared/env_guard.py"
TEMPLATES = HERE / "templates"
P1 = HERE.parents[1] / "projects/grasp/03_inference_deploy/scripts"
COMMON = ("manifest.json", "inputs.json", "events.jsonl", "metrics.json")


def demo(folder):
    """Record the P1 synthetic geometry fixture once, never during replay."""
    from dataclasses import asdict
    import numpy as np
    sys.path.insert(0, str(P1))
    try:
        from location_fixture import fixture
        from location_record import write_trial
        snap, binding, frame, policy, now, pixel = fixture()
        cam = snap.cameras["wrist"]
        mask = np.zeros_like(cam.depth_m, dtype=np.uint8)
        mask[24:41, 44:69] = 1
        cam.rgb[mask > 0] = (200, 110, 30)
        cfg = dict(snapshot=snap.to_state_dict(), binding=binding, frame=frame, policy=asdict(policy),
                   now_s=now, pixel=pixel, interrupt=False, detection={"class_name": "block"})
        write_trial(folder, dict(schema_version=1, source="synthetic", trial_id="demo_001",
                                run_id="synthetic_demo"), cfg,
                    dict(rgb=cam.rgb, depth_m=cam.depth_m, mask=mask),
                    dict(status="success", trial_id="demo_001", duration_s=0, reason=None,
                         surface_m=[.326, -.002, .06], step="location"))
    finally:
        sys.path.pop(0)


def recording(source, dest):
    if source is None:
        return "location", {}
    source = source.resolve(strict=True)
    if dest.resolve().is_relative_to(source):
        raise ValueError("Choose an output outside the input recording")
    kind = "location" if (source / "observation.npz").exists() or (source / "COMMITTED").exists() else "trace"
    names = COMMON + (("COMMITTED", "observation.npz") if kind == "location" else ("task.py.txt",))
    payload = {}
    for name in names:
        path = source / name
        if path.is_symlink() or not path.is_file():
            raise ValueError(f"Missing or linked recording file: {name}")
        payload[name] = path.read_bytes()
    return kind, payload


def generate(dest, template, profile=None, source=None):
    name = dest.name
    if (not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,62}", name)
            or re.fullmatch(r"con|prn|aux|nul|com\d|lpt\d", name, re.I)):
        raise ValueError("Use an English experiment name, e.g. reach_demo")
    if template not in {"joint", "pinch", "replay"}:
        raise ValueError("Unknown template")
    replay = template == "replay"
    if (replay and profile is not None) or (not replay and source is not None):
        raise ValueError("--source is for replay only; --profile is for Mock only")
    config = dict(schema=1, experiment=name, mode="replay" if replay else "mock", task=template)
    if replay:
        kind, data = recording(source, dest)
        config["recording_type"] = kind
    else:
        config.update(profile=profile or "mock6", offset_deg=5)
    files = {
        "task.py": (TEMPLATES / f"{template}.py").read_bytes(),
        "env_guard.py": GUARD.read_bytes(),
        ".gitignore": b"runtime_logs/\n__pycache__/\nrecording/\n",
    }
    files["test_task.py"] = (TEMPLATES / "check_task.py").read_bytes()
    if replay:
        files["replay_worker.py"] = (TEMPLATES / "replay_worker.py").read_bytes()
        if kind == "location":
            for file in ("location_record.py", "offline_location.py", "replay_snapshot.py"):
                files[file] = (P1 / file).read_bytes()
    for file in ("run.py", "README.md"):
        files[file] = (TEMPLATES / file).read_bytes()
    if not replay:
        for file in ("profiles/mock6.json", "profiles/mock7.json"):
            files[file] = (TEMPLATES / file).read_bytes()
    if dest.is_symlink() or (dest.exists() and (not dest.is_dir() or any(dest.iterdir()))):
        raise FileExistsError(f"Refusing to overwrite {dest}. Run its run.py or choose a new path.")
    dest.mkdir(parents=True, exist_ok=True)
    # Claim the project with exclusive creation, including concurrent generators.
    if replay:
        folder = dest / "recording"
        if source is None:
            demo(folder)
        else:
            folder.mkdir()
            for key, blob in data.items():
                with (folder / key).open("xb") as handle:
                    handle.write(blob)
        config["recording"] = {p.name: sha256(p.read_bytes()).hexdigest() for p in sorted(folder.iterdir())}
    else:
        (dest / "profiles").mkdir()
    files["experiment.json"] = (json.dumps(config, indent=2) + "\n").encode()
    for rel, payload in files.items():
        with (dest / rel).open("xb") as handle:
            handle.write(payload)


def main():
    if sys.prefix != sys.base_prefix:
        os.environ.pop("CONDA_DEFAULT_ENV", None)  # Ignore the parent shell in a venv.
    runpy.run_path(str(GUARD))["require_env"](
        ("msdk", ".venv"), task_name="Create offline experiment", allow_remote_linux=True)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--template", choices=("joint", "pinch", "replay"), default="joint")
    parser.add_argument("--profile", choices=("mock6", "mock7"))
    parser.add_argument("--source", type=Path, help="Replay a P1 trial or P2-03 Mock run directory")
    args = parser.parse_args()
    dest = args.directory.absolute()
    try:
        generate(dest, args.template, args.profile, args.source)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(f"Created {dest}", flush=True)
    return subprocess.call([sys.executable, "-I", "-B", "-X", "utf8", str(dest / "run.py")])


if __name__ == "__main__":
    sys.exit(main())
