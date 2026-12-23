"""One offline trial. Configuration never selects a module or an SDK."""
import argparse
from datetime import datetime, timezone
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import platform
import re
import runpy
import subprocess
import sys
import time
from uuid import uuid4

ROOT = Path(__file__).resolve().parent


def utc():
    return datetime.now(timezone.utc).isoformat()


def encode(value):
    return json.dumps(value, allow_nan=False, ensure_ascii=False, sort_keys=True)


def unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate field {key}")
        result[key] = value
    return result


def file_hash(path):
    return sha256(path.read_bytes()).hexdigest()


def comparable(folder):
    """Read saved observations only. No task execution or configuration lookup."""
    m = json.loads((folder / "manifest.json").read_bytes(), object_pairs_hook=unique)
    if m["schema_version"] != 1 or m["source"] not in ("mock", "replay") or m["status"] != "passed":
        raise ValueError("only completed offline successes can be compared")
    for name, field in (("task.py.txt", "task"), ("inputs.json", "inputs"),
                        ("metrics.json", "metrics"), ("events.jsonl", "events")):
        if file_hash(folder / name) != m[field + "_sha256"]:
            raise ValueError(f"digest mismatch: {name}")
    events = [json.loads(row) for row in (folder / "events.jsonl").read_bytes().splitlines()]
    metrics = json.loads((folder / "metrics.json").read_bytes())
    if m["source"] == "replay":
        result = metrics["result"]
        if (len(events) != 2 or metrics["actions"] != 0 or metrics["successes"] != 1
                or result["hardware_calls"] != 0 or result["parent_run_id"] != m["parent_run_id"]
                or any(e["trial_id"] != m["run_id"] or e["step"] != "replay" for e in events)
                or events[-1]["status"] != "passed"
                or any(events[0][k] != v for k, v in result.items())):
            raise ValueError("inconsistent replay record")
        keys = ("experiment", "task", "task_sha256", "runner_sha256", "inputs_sha256",
                "profile", "source", "parent_run_id", "worker_files")
        return dict({k: m[k] for k in keys}, result=result)
    if (any(e["trial_id"] != m["run_id"] for e in events)
            or len(events) < 4 or events[0]["step"] != "connect" or not events[0].get("ok")
            or any(e["step"] != "action" for e in events[1:-2])
            or events[-2]["step"] != "cleanup" or not events[-2]["ok"]
            or events[-1]["step"] != "shutdown" or events[-1]["status"] != "passed"
            or metrics["successes"] != 1 or metrics["interrupted"]):
        raise ValueError("inconsistent trial record")
    actions = [{k: v for k, v in e.items() if k not in {"time_utc", "action_id", "trial_id"}}
               for e in events if e["step"] == "action"]
    if not actions or len(actions) != metrics["actions"]:
        raise ValueError("missing actions")
    signature = {k: m[k] for k in ("experiment", "task", "task_sha256", "runner_sha256",
                                   "inputs_sha256", "adapter", "dof")}
    return dict(signature, actions=actions, result=metrics["result"])


def read_object(path, hashes):
    data = path.read_bytes()
    hashes[path.relative_to(ROOT).as_posix()] = sha256(data).hexdigest()
    obj = json.loads(data, object_pairs_hook=unique)
    if not isinstance(obj, dict):
        raise ValueError(f"{path.name} must be an object")
    encode(obj)
    return obj


def validate(cfg, task, override):
    if set(cfg) != {"schema", "experiment", "mode", "task", "profile", "offset_deg"}:
        raise ValueError("expected schema, experiment, mode, task, profile and offset_deg")
    if type(cfg["schema"]) is not int or cfg["schema"] != 1 or cfg["task"] != task["NAME"]:
        raise ValueError("schema or task mismatch")
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,62}", cfg["experiment"]):
        raise ValueError("invalid experiment name")
    if cfg["mode"] != "mock":
        raise ValueError("only mock is supported; no fallback")
    offset = cfg["offset_deg"]
    if type(offset) not in (int, float) or not math.isfinite(offset) or abs(offset) > 180:
        raise ValueError("offset_deg must be finite within [-180,180]")
    name = cfg["profile"] if override is None else override
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,62}", name):
        raise ValueError("invalid profile name")
    return name


def assemble(profile, required):
    from robot_core import RobotPlatform, TaskDeviceRequirements
    from robot_core.adapters.mock_sim import MockArmAdapter, MockGripperAdapter

    class SevenAxisMock(MockArmAdapter):
        def __init__(self):
            super().__init__(dof=7, home_deg=[0.0] * 7)

    if set(profile) - {"arm", "gripper"}:
        raise ValueError("unexpected device or adapter parameters")
    for device, expected in required.items():
        if device not in profile:
            raise ValueError(f"missing device: {device}")
        if expected is not None and profile[device] != expected:
            raise ValueError(f"{device} requires {expected}, got {profile[device]}")
    arms = {"mock_arm": (MockArmAdapter, 6), "mock_seven": (SevenAxisMock, 7)}
    if profile.get("arm") not in arms:
        raise ValueError("arm requires mock_arm or mock_seven")
    if "gripper" in profile and profile["gripper"] != "mock_parallel":
        raise ValueError("gripper requires mock_parallel")
    req = TaskDeviceRequirements(require_arm=True, require_gripper="gripper" in required)
    factory, expected_dof = arms[profile["arm"]]
    arm = factory()
    grip = MockGripperAdapter() if req.require_gripper else None
    return RobotPlatform(robot_id=profile["arm"], arm=arm, gripper=grip), req, expected_dof


def replay_trial(cfg, override, manifest):
    if override is not None:
        raise ValueError("Replay cannot select a device profile")
    if (set(cfg) != {"schema", "experiment", "mode", "task", "recording_type", "recording"}
            or type(cfg["schema"]) is not int or cfg["schema"] != 1
            or cfg["mode"] != "replay" or cfg["task"] != "replay"
            or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]{0,62}", cfg["experiment"])
            or cfg["recording_type"] not in ("location", "trace")
            or not isinstance(cfg["recording"], dict)):
        raise ValueError("invalid Replay configuration")
    worker = ROOT / "replay_worker.py"
    files = [worker, ROOT / "task.py"]
    if cfg["recording_type"] == "location":
        files.extend(ROOT / f for f in ("replay_snapshot.py", "location_record.py", "offline_location.py"))
    manifest["worker_files"] = {p.name: file_hash(p) for p in files}
    proc = subprocess.run([sys.executable, "-I", "-B", "-X", "utf8", str(worker)],
                          input=encode(cfg), encoding="utf8", capture_output=True, cwd=ROOT, timeout=45)
    if proc.returncode:
        raise RuntimeError(proc.stderr.strip()[-1200:] or "replay worker failed")
    if any(file_hash(p) != manifest["worker_files"][p.name] for p in files):
        raise RuntimeError("Replay code changed during execution")
    result = json.loads(proc.stdout, object_pairs_hook=unique)
    if (not result["parent_run_id"] or result["hardware_calls"] != 0 or result["samples"] < 1
            or result["input_source"] != {"trace": "mock", "location": "synthetic"}[cfg["recording_type"]]):
        raise ValueError("invalid replay feedback")
    manifest["parent_run_id"] = result["parent_run_id"]
    return result


def trial(override):
    started = time.monotonic()
    run_id = uuid4().hex
    out = ROOT / "runtime_logs/runs" / run_id
    out.mkdir(parents=True)
    print(f"run={out}", flush=True)
    replay = (ROOT / "replay_worker.py").is_file() or (ROOT / "recording").exists()
    source = "replay" if replay else "mock"
    manifest = dict(schema_version=1, run_id=run_id, started=utc(), source=source,
                    python=sys.version, os=platform.system(), status="incomplete")
    inputs = dict(profile_override=override, files={})
    actions = []
    events = out / "events.jsonl"
    events.touch(exist_ok=False)

    def event(step, **data):
        with events.open("a", encoding="utf8") as stream:
            print(encode(dict(step=step, trial_id=run_id, time_utc=utc(), **data)), file=stream)

    def record(action, **command):
        actions.append(action.action_id)
        event("action", action_id=action.action_id, action=action.action_type,
              source=action.source.value, status=action.status.value,
              completion=action.completion_level.value, error=action.error_code.value, command=command)
        if action.source != core.ActionSource.MOCK or not action.succeeded:
            raise RuntimeError(f"{action.action_type}: {action.status.value} {action.error_code.value}")

    stage, status, error, result = "configuration", "failed", "", None
    bot = None
    try:
        task_bytes = (ROOT / "task.py").read_bytes()
        (out / "task.py.txt").write_bytes(task_bytes)
        manifest["task_sha256"] = sha256(task_bytes).hexdigest()
        manifest["runner_sha256"] = file_hash(Path(__file__))
        cfg = read_object(ROOT / "experiment.json", inputs["files"])
        inputs["config"] = {k: v for k, v in cfg.items()
                            if k in {"schema", "experiment", "mode", "task", "profile", "offset_deg", "recording_type", "recording"}}
        if replay:
            stage = "replay"
            manifest.update(task="replay", profile=cfg.get("recording_type"), experiment=cfg.get("experiment"))
            result = replay_trial(cfg, override, manifest)
            event("replay", **result)
        else:
            task = runpy.run_path(str(ROOT / "task.py"))
            if (ROOT / "task.py").read_bytes() != task_bytes:
                raise RuntimeError("task changed while loading")
            name = validate(cfg, task, override)
            manifest.update(experiment=cfg["experiment"], task=task["NAME"], profile=name)
            stage = "profile"
            profile = read_object(ROOT / "profiles" / (name + ".json"), inputs["files"])
            inputs["devices"] = {k: v for k, v in profile.items() if k in {"arm", "gripper"}}
            stage = "admission"
            import robot_core as core
            manifest["core_path"] = str(core.__file__)
            bot, req, expected_dof = assemble(profile, task["REQUIRES"])
            manifest["adapter"] = type(bot.arm).__name__
            with bot:
                stage = "connect"
                ready = bot.connect_with_requirements(req)
                event(stage, ok=ready.ok, devices=ready.to_message_report())
                if not ready.ok:
                    raise RuntimeError(str(ready.failed_required))
                state = bot.arm.get_state()
                manifest["dof"] = state.dof
                if not state.connected or state.dof != expected_dof or len(state.joint_positions_deg) != expected_dof:
                    raise ValueError(f"arm feedback inconsistent with {expected_dof}-axis profile")
                stage = "task"
                result = task["execute"](bot, cfg["offset_deg"], record)
                if not actions or not isinstance(result, dict) or not result:
                    raise ValueError("missing task feedback")
                encode(result)
                stage = "shutdown"
            if bot.last_shutdown_result is None or not bot.last_shutdown_result.ok:
                raise RuntimeError("incomplete shutdown")
        status = "passed"
    except (Exception, KeyboardInterrupt) as exc:
        if isinstance(exc, KeyboardInterrupt):
            status = "interrupted"
        error = f"{type(exc).__name__}: {exc}"
        result = None
    if bot is not None and bot.last_shutdown_result is not None:
        event("cleanup", ok=bot.last_shutdown_result.ok)
    event(stage, status=status, error=error)
    payload = encode(inputs).encode()
    (out / "inputs.json").write_bytes(payload)
    metrics = dict(attempts=1, successes=int(status == "passed"), actions=len(actions), result=result,
                   elapsed_s=time.monotonic() - started, interrupted=status == "interrupted")
    (out / "metrics.json").write_text(encode(metrics), encoding="utf8")
    manifest.update(metrics_sha256=file_hash(out / "metrics.json"), events_sha256=file_hash(events))
    manifest.update(status=status, stage=stage, error=error, finished=utc(), inputs_sha256=sha256(payload).hexdigest())
    note = ""
    if replay and result:
        kind = "合成定位观测" if result["input_source"] == "synthetic" else "Mock 动作记录"
        note = (f"回放来源为{kind}，父运行 `{result['parent_run_id']}`。"
                f"本次复核 {result['samples']} 个观测或步骤，未下发动作。\n\n")
    report = (f"# {source.title()} 离线实验 · {status}\n\n运行编号 `{run_id}`\n\n{note}"
              f"| 任务 | 档案 | 自由度 | 动作数 | 结束阶段 |\n|---|---|---|---|---|\n"
              f"| {manifest.get('task', '-')} | {manifest.get('profile', '-')} | "
              f"{manifest.get('dof', '-')} | {len(actions)} | {stage} |\n\n"
              f"```text\n{error or encode(result)}\n```\n\n"
              "[输入](inputs.json) · [事件](events.jsonl) · [指标](metrics.json) · [清单](manifest.json)\n\n"
              "仅为离线模拟或只读复算，不代表物理到位、定位精度或真实抓取。\n")
    (out / "report.md").write_text(report, encoding="utf8")
    # Publish the completion marker last. Runs without a manifest are incomplete.
    pending = out / "manifest.partial"
    pending.write_text(encode(manifest), encoding="utf8")
    pending.rename(out / "manifest.json")
    print(f"{source} {status} {stage} {error}\n{out / 'report.md'}")
    return 0 if status == "passed" else (130 if status == "interrupted" else 1)


if __name__ == "__main__":
    if sys.prefix != sys.base_prefix:
        os.environ.pop("CONDA_DEFAULT_ENV", None)
    runpy.run_path(str(ROOT / "env_guard.py"))["require_env"](
        ("msdk", ".venv"), task_name="Offline experiment", allow_remote_linux=True)
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--profile", help="Name in profiles/, e.g. mock7")
    modes.add_argument("--compare", type=Path, nargs=2, metavar=("LEFT", "RIGHT"),
                       help="Read two saved runs without executing a task")
    args = parser.parse_args()
    if args.compare:
        try:
            left, right = map(comparable, args.compare)
        except (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError) as exc:
            parser.error(str(exc))
        changed = sorted(key for key in left.keys() | right.keys()
                         if key not in left or key not in right or left[key] != right[key])
        print(encode(dict(match=not changed, differences=changed)))
        sys.exit(int(bool(changed)))
    sys.exit(trial(args.profile))
