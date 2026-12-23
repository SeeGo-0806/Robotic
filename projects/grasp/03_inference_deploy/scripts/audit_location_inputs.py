"""Read-only P1 timing inventory. No command or device interfaces."""
import csv
import hashlib
import json
from datetime import datetime
from pathlib import Path

import numpy as np
from shared.env_guard import require_env

ROOT = Path(__file__).resolve().parents[4]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cadence(times, indices):
    dt = np.diff(times)
    gaps = np.diff(indices)
    if len(dt) == 0 or len(dt) != len(gaps) or min(dt) <= 0 or min(gaps) <= 0:
        raise ValueError("nonmonotonic stream")
    per_frame = dt / gaps
    return dict(gaps=int(sum(gaps-1)), period_s=float(np.median(per_frame)),
                jitter_std_ms=float(np.std(per_frame)*1000))


def audit():
    raw = ROOT / "projects/grasp/01_data_collection/raw/20261210_grasp_v1"
    with (raw / "metadata.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    dt = []
    prev = {}
    pairs = 0
    for row in rows:
        stamp = datetime.strptime(row["timestamp"], "%Y%m%d_%H%M%S")
        session = row["session_id"]
        if session in prev:
            dt.append((stamp-prev[session]).total_seconds())
        prev[session] = stamp
        filename = Path(row["filename"]).name
        pairs += int((raw/"images"/filename).is_file() and
                     (raw/"depth_npy"/Path(filename).with_suffix(".npy")).is_file())
    assert not {"robot_timestamp_s", "camera_timestamp_s"}.intersection(rows[0])
    result = dict(metadata_sha256=digest(raw/"metadata.csv"), rows=len(rows), pairs=pairs,
                  sessions=len(prev), unsynchronized=len(rows),
                  saved_interval_s_median=float(np.median(dt)),
                  saved_interval_s_std=float(np.std(dt)), real_skew_ms=None, real_drops=None,
                  real_jitter_ms=None, synthetic=[])
    archive = ROOT / "projects/auto_real2sim/workspace_runs"
    for manifest in sorted(archive.glob("m3_verify_*/synthetic_capture/capture_manifest.json")):
        doc = json.loads(manifest.read_text(encoding="utf-8"))
        frames = [f for f in doc["frames"] if f["role"] == "synthetic_capture_frame"]
        assert doc["dry_run"] and frames
        indices, times, skew = [], [], []
        for f in frames:
            for key in ("rgb", "depth_m"):
                path = (manifest.parent / f[key+"_path"]).resolve()
                assert path.is_relative_to(manifest.parent.resolve()) and digest(path) == f[key+"_sha256"]
            assert f["time_base"] == "unix_epoch_s"
            indices.append(int(f["frame_id"].split("_orbit_")[0].split("_")[-1]))
            times.append(f["timestamp_s"])
            skew.append(abs(f["timestamp_s"]-f["robot_timestamp_s"])*1000)
        result["synthetic"].append(dict(run_id=doc["run_id"], sha256=digest(manifest),
            frames=len(frames), max_skew_ms=max(skew), **cadence(times, indices)))
    assert result["synthetic"] and cadence([1,2,4], [0,1,3])["gaps"] == 1
    return result


if __name__ == "__main__":
    require_env("msdk", task_name="P1-01 archive audit")
    print(json.dumps(audit(), indent=2))
