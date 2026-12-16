"""Offline diagnostics. Run from 01_camera_calibration with msdk -B."""
import copy
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from shared.env_guard import require_env

require_env("msdk")
ROOT = Path(__file__).resolve().parents[1]
M1 = ROOT / "01_camera_calibration"
sys.path[:0] = [str(M1), str(M1 / "tests")]
import test_m1_camera_and_calib as fixtures
from calibration.hand_eye_solver import UnifiedHandEyeCalibrator
from calibration.profile_io import (
    import_extrinsic_from_workbench, load_camera_profile, save_camera_profile,
    sync_profile_to_workbench, validate_profile_for_capture,
)


def check(label, profile, directory):
    path = directory / (label + ".yaml")
    try:
        ready = validate_profile_for_capture(profile)[0]
        sync_profile_to_workbench(profile, path)
    except ValueError as exc:
        print(label, "rejected:", exc)
        return
    print(label, "RGB-D ready:", ready, "sync: accepted")
    return path


def review(tmp):
    old = ROOT / "workspace_runs/m1_1_verify_ready/camera_profile.yaml"
    check("previous_ready", load_camera_profile(old), tmp)
    base = fixtures._make_verified_ready_profile(
        serial="OTHER", mount_id="wrist_link6", mount_revision="rev_other"
    )
    solver = UnifiedHandEyeCalibrator(mount_mode="eye_in_hand")
    solver.load_samples_json(ROOT.parents[1] / "hardware/calibration/hand_eye_samples.json")
    legacy = copy.deepcopy(base)
    try:
        legacy.extrinsics = solver.solve(
            camera_serial_bound="OTHER", mount_id="wrist_link6", mount_revision="rev_other"
        ).extrinsics
        check("direct_legacy", legacy, tmp)
    except ValueError as exc:
        print("direct_legacy rejected:", exc)

    v2 = fixtures._create_synthetic_v2_samples(
        tmp / "samples.json", profile=base, mount_mode="eye_in_hand",
        mount_id="wrist_link6", mount_revision="rev_other"
    )
    for case in ("matched", "remounted", "metadata_only"):
        current = copy.deepcopy(base)
        if case == "remounted":
            current.mount["mount_revision"] = current.extrinsics.mount_revision = "new"
        if case == "metadata_only":
            data = json.loads(v2.read_text(encoding="utf8"))
            data["provenance"]["mount_revision"] = "changed"
            v2.write_text(json.dumps(data), encoding="utf8")
        out = tmp / case
        baseline = save_camera_profile(current, tmp / "base.yaml")
        proc = subprocess.run([
            sys.executable, "-B", str(fixtures.CALIB_CLI), "--mode", "eye-in-hand",
            "--from-json", str(v2), "--base-profile", str(baseline), "--out-dir", str(out)
        ], cwd=M1, capture_output=True)
        if proc.returncode:
            print(case, "CLI exit", proc.returncode, proc.stderr[-300:])
            continue
        profile = load_camera_profile(out / "camera_profile.yaml")
        print(case, "base/output revision:", current.mount["mount_revision"],
              profile.mount["mount_revision"])
        wb = check(case, profile, tmp)
        if case == "matched" and wb:
            print("serial_only:", import_extrinsic_from_workbench(wb, expected_serial="OTHER")[1])
            for label, key, value in [
                ("empty_hash", "samples_sha256", ""),
                ("negative_error", "rmse_mm", -1),
                ("large_error", "rmse_mm", 999),
            ]:
                variant = copy.deepcopy(profile)
                setattr(variant.extrinsics, key, value)
                check(label, variant, tmp)


if __name__ == "__main__":
    with TemporaryDirectory() as directory:
        review(Path(directory))
