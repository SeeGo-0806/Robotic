"""Offline check for changes to manual evidence after profile generation."""
import hashlib
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import yaml
from shared.env_guard import require_env

require_env("msdk")
M1 = Path(__file__).resolve().parents[1] / "01_camera_calibration"
sys.path[:0] = [str(M1), str(M1 / "tests")]
import test_m1_camera_and_calib as fixtures
from calibration.profile_io import (
    compute_intrinsics_sha256, load_camera_profile, save_camera_profile,
    sync_profile_to_workbench, validate_profile_for_capture,
)


def probe(tmp):
    base = fixtures._make_verified_ready_profile(
        serial="OTHER", mount_id="wrist_link6", mount_revision="rev_attested"
    )
    baseline = save_camera_profile(base, tmp / "base.yaml")
    sample = fixtures.HAND_EYE_SAMPLES_JSON
    evidence = tmp / "test_only.yaml"
    record = dict(
        samples_file_sha256=hashlib.sha256(sample.read_bytes()).hexdigest(),
        camera_serial="OTHER", mount_id="wrist_link6", mount_revision="rev_attested",
        mount_mode="eye_in_hand", intrinsics_sha256=compute_intrinsics_sha256(base.intrinsics),
        verified_by="unit_test_only", verified_at="2026-12-16T13:35:00",
        verification_note="Temporary offline fixture only",
    )
    evidence.write_text(yaml.safe_dump(record), encoding="utf8")
    subprocess.run([
        sys.executable, "-B", str(fixtures.CALIB_CLI), "--mode", "eye-in-hand",
        "--from-json", str(sample), "--base-profile", str(baseline),
        "--attestation-file", str(evidence), "--out-dir", str(tmp),
    ], cwd=M1, check=True, stdout=subprocess.DEVNULL)
    for state in ("original", "modified", "missing"):
        if state == "modified":
            record["mount_revision"] = "different"
            evidence.write_text(yaml.safe_dump(record), encoding="utf8")
        if state == "missing":
            evidence.rename(tmp / "moved.yaml")
        try:
            profile = load_camera_profile(tmp / "camera_profile.yaml")
        except ValueError as exc:
            print(state, "load rejected", exc)
            continue
        matches = evidence.exists() and (
            hashlib.sha256(evidence.read_bytes()).hexdigest() == profile.extrinsics.attestation_sha256
        )
        ready, _ = validate_profile_for_capture(profile)
        target = tmp / (state + ".yaml")
        try:
            sync_profile_to_workbench(profile, target)
        except ValueError:
            pass
        print(state, "matches:", matches, "ready:", ready, "written:", target.exists())


if __name__ == "__main__":
    with TemporaryDirectory() as directory:
        probe(Path(directory))
