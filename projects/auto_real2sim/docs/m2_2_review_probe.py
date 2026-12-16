"""M2.2 offline review. No devices, controller imports or writes to run artifacts."""
from copy import deepcopy
from pathlib import Path
import sys
import numpy as np
from shared.env_guard import require_env

require_env("msdk")
ROOT = Path(__file__).resolve().parents[1]
M2 = ROOT / "02_safe_auto_capture"
sys.path.insert(0, str(M2))
from capture_core import manifest_io as io
from capture_core.motion_backend import StudioSCurveDryRunBackend


def validate(doc):
    return io.validate_manifest_for_execution(
        doc, trusted_profile_path=ROOT / "workspace_runs/m2_synth_profile/camera_profile.yaml",
        trusted_config_path=M2 / "configs/default_safe_capture.yaml",
    )[0]


def consistency(doc):
    print("original", validate(doc))
    for case in ("missing_step", "missing_speed", "zero_speed", "sample_count",
                 "late_frame", "late_frame_relaxed", "small_gap", "small_gap_relaxed"):
        d = deepcopy(doc)
        tr = d.transitions[0]
        if case == "missing_step":
            tr.pop("max_actual_sample_step_deg")
        if case == "missing_speed":
            tr.pop("speed_param")
        if case == "zero_speed":
            tr["speed_param"] = 0
        if case == "sample_count":
            tr["samples_checked"] = tr["samples_planned"] = 1
        if case.startswith("late_frame"):
            d.frames[0]["robot_timestamp_s"] = d.frames[0]["timestamp_s"] + 1.0
            if case.endswith("relaxed"):
                d.provenance_bindings["sync_policy"]["max_timestamp_skew_ms"] = 1500
        if case.startswith("small_gap"):
            tr["min_table_geom_dist_mm"] = 1.0
            d.planning_summary["min_table_geom_dist_mm"] = 1.0
            if case.endswith("relaxed"):
                d.planning_summary["table_contact_margin_mm"] = 0.5
        print(case, "accepted", validate(d))


def scan(doc):
    planner = StudioSCurveDryRunBackend()
    worst = (0.0, 0, 0)
    runs = 0
    for speed in range(5, 51):
        for idx, tr in enumerate(doc.transitions):
            plan = planner.plan_segment(tr["from_id"], tr["to_id"], tr["q_start_deg"],
                                        tr["q_end_deg"], speed=speed, max_single_step_deg=20)
            q = np.vstack([np.deg2rad(tr["q_start_deg"]), plan.sample_points_rad])
            step = float(np.abs(np.rad2deg(np.diff(q, axis=0))).max())
            if not np.allclose(np.rad2deg(q[-1]), tr["q_end_deg"], atol=1e-6, rtol=0):
                raise ValueError("endpoint mismatch")
            if not np.isfinite(step) or step > 2.0:
                raise ValueError((doc.mode, speed, idx, step))
            worst = max(worst, (step, speed, idx))
            runs += 1
    print(doc.mode, "runs", runs, "peak (deg, speed parameter, zero-based segment)", worst)


if __name__ == "__main__":
    for name in ("orbit3d", "recognition"):
        data = io.load_capture_manifest(ROOT / "workspace_runs" / ("m2_verify_" + name) / "capture_manifest.json")
        if name == "orbit3d":
            consistency(data)
        scan(data)

