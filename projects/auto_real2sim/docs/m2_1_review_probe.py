"""M2.1 offline review. No controller imports or writes to project inputs."""
import copy
import hashlib
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import numpy as np
from shared.env_guard import require_env

require_env("msdk")
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "02_safe_auto_capture"))
from capture_core import manifest_io as io
from capture_core.motion_backend import StudioSCurveDryRunBackend
from studio.core.smooth_motion import MultiAxisSCurveTrajectory


def planning(doc):
    print("original", io.validate_manifest_for_execution(doc))
    for case in ("stale_profile", "stale_config", "no_bindings", "no_endpoints",
                 "unchecked", "negative_gap", "no_waypoints", "wrong_park"):
        d = copy.deepcopy(doc)
        tr = d.transitions[0]
        if case == "stale_profile":
            d.camera_profile_file_sha256 = "0" * 64
        if case == "stale_config":
            d.provenance_bindings["planning_config_sha256"] = "0" * 64
        if case == "no_bindings":
            d.provenance_bindings.clear()
        if case == "no_endpoints":
            tr.pop("q_start_deg")
            tr.pop("q_end_deg")
        if case == "unchecked":
            tr["samples_checked"] = 0
        if case == "negative_gap":
            tr["min_table_geom_dist_mm"] = -1
        if case == "no_waypoints":
            tr["command_waypoints_deg"] = []
        if case == "wrong_park":
            tr["q_start_deg"][0] += 3
        print(case, io.validate_manifest_for_execution(d)[0])


def fusion(doc, tmp):
    print("replay only", io.validate_manifest_for_reconstruction(doc, run_dir=tmp)[0])
    asset = tmp / "invalid.bin"
    asset.write_bytes(b"not a frame")
    sha = hashlib.sha256(asset.read_bytes()).hexdigest()
    for role in ("capture_frame", "capture"):
        d = copy.deepcopy(doc)
        frame = dict(d.frames[0], role=role, view_id="missing_view", camera_serial="WRONG",
                     rgb_path=asset.name, rgb_sha256=sha, depth_m_path=asset.name,
                     depth_m_sha256=sha, depth_unit="meters", depth_aligned_to="color",
                     T_base_cam_cv_measured_interp=[[1]])
        d.frames = [copy.deepcopy(frame) for _ in range(4)]
        print("invalid", role, io.validate_manifest_for_reconstruction(d, run_dir=tmp))


def segments(doc):
    backend = StudioSCurveDryRunBackend()
    for speed in (18, 50):
        steps, delta = [], []
        for tr in doc.transitions:
            plan = backend.plan_segment(tr["from_id"], tr["to_id"], tr["q_start_deg"],
                                        tr["q_end_deg"], speed=speed, max_single_step_deg=20)
            samples = np.vstack([np.deg2rad(plan.q_start_deg), plan.sample_points_rad])
            steps.append(np.abs(np.rad2deg(np.diff(samples, axis=0))).max())
            pts = np.deg2rad([plan.q_start_deg, *plan.command_waypoints_deg])
            traj = MultiAxisSCurveTrajectory(pts, v_max_rad_s=plan.v_max_rad_s,
                        a_max_rad_s2=plan.a_max_rad_s2, j_max_rad_s3=plan.j_max_rad_s3)
            delta.append(traj.duration-plan.duration_s)
        print(doc.mode, "speed parameter", speed, "max actual step", max(steps),
              "legs >2 deg", sum(x > 2 for x in steps), "sum time difference", sum(delta))


if __name__ == "__main__":
    for tag in ("orbit3d", "recognition"):
        doc = io.load_capture_manifest(ROOT / "workspace_runs" / ("m2_verify_" + tag) / "capture_manifest.json")
        if tag == "orbit3d":
            planning(doc)
            with TemporaryDirectory() as folder:
                fusion(doc, Path(folder))
        segments(doc)

