"""Read-only M2 audit. All generated manifests and fixtures stay in a temporary directory."""
import copy
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import numpy as np
import yaml
from shared.env_guard import require_env

require_env("msdk")
ROOT = Path(__file__).resolve().parents[1]
M2 = ROOT / "02_safe_auto_capture"
sys.path.insert(0, str(M2))
import capture_core as c

RUNS = ROOT / "workspace_runs"
PROFILE = RUNS / "m2_synth_profile/camera_profile.yaml"
LIMITS = ROOT.parents[1] / "hardware/configs/safety_limits.yaml"


def check_document(data):
    for key in ("bad_hash", "stale_hash", "no_path", "unsafe_leg", "no_fk",
                "bad_time", "no_views", "bad_table"):
        d = copy.deepcopy(data)
        if key == "bad_hash":
            d["safety_limits_sha256"] = "g" * 64
        if key == "stale_hash":
            d["camera_profile_file_sha256"] = "0" * 64
        if key == "no_path":
            d["transitions"] = []
        if key == "unsafe_leg":
            d["transitions"][0]["safe"] = False
        if key == "no_fk":
            next(v for v in d["viewpoints"] if v["status"] == "accepted").pop("T_base_cam_cv_fk")
        if key == "bad_time":
            d["frames"][0]["robot_timestamp_s"] += 1
        if key == "no_views":
            d["viewpoints"] = []
        if key == "bad_table":
            d["table_discovery"]["ok"] = False
        try:
            doc = c.CaptureManifest.from_dict(d)
            print(key, "parsed, plan_executable =", doc.plan_executable)
        except ValueError:
            print(key, "rejected")


def run(tmp):
    profile, sha = c.load_and_gate_camera_profile(PROFILE)
    cfg, safety_sha = c.load_authoritative_safety_limits(LIMITS)
    model, _ = c.build_m2_collision_model(0.0, profile)
    print("margin/gap max", model.geom_margin.max(), model.geom_gap.max(), "pairs", model.npair)
    for mode, name in (("orbit_3d", "orbit3d"), ("recognition", "recognition")):
        old = c.load_capture_manifest(RUNS / ("m2_verify_" + name) / "capture_manifest.json")
        out = tmp / name
        cmd = [sys.executable, "-B", str(M2 / "scripts/run_safe_capture_dry_run.py"),
               "--mode", mode, "--camera-profile", str(PROFILE), "--out-dir", str(out),
               "--synthetic-replay", "--dry-run"]
        subprocess.run(cmd, cwd=M2, check=True, stdout=subprocess.DEVNULL)
        doc = c.load_capture_manifest(out / "capture_manifest.json")
        assert old.camera_profile_file_sha256 == doc.camera_profile_file_sha256 == sha
        assert old.safety_limits_sha256 == doc.safety_limits_sha256 == safety_sha
        s = doc.planning_summary
        print(mode, s, "old_summary_equal", old.planning_summary == s)
        print("old views, transitions identical", old.viewpoints == doc.viewpoints,
              old.transitions == doc.transitions)
        angles, axis, pos, chain = [], [], [], []
        for v in doc.viewpoints:
            if v["status"] != "accepted":
                continue
            desired, fk = map(np.array, (v["T_base_cam_cv"], v["T_base_cam_cv_fk"]))
            chain.append(abs(np.array(v["T_base_link6_fk"]) @ profile.extrinsics.T_parent_cam_cv - fk).max())
            r = desired[:3,:3].T @ fk[:3,:3]
            angles.append(np.degrees(np.arccos(np.clip((np.trace(r)-1)/2,-1,1))))
            axis.append(np.degrees(np.arccos(np.clip(r[2,2],-1,1))))
            pos.append(np.linalg.norm(desired[:3,3]-fk[:3,3])*1000)
        print("max rotation_deg, optical_axis_deg, position_mm, chain_error",
              [round(float(max(x)),7) for x in (angles,axis,pos,chain)])
        spans = [t["max_joint_span_deg"] for t in doc.transitions]
        print("max span, legs over single step, max sample step", max(spans),
              sum(x > cfg["real_robot_safety"]["max_single_step_deg"] for x in spans),
              max(t["max_joint_span_deg"]/t["samples_checked"] for t in doc.transitions))
        if mode == "orbit_3d":
            check_document(doc.to_dict())
    x, y = np.meshgrid(np.linspace(-0.2, 0.2, 41), np.linspace(-0.15, 0.15, 31))
    for name, dx, tilt in (("outside", 1.2, 0), ("slope", 0.25, 5)):
        pts = np.column_stack([(x + dx).ravel(), y.ravel(), (x*np.tan(np.radians(tilt))).ravel()])
        table = c.discover_table_plane(pts, workspace_fence=cfg["workspace_fence"])
        print(name, table.ok, table.safe_work_bounds_xy, table.tilt_deg,
              "max height above median mm", (pts[:,2].max()-table.z_table_m)*1000)
    alt = tmp / "limits.yaml"
    altered = copy.deepcopy(cfg)
    altered["collision_monitor"] = {}
    alt.write_text(yaml.safe_dump(altered), encoding="utf8")
    try:
        c.load_authoritative_safety_limits(alt)
        print("alternate path + empty collision_monitor accepted")
    except ValueError:
        print("alternate config rejected")


if __name__ == "__main__":
    with TemporaryDirectory() as folder:
        run(Path(folder))

