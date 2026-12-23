"""Synthetic V6 observation -> offline trial -> verified, read-only recomputation."""
import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
import time
from uuid import uuid4

from shared.env_guard import require_env
if __name__ == "__main__":
    require_env("msdk", task_name="P1 offline records")

import cv2
import numpy as np
from replay_backend import FrozenDetection, ReplayBackend
from offline_location import TimingPolicy, locate
from location_record import RunWriter, digest, encode, read_trial

DEPLOY = Path(__file__).resolve().parents[1]
ROOT = DEPLOY.parents[2]
RUNS = ROOT/"runtime_logs"/"runs"
sys.path.insert(0, str(DEPLOY))
from predictors import GraspObservation, MaskDepthTopDownPredictor

TOL = 1e-7
CASES = {
    "normal": ("success", None),
    "no_depth": ("failed", "invalid_depth"),
    "operator": ("interrupted", "operator_interrupt"),
    "no_target": ("failed", "no_target"),
    "stale": ("failed", "stale"),
    "no_pose": ("failed", "invalid_se3"),
}


def version():
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ROOT)
    files = git("ls-files", "-z", "-m", "-o", "--exclude-standard").decode().split("\0")
    changed = {}
    for name in sorted(filter(None, files)):
        path = ROOT/name
        if not path.resolve().is_relative_to(ROOT):
            raise ValueError("external path")
        changed[name] = digest(path.read_bytes()) if path.is_file() else "absent"
    return dict(head=git("rev-parse","HEAD").decode().strip(),
                worktree_sha256=digest(git("diff","--cached","--binary")+encode(changed)))


def sample(case):
    from location_fixture import fixture
    snap, binding, frame, policy, now, pixel = fixture()
    c = snap.cameras["wrist"]
    mask = np.zeros_like(c.depth_m, dtype=np.uint8)
    mask[24:41,44:69] = 1
    c.rgb[mask>0] = (200,110,30)
    if case == "no_depth":
        c.depth_m.fill(0)
    if case == "stale":
        c.sample_time_s = 9.8
    if case == "no_pose":
        frame["T_base_link6"] = None
    cfg = dict(snapshot=snap.to_state_dict(), binding=binding, frame=frame, policy=asdict(policy),
               now_s=now, pixel=pixel, interrupt=case=="operator", target="block",
               detection=None if case=="no_target" else dict(class_id=0,class_name="block",
                   confidence=1.,bbox_xyxy=[44,24,69,41]), classes=["block"],
               model=None, dataset="inline_synthetic", safety_config=None, control=None,
               geometry=dict(mask_erode_px=0, table_margin_m=.004, grasp_depth_from_top_m=.014,
                   pre_grasp_clearance_m=.07, min_grasp_center_z_m=.015, link6_to_tool0_z_m=.15,
                   link6_to_grasp_center_z_m=.122, min_grasp_width_mm=5., max_grasp_width_mm=46.),
               calibration=dict(work_bounds=dict(x_min=.1,x_max=.5,y_min=-.3,y_max=.3),
                                z_table_m=0.,grasp_center_z_m=.122),
               predictor=dict(name="mask_depth_topdown", relax_width_for_hover=False))
    return cfg, dict(rgb=c.rgb,depth_m=c.depth_m,mask=mask)


def evaluate(cfg, arrays, *, backend=None, predictor=None):
    if backend is None:
        backend = ReplayBackend(cfg, arrays)
    snap = backend.get_snapshot()
    cam = snap.cameras["wrist"]
    if cfg["interrupt"]:
        return dict(status="interrupted", step="before_location", reason="operator_interrupt")
    detections = FrozenDetection(cfg, arrays["mask"]).predict(
        cam.rgb, cam.depth_m, cam.intrinsics.to_dict())
    if not detections:
        return dict(status="failed", step="detection", reason="no_target")
    try:
        point = locate(snap,cfg["binding"],cfg["frame"],TimingPolicy(**cfg["policy"]),
                       cfg["now_s"],cfg["pixel"])
    except ValueError as error:
        return dict(status="failed",step="geometry_gate",reason=str(error))
    binding = cfg["binding"]
    obs = GraspObservation(rgb=cam.rgb, depth_m=cam.depth_m, intrinsics=cam.intrinsics.to_dict(),
        T_base_link6=np.array(cfg["frame"]["T_base_link6"]),
        calib_ctx=dict(cfg["calibration"], T_link6_cam_cv=np.array(binding["T_link6_cam_cv"])),
        geom_cfg=cfg["geometry"], target_class=cfg["target"],
        detections=detections)
    if predictor is None:
        predictor = MaskDepthTopDownPredictor(**cfg["predictor"])
    poses = predictor.predict(obs)
    if len(poses) != 1 or not poses[0].is_feasible:
        return dict(status="abstained", step="prediction", reason="no_feasible_pose")
    pose = poses[0]
    return dict(status="success", step="location", reason=None, target=pose.class_name,
                detection_index=pose.detection_index, surface_m=point.tolist(),
                T_base_grasp=pose.T_base_grasp.tolist(), width_mm=pose.width_mm)


def reread(directory):
    manifest, cfg, arrays, event, metrics = read_trial(directory)
    recomputed = evaluate(cfg, arrays)
    for key, value in recomputed.items():
        if key in ("surface_m","T_base_grasp","width_mm"):
            np.testing.assert_allclose(value,event[key],atol=TOL,rtol=0)
        elif event[key] != value:
            raise ValueError("replay mismatch: "+key)
    print(json.dumps(recomputed, sort_keys=True))


def run():
    code = version()
    experiment = "offline_" + uuid4().hex[:12]
    directory = RUNS/experiment
    directory.mkdir(parents=True,exist_ok=False)
    writer = RunWriter(capacity=8)
    delays = []
    try:
        for case, expected in CASES.items():
            cfg, arrays = sample(case)
            start = time.perf_counter()
            started = datetime.now(timezone.utc).isoformat()
            result = evaluate(cfg, arrays)
            duration = time.perf_counter()-start
            if (result["status"],result["reason"]) != expected:
                raise ValueError(result)
            if case == "normal":
                np.testing.assert_allclose(result["surface_m"],[.326,-.002,.06],rtol=0,atol=TOL)
                np.testing.assert_allclose(np.array(result["T_base_grasp"])[:3,3],[.326,-.002,.046],rtol=0,atol=TOL)
            manifest = dict(schema_version=1,experiment_id=experiment,run_id=experiment+"_"+case,
                trial_id=case+"_001",source="synthetic",parent_run_id=None,code=code,seed=None,
                environment=dict(python=sys.version,opencv=cv2.__version__,numpy=np.__version__),
                backend="synthetic_mask+mask_depth_topdown",started_at=started,
                finished_at=datetime.now(timezone.utc).isoformat())
            event = dict(result, trial_id=manifest["trial_id"], frame_id="synthetic_0",
                         observation="observation.npz",duration_s=duration,action_id=None,
                         command=None, feedback=None,operator_interrupt=cfg["interrupt"])
            t = time.perf_counter()
            if not writer.submit(directory/case, manifest, cfg, arrays, event):
                raise RuntimeError("submission rejected")
            delays.append((time.perf_counter()-t)*1000)
    finally:
        writer.finish()
    report = dict(experiment=experiment,code=code,dropped=writer.dropped,peak_queue=writer.peak,
                  submit_ms=delays,results={})
    for case in CASES:
        cmd = [sys.executable,"-B","-X","utf8",str(Path(__file__).resolve()),"--read",str(directory/case)]
        output = [subprocess.check_output(cmd,cwd=directory) for _ in range(2)]
        if output[0] != output[1]:
            raise ValueError("nonrepeatable: "+case)
        report["results"][case] = json.loads(output[0])
    (directory/"summary.json").write_bytes(encode(report))
    print(directory)
    print(json.dumps(report,sort_keys=True))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--read",type=Path)
    args = parser.parse_args()
    if args.read is not None:
        path = args.read.resolve()
        if not path.is_relative_to(RUNS.resolve()):
            raise ValueError("read outside runs")
        reread(path)
    else:
        run()
