"""Observation analysis only. Never send recorded actions to a controller."""
import json
import math


def location(folder):
    from location_record import read_trial
    from offline_location import TimingPolicy, locate
    from replay_snapshot import ReplayBackend

    meta, cfg, arrays, event, _ = read_trial(folder)
    if meta["status"] != "success" or cfg["interrupt"] or event["step"] != "location":
        raise ValueError(f"source {meta['status']}: {event['reason']}")
    snap = ReplayBackend(cfg, arrays).get_snapshot()
    point = locate(snap, cfg["binding"], cfg["frame"], TimingPolicy(**cfg["policy"]),
                   cfg["now_s"], cfg["pixel"]).tolist()
    expected = event["surface_m"]
    if len(expected) != 3 or not all(math.isclose(x, y, rel_tol=0, abs_tol=1e-7)
                                     for x, y in zip(point, expected)):
        raise ValueError("surface_m mismatch")
    return dict(parent_run_id=meta["run_id"], input_source="synthetic",
                surface_m=point, pixel=cfg["pixel"], samples=1)


def trace(folder, comparable):
    saved = comparable(folder)
    meta = json.loads((folder / "manifest.json").read_bytes())
    cfg = json.loads((folder / "inputs.json").read_bytes())
    arm = cfg["devices"]["arm"]
    dof = {"mock_arm": 6, "mock_seven": 7}[arm]
    task = saved["task"]
    if (meta["source"] != "mock" or cfg["config"]["mode"] != "mock" or task != cfg["config"]["task"]
            or task not in ("joint", "pinch") or saved["dof"] != dof):
        raise ValueError("unsupported Mock recording")
    offset = cfg["config"]["offset_deg"]
    if type(offset) not in (float, int) or not math.isfinite(offset) or abs(offset) > 180:
        raise ValueError("invalid offset")
    expected = [offset] * dof
    if task == "pinch":
        if dof != 6 or cfg["devices"].get("gripper") != "mock_parallel":
            raise ValueError("incompatible pinch recording")
        expected = [offset, -55, -55, 0, -45, 0]
    names = ["move_joints"] + (["set_gripper_position"] if task == "pinch" else [])
    if [a["action"] for a in saved["actions"]] != names:
        raise ValueError("unexpected action sequence")
    state = {}
    for a in saved["actions"]:
        if (a["status"] != "succeeded" or a["source"] != "mock" or a["error"] != "none"
                or a["completion"] != "driver_reported"):
            raise ValueError("unconfirmed action")
        if a["action"] == "move_joints":
            joints = a["command"]["target_deg"]
            if joints != expected or not all(math.isfinite(x) for x in joints):
                raise ValueError("invalid joint trace")
            state["joint_positions_deg"] = joints
        else:
            value = a["command"]["position_0_1000"]
            if value != 500:
                raise ValueError("invalid gripper trace")
            state["position_0_1000"] = value
    if state != saved["result"]:
        raise ValueError("feedback mismatch")
    return dict(parent_run_id=meta["run_id"], input_source="mock",
                samples=len(names), recorded_steps=names, final_feedback=state)
