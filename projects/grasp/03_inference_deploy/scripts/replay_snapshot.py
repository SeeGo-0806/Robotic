"""Device-free, immutable snapshot transport shared by P1 and generated experiments."""
import copy

import numpy as np
from robot_core import (ArmState, CameraFrame, CameraIntrinsicsData, GripperState,
                        RobotSnapshot, TactileFrame)


def readonly(data):
    a = np.ascontiguousarray(data)
    return np.frombuffer(a.tobytes(), dtype=a.dtype).reshape(a.shape)


class ReplayBackend:
    """Snapshot copies isolate mutable state. Arrays have immutable backing storage."""

    def __init__(self, cfg, arrays):
        self._state = copy.deepcopy(cfg["snapshot"])
        self._rgb = readonly(arrays["rgb"])
        self._depth = readonly(arrays["depth_m"])

    def get_snapshot(self):
        state = copy.deepcopy(self._state)
        c = state["cameras"]["wrist"]
        c["intrinsics"] = CameraIntrinsicsData(**c["intrinsics"])
        cam = CameraFrame(**c, rgb=self._rgb, depth_m=self._depth)
        touch = state.get("tactile") or {}
        touch.pop("connected", None)
        for key in ("left_mn", "right_mn"):
            if key in touch:
                touch[key] = readonly(np.asarray(touch[key], dtype=np.float32))
        return RobotSnapshot(arm=ArmState(**state["arm"]), cameras={"wrist":cam},
                             gripper=GripperState(**state.get("gripper", {})),
                             tactile=TactileFrame(**touch), timestamp=state["timestamp"],
                             clock_domain=state["clock_domain"], robot_id=state["robot_id"])
