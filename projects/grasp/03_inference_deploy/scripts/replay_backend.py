"""Observation-only transport for P1 synthetic trials. No platform or device handle."""
import copy
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
from replay_snapshot import ReplayBackend, readonly

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception import BasePerceptionModel, DetectionResult
from predictors import MaskDepthTopDownPredictor


class FrozenDetection(BasePerceptionModel):
    """Inject the recorded segmentation at the V6 perception boundary."""

    def __init__(self, cfg, mask):
        super().__init__(name="frozen")
        self.class_names = list(cfg["classes"])
        self.record = copy.deepcopy(cfg["detection"])
        self.mask = readonly(mask)

    def predict(self, rgb, depth_m=None, intrinsics=None):
        if self.record is None:
            return []
        if rgb.shape[:2] != self.mask.shape or self.mask.shape != depth_m.shape:
            raise ValueError("mask shape")
        if self.class_names[self.record["class_id"]] != self.record["class_name"]:
            raise ValueError("class mapping")
        return [DetectionResult(**copy.deepcopy(self.record), mask=self.mask)]


class MedianXYPredictor(MaskDepthTopDownPredictor):
    """Offline comparator. Change only the XY estimate, keep V6 pose axes, Z and width."""

    def predict(self, obs):
        poses = super().predict(obs)
        output = []
        for pose in poses:
            if not pose.is_feasible:
                continue
            v, u = np.nonzero(obs.detections[pose.detection_index].mask)
            z = obs.depth_m[v, u].astype(float)
            k = obs.intrinsics
            points = np.stack(((u-k["cx"])*z/k["fx"], (v-k["cy"])*z/k["fy"], z))
            transform = obs.T_base_link6 @ obs.calib_ctx["T_link6_cam_cv"]
            points = transform[:3, :3] @ points + transform[:3, 3:4]
            valid = ((z >= .06) & (z <= 1.2) & np.isfinite(z) &
                     (points[2] >= obs.calib_ctx["z_table_m"]+obs.geom_cfg["table_margin_m"]))
            if valid.sum() < 20:
                continue
            matrix = pose.T_base_grasp.copy()
            matrix[:2, 3] = np.median(points[:2, valid], axis=1)
            output.append(replace(pose, T_base_grasp=matrix))
        return output
