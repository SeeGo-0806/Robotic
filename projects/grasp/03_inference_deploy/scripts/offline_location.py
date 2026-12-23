"""Read-only geometry contract for rectified, color-aligned offline observations."""
from dataclasses import dataclass
from math import isfinite

import numpy as np
from robot_core import RobotSnapshot


@dataclass(frozen=True)
class TimingPolicy:
    domain: str
    max_skew_s: float
    max_age_s: float

    def __post_init__(self):
        if not self.domain.strip() or self.domain == "unknown" or not all(
            isfinite(x) and x > 0 for x in (self.max_skew_s, self.max_age_s)
        ):
            raise ValueError("invalid_policy")

    def check(self, arm, camera, now_s):
        for sample in (arm, camera):
            t, received = sample.sample_time_s, sample.received_at_s
            if (sample.clock_domain != self.domain or sample.received_clock_domain != self.domain
                    or not all(v is not None and isfinite(v) for v in (t, received, now_s))):
                raise ValueError("unaligned_clock")
            if not 0 < t <= received <= now_s:
                raise ValueError("time_order")
            if now_s - t > self.max_age_s + 1e-12:
                raise ValueError("stale")
        if abs(arm.sample_time_s - camera.sample_time_s) > self.max_skew_s + 1e-12:
            raise ValueError("skew")


def transform(matrix):
    t = np.asarray(matrix, dtype=float)
    r = t[:3, :3] if t.shape == (4, 4) else None
    if (r is None or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-5, rtol=0)
            or np.linalg.det(r) < 0):
        raise ValueError("invalid_se3")
    return t


def locate(snapshot: RobotSnapshot, binding, frame, policy: TimingPolicy, now_s, pixel):
    """Return a surface point in metres, never a command or an authorization."""
    arm = snapshot.arm
    cam = snapshot.cameras.get(binding["camera"])
    if cam is None or not cam.connected or not arm.connected:
        raise ValueError("offline")
    if not cam.serial_number or cam.serial_number != binding["serial"]:
        raise ValueError("camera_changed")
    for k in ("mount_id", "mount_revision"):
        if not frame.get(k) or frame[k] != binding[k]:
            raise ValueError("mount_changed")
    if frame.get("pose_frame") != "T_base_link6" or frame.get("extrinsic_frame") != "T_link6_cam_cv":
        raise ValueError("direction")
    if frame.get("depth_unit") != "m" or frame.get("aligned_to") != "color":
        raise ValueError("depth_convention")
    if (arm.dof < 1 or len(arm.joint_positions_deg) != arm.dof or len(arm.joint_positions_rad) != arm.dof
            or not np.isfinite(arm.joint_positions_deg).all()
            or not np.allclose(np.deg2rad(arm.joint_positions_deg), arm.joint_positions_rad,
                               atol=1e-7, rtol=0)):
        raise ValueError("joint_units")
    policy.check(arm, cam, now_s)
    k = cam.intrinsics
    if (k.to_dict() != binding["intrinsics"] or min(k.width, k.height, k.fx, k.fy) <= 0
            or not np.isfinite([k.fx, k.fy, k.cx, k.cy]).all() or any(k.coeffs)):
        raise ValueError("intrinsics")
    u, v = pixel
    if not all(isinstance(i, (int, np.integer)) for i in pixel) or not (0 <= u < k.width and 0 <= v < k.height):
        raise ValueError("pixel")
    if cam.rgb is None or cam.rgb.shape != (k.height, k.width, 3):
        raise ValueError("rgb_shape")
    depth = cam.depth_m
    if depth is None or depth.shape != (k.height, k.width) or depth.dtype.kind != "f":
        raise ValueError("missing_depth")
    z = float(depth[v, u])
    if not isfinite(z) or not 0.06 <= z <= 1.2:
        raise ValueError("invalid_depth")
    base = transform(frame.get("T_base_link6"))
    ext = transform(binding["T_link6_cam_cv"])
    p = np.array([(u-k.cx)*z/k.fx, (v-k.cy)*z/k.fy, z, 1.])
    return (base @ ext @ p)[:3]
