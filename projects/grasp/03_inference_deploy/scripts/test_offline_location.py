"""P1-01. No hardware or active calibration inputs required for geometry."""
import copy
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np
from shared.env_guard import require_env
if __name__ == "__main__":
    require_env("msdk", task_name="P1-01 offline")

ROOT = Path(__file__).resolve().parents[4]
from grasp_pose_estimator import build_topdown_tool0_pose, tool0_to_link6
from offline_location import locate, TimingPolicy
from robot_core import RobotPlatform, CameraFrame
from location_fixture import fixture, POLICY


def _deproject_depth_m_to_cam_cv(depth_m: np.ndarray, intr: dict) -> np.ndarray:
    vs, us = np.nonzero(np.isfinite(depth_m) & (depth_m > 0.0))
    zs = depth_m[vs, us].astype(np.float64)
    xs = (us.astype(np.float64) - float(intr["cx"])) * zs / float(intr["fx"])
    ys = (vs.astype(np.float64) - float(intr["cy"])) * zs / float(intr["fy"])
    return np.column_stack([xs, ys, zs])


def _transform_points_3d(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return (T[:3, :3] @ pts.T).T + T[:3, 3]



class LocationTests(unittest.TestCase):
    def test_reference_and_m2(self):
        snap, binding, frame, *rest = fixture()
        p = locate(snap, binding, frame, *rest)
        np.testing.assert_allclose(p, [.326,-.002,.06], atol=1e-7, rtol=0)
        depth = np.zeros((72,96), np.float32)
        depth[32,56] = .30
        cloud = _deproject_depth_m_to_cam_cv(depth, binding["intrinsics"])
        T = np.array(frame["T_base_link6"]) @ binding["T_link6_cam_cv"]
        np.testing.assert_allclose(_transform_points_3d(T, cloud)[0], p, atol=1e-7, rtol=0)
        np.testing.assert_allclose(np.linalg.inv(T) @ [*p,1], [.012,-.006,.30,1], atol=1e-7)
        # An inverted but otherwise valid SE(3) cannot be identified from shape alone.
        bad = copy.deepcopy(binding)
        bad["T_link6_cam_cv"] = np.linalg.inv(binding["T_link6_cam_cv"])
        self.assertGreater(np.linalg.norm(locate(snap,bad,frame,*rest)-p), .05)
        print("surface_m", p.tolist())

    def test_tool_and_center(self):
        t = build_topdown_tool0_pose(.3,0,.06,np.deg2rad(90))
        np.testing.assert_allclose(t[:3,0], [0,1,0], atol=1e-10)
        np.testing.assert_allclose(t[:3,3], [.3,0,.032], atol=1e-10)
        np.testing.assert_allclose(tool0_to_link6(t) @ [0,0,.122,1], [.3,0,.06,1], atol=1e-10)

    def test_rejections(self):
        for reason, scope, key, value in [
            ("missing_depth","cam","depth_m",None), ("invalid_depth","cam","depth_m",np.zeros((72,96))),
            ("invalid_depth","cam","depth_m",np.full((72,96),np.nan)),
            ("camera_changed","cam","serial_number","OTHER"), ("mount_changed","frame","mount_revision","sim2"),
            ("intrinsics","intr","fx",201.), ("joint_units","arm","joint_positions_rad",[90.]*6),
            ("depth_convention","frame","depth_unit","mm"), ("depth_convention","frame","aligned_to","depth"),
            ("direction","frame","extrinsic_frame","T_cam_link6"), ("invalid_se3","frame","T_base_link6",None),
            ("invalid_se3","frame","T_base_link6",np.diag([1,-1,1,1])),
            ("stale","cam","sample_time_s",9.9), ("skew","arm","sample_time_s",9.97),
            ("unaligned_clock","arm","clock_domain","device"), ("unaligned_clock","arm","sample_time_s",None),
            ("time_order","cam","received_at_s",9.99),
        ]:
            with self.subTest(reason=reason, field=key):
                args = fixture()
                cam = args[0].cameras["wrist"]
                if scope == "frame":
                    args[2][key] = value
                else:
                    setattr(dict(cam=cam, arm=args[0].arm, intr=cam.intrinsics)[scope], key, value)
                with self.assertRaisesRegex(ValueError, "^"+reason+"$"):
                    locate(*args)

    def test_threshold(self):
        snap, binding, frame, *_ = fixture()
        cam = snap.cameras["wrist"]
        snap.arm.sample_time_s = 9.98
        POLICY.check(snap.arm,cam,10.03)
        with self.assertRaisesRegex(ValueError,"stale"):
            POLICY.check(snap.arm,cam,10.031)
        with self.assertRaises(ValueError):
            TimingPolicy("unknown",1,1)

    def test_mock_snapshot(self):
        with RobotPlatform.from_profile("mock_robot_dev.yaml") as b:
            self.assertTrue(b.connect(connect_cameras=True)[0])
            snap = b.get_snapshot()
            data = snap.to_state_dict()
            for item in [data["arm"], data["gripper"], data["tactile"], data["cameras"]["wrist"]]:
                self.assertEqual(item["clock_domain"], "host.perf_counter")
                self.assertLessEqual(item["sample_time_s"], item["received_at_s"])
                self.assertLessEqual(item["received_at_s"], snap.timestamp)
            cached = CameraFrame(timestamp=1.)
            b.cameras["wrist"].get_frame = Mock(return_value=cached)
            read = b.get_snapshot().cameras["wrist"]
            self.assertIsNone(cached.received_at_s)
            self.assertIsNone(read.sample_time_s)
            self.assertEqual(read.clock_domain, "unknown")
            self.assertIsNotNone(read.received_at_s)


if __name__ == "__main__":
    unittest.main(verbosity=2)
