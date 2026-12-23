"""Synthetic scene only. No installed camera, model or calibration defaults."""
import numpy as np
from robot_core import RobotSnapshot, CameraFrame, CameraIntrinsicsData, ArmState
from offline_location import TimingPolicy

POLICY = TimingPolicy("synthetic", .002/.1, .005/.1)


def fixture():
    k = CameraIntrinsicsData(96, 72, 200., 200., 48., 36.)
    binding = dict(camera="wrist", serial="SYN-P1", mount_id="wrist", mount_revision="sim1",
                   intrinsics=k.to_dict(), T_link6_cam_cv=[
                       [0,-1,0,.02], [1,0,0,-.01], [0,0,1,.04], [0,0,0,1]])
    frame = dict(mount_id="wrist", mount_revision="sim1", aligned_to="color", depth_unit="m",
                 pose_frame="T_base_link6", extrinsic_frame="T_link6_cam_cv",
                 T_base_link6=[[1,0,0,.3],[0,-1,0,0],[0,0,-1,.4],[0,0,0,1]])
    timing = dict(clock_domain="synthetic", received_clock_domain="synthetic", received_at_s=10.006)
    cam = CameraFrame(connected=True, serial_number="SYN-P1", intrinsics=k,
                      rgb=np.zeros((72,96,3), np.uint8), depth_m=np.full((72,96), .30, np.float32),
                      sample_time_s=10., timestamp=10., **timing)
    arm = ArmState(connected=True, joint_positions_deg=[90.]*6, joint_positions_rad=[np.pi/2]*6,
                   timestamp=10.002, sample_time_s=10.002, **timing)
    return RobotSnapshot(robot_id="synthetic", cameras={"wrist":cam}, arm=arm, timestamp=10.01,
                         clock_domain="synthetic"), binding, frame, POLICY, 10.01, (56,32)
