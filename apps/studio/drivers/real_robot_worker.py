"""Studio compatibility for the Alicia-M controller and workspace defaults."""
from __future__ import annotations

from robot_core.alicia_controller import (
    RealRobotController as _Controller, RobotTelemetry, precise_wait_until, windows_high_res_timer,
    ARM_JOINTS, DriverCommandQueue, QueuedCommand, TactileFeatures, GripperForceStatus,
    AdaptiveTactileGripperController, TactileGraspProfile, TactileGraspProfileManager,
    DEFAULT_FRICTION_RAMP_S, DEFAULT_MAX_ACCEL_RAD_S2, DEFAULT_MAX_JERK_RAD_S3,
    MultiAxisSCurveTrajectory, user_speed_to_rad_s,
)
from studio.core.safety_guard import SafetyGuard


def _default_scene():
    from studio.sim.scene_builder import build_workbench_model
    return build_workbench_model()


class RealRobotController(_Controller):
    @classmethod
    def from_workspace(cls):
        return cls(SafetyGuard.load())

    def __init__(self, safety: SafetyGuard, queue_maxsize: int = 64, *, scene_factory=None):
        try:
            from studio.calibration.dynamics_profiles import DynamicsProfileManager
            manager = DynamicsProfileManager()
        except Exception:
            manager = None
        super().__init__(safety, queue_maxsize,
                         scene_factory=_default_scene if scene_factory is None else scene_factory,
                         dynamics_manager=manager)

    def connect(self, port: str = "COM9", version: str = "auto", timeout_sec: float = 10.0):
        return super().connect(port, version, timeout_sec)
