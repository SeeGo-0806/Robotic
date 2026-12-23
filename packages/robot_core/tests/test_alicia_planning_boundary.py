"""Offline P2-02 safety/planning equivalence. Never call connect or send commands."""
from dataclasses import asdict
import json
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
from shared.env_guard import require_env

if __name__ == "__main__":
    require_env("msdk", task_name="Alicia planning boundary")


def cases(guard, planner_type, model, data):
    q = (guard.soft_min_deg+guard.soft_max_deg)/2
    reports = {}
    for joint in range(6):
        lo, hi = guard.soft_min_deg[joint], guard.soft_max_deg[joint]
        for i, value in enumerate((lo-1,lo,q[joint],hi,hi+1)):
            pos = q.copy()
            pos[joint] = value
            result = guard.check_and_clamp_joints_deg(pos)
            np.testing.assert_allclose(result.clamped_joints_deg[joint], min(hi,max(lo,value)))
            reports[f"j{joint}_{i}"] = asdict(result)
    floor = guard.table_z_m + guard.grasp_z_min
    for i, target in enumerate(([.28,0,floor+.01], [.28,0,floor], [.28,0,floor-.001], [.75,0,.10])):
        result = guard.check_cartesian_target(target)
        if result.blocked != (i >= 2):
            raise AssertionError("workspace boundary")
        reports[f"point{i}"] = asdict(result)
    planner = planner_type(model, guard)
    start = np.array([data.joint(f"joint{i}").qpos[0] for i in range(1,7)])
    plans = [planner.plan_joint_sync(start, start+np.deg2rad([1,0,0,0,0,0]), base_qpos=data.qpos)]
    for target, mode in (([.28,0,floor-.001],"MoveL"), ([.75,0,.1],"Arch"),
                         ([.28,0,.14],"MoveL"), ([.28,0,.14],"Arch")):
        plans.append(planner.plan_cartesian(start,target,mode=mode,base_qpos=data.qpos))
    if not plans[0].ok or plans[1].ok or plans[2].ok:
        raise AssertionError("unexpected planning outcome")
    return {"reports":reports, "plans":[asdict(p) for p in plans],
            "speed":[guard.lookup_mit_gains_for_speed(i) for i in range(5,51)]}


def dump(use_core=False):
    from studio.core.safety_guard import SafetyGuard
    from studio.core.trajectory_planner import TrajectoryPlanner
    from studio.sim.scene_builder import build_workbench_model
    guard = SafetyGuard.load()
    if use_core:
        from robot_core.safety_guard import SafetyGuard as Core
        from robot_core.trajectory_planner import TrajectoryPlanner
        guard = Core(guard.cfg, table_z_m=guard.table_z_m)
    model, data = build_workbench_model()
    return json.dumps(cases(guard, TrajectoryPlanner, model, data), sort_keys=True, allow_nan=False,
                      default=lambda value: value.tolist())


def isolated():
    class Forbidden:
        def find_spec(self, name, path=None, target=None):
            if name.split(".")[0] in {"studio","apps","serial","alicia_m_sdk","PySide6","pyrealsense2"}:
                raise AssertionError(name)
    sys.meta_path.insert(0, Forbidden())
    import mujoco
    from robot_core.safety_guard import SafetyGuard
    from robot_core.trajectory_planner import TrajectoryPlanner
    from robot_core.adapters.alicia_m import AliciaMArmAdapter

    guard = SafetyGuard(dict(joints=dict(hard_min_deg=[-60]*6,hard_max_deg=[60]*6,
        soft_min_deg=[-45]*6,soft_max_deg=[45]*6),workspace_fence=dict(x_min_m=-.4,x_max_m=.4,
        y_min_m=-.4,y_max_m=.4,z_max_m=.6,max_reach_m=.55,grasp_center_z_min_m=.015,
        fingertip_z_min_m=.002,wrist_link_z_min_m=.045),
        collision_monitor=dict(table_penetration_warn_m=.001,object_penetration_warn_m=.004,
                               table_force_warn_n=5,contact_force_warn_n=22),
        real_robot_safety=dict(default_speed=10,max_speed=20,max_single_step_deg=10,interp_step_deg=3,
            mit_kp_default=100,mit_kp_max=150,mit_kd_default=2,mit_kd_min=1,safe_park_joints_deg=[0]*6)),
        table_z_m=.01)
    bodies = "".join(f'<body name="link{i}" pos="0 0 .05"><joint name="joint{i}"/>'
                     '<geom type="sphere" size=".01"/>' for i in range(1,7))
    sites = '<site name="grasp_center"/><site name="left_tip_site"/><site name="right_tip_site"/>'
    model = mujoco.MjModel.from_xml_string(
        "<mujoco><worldbody>"+bodies+sites+"</body>"*6+"</worldbody></mujoco>")
    arm = AliciaMArmAdapter()
    ctrl = Mock(_fk_model=model, safety=guard)
    arm._ctrl, arm._safety = ctrl, guard
    planner = arm._ensure_planner()
    check = unittest.TestCase()
    check.assertIsInstance(planner, TrajectoryPlanner)
    check.assertIs(planner, arm._ensure_planner())
    ctrl._ensure_fk.assert_called_once()
    ctrl.connect.assert_not_called()
    check.assertTrue(planner.plan_joint_sync([0]*6, [.05]*6).ok)
    check.assertTrue(guard.check_cartesian_target([0,0,0]).blocked)
    check.assertFalse(hasattr(guard, "save_speed_band_gains"))


class BoundaryTests(unittest.TestCase):
    def test_no_studio(self):
        subprocess.run([sys.executable,"-B","-X","utf8",str(Path(__file__).resolve()),"--isolated"],check=True)

    def test_compatibility(self):
        from studio.core.trajectory_planner import TrajectoryPlanner as Legacy
        from robot_core.trajectory_planner import TrajectoryPlanner
        self.assertIs(Legacy, TrajectoryPlanner)
        self.assertEqual(dump(),dump(True))

    def test_controller_construction_only(self):
        from robot_core.adapters.alicia_m import AliciaMArmAdapter
        from studio.drivers.real_robot_worker import RealRobotController
        with patch.object(RealRobotController,"connect",side_effect=AssertionError) as connect:
            arm = AliciaMArmAdapter()
            self.assertIs(arm.controller,arm.controller)
            self.assertIs(arm._safety,arm.controller.safety)
            self.assertIsNone(arm.controller._thread)
            connect.assert_not_called()


if __name__ == "__main__":
    if sys.argv[1:] == ["--dump"]:
        print(dump())
    elif sys.argv[1:] == ["--isolated"]:
        isolated()
    else:
        unittest.main(verbosity=2)
