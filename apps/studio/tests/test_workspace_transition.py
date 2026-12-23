"""R06-B1. Headless Studio worker with frozen CPU model, no viewer or device."""
import json
from pathlib import Path
import queue
import threading
import unittest
from unittest.mock import patch

import numpy as np

from shared.env_guard import require_env

FIXTURE = Path(__file__).resolve().parents[3] / "runtime_logs/p2044_before"
READY = np.array([0., -75., -65., 0., -40., 0.])


class WorkspaceTransition(unittest.TestCase):
    def setUp(self):
        require_env("msdk", task_name="R06-B1 frozen workspace transition")

    def exercise(self, start, goal, bounds, fault, sync=True):
        import mujoco
        from studio.sim import sim_workers, scene_builder
        from studio.core.safety_guard import SafetyGuard

        model = mujoco.MjModel.from_binary_path(str(FIXTURE / "model.mjb"))
        data = mujoco.MjData(model)
        data.qpos[:] = np.load(FIXTURE / "qpos.npy", allow_pickle=False)
        for name, value in zip(sim_workers.ARM_JOINTS, np.deg2rad(start)):
            data.joint(name).qpos[0] = value
        mujoco.mj_forward(model, data)
        guard = SafetyGuard(json.loads((FIXTURE / "guard.json").read_bytes()), 0.)
        states, times = [], []
        output = queue.Queue()
        # One control message per simulation frame. Worker publishes every four.
        move = dict(type="set_state", joints_deg=list(goal), sync_plan=sync, gripper=200.)
        commands = {0: move, 4: dict(type="set_active_workspace", **bounds),
                    12: dict(type="set_active_workspace", z_table_m=0.), 16: move}
        if fault:
            commands[8] = move  # Must not be replayed upon recovery.

        class Input:
            frame = 0

            def get_nowait(self):
                if self.frame in commands:
                    if self.frame == 4:
                        self.snapshot = np.rad2deg([data.joint(j).qpos[0] for j in sim_workers.ARM_JOINTS])
                    return commands.pop(self.frame)
                if self.frame >= 20:
                    return dict(type="quit")
                self.frame += 1
                raise queue.Empty

        requests = Input()
        original_put = output.put_nowait

        def observe(report):
            states.append(report)
            times.append(data.time)
            original_put(report)

        with patch.object(scene_builder, "build_workbench_model", return_value=(model, data)), \
                patch.object(scene_builder, "load_sim2real_calibration",
                             return_value={"workbench": {"table_z_offset_m": 0.}}), \
                patch.object(SafetyGuard, "load", return_value=guard), \
                patch.object(output, "put_nowait", side_effect=observe), \
                patch.object(sim_workers.time, "sleep", return_value=None):
            sim_workers.mujoco_sim_worker(requests, output, queue.Queue(), threading.Event(), False)

        self.assertEqual(len(states), 5)
        self.assertEqual([s["traj_busy"] for s in states], [sync, False, False, False, sync])
        np.testing.assert_allclose(states[0]["target_angles_deg"], goal)
        for state in states[1:3]:
            self.assertEqual(bool(state["workspace_fault"]), fault)
        if fault:
            self.assertEqual(times[0], times[2])
            self.assertTrue(states[1]["safety"]["blocked"])
        else:
            self.assertLess(times[0], times[1])
            np.testing.assert_allclose(states[1]["target_angles_deg"], requests.snapshot)
        self.assertFalse(states[3]["workspace_fault"])
        self.assertFalse(np.allclose(states[3]["target_angles_deg"], goal))
        np.testing.assert_allclose(states[4]["target_angles_deg"], goal)

    def test_invalid_pose_pauses_until_revalidated(self):
        # Frozen NEW_MUJOCO_01 start. Angles below are radians.
        start = np.rad2deg([-1.9035886784855647, -2.7025540359727875, -.21174556480069517,
                            2.439147677192987, 1.1624549694853723, -1.4863074170932864])
        goal = start.copy()
        goal[0] += np.rad2deg(.25)
        self.exercise(start, goal, dict(z_table_m=.18), True)

    def test_cancel_while_still_safe(self):
        self.exercise(READY, np.zeros(6), dict(z_table_m=.19085603742848253), False)

    def test_direct_target_is_discarded(self):
        self.exercise(READY, np.zeros(6), dict(z_table_m=.19085603742848253), False, sync=False)

    def test_malformed_height(self):
        self.exercise(READY, np.zeros(6), dict(z_table_m=np.nan), True)

    def test_disjoint_fence(self):
        self.exercise(READY, np.zeros(6), dict(x_min=2., x_max=3.), True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
