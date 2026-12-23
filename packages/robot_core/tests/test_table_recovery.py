"""R06-A deterministic per-component tests. No SDK or device I/O."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np

from shared.env_guard import require_env
from robot_core import trajectory_planner as tp
from robot_core.action_result import ActionErrorCode, ActionStatus
from robot_core.adapters.alicia_m import AliciaMArmAdapter
from robot_core.safety_guard import SafetyGuard, SafetyReport, TABLE_PARTS
from test_table_guard import limits


def heights(left=30., right=30., w4=60., w5=60., w6=60.):
    """Independent synthetic millimetres, in tip then wrist order."""
    return dict(zip(("left_tip_site", "right_tip_site", "link4", "link5", "link6"),
                    (left, right, w4, w5, w6)))


class Frame:
    def __init__(self, sample):
        self.sample = sample
        self.joints = {f"joint{i}": NS(qpos=[0.]) for i in range(1, 7)}
        self.ncon = 0

    def joint(self, name):
        return self.joints[name]

    def site(self, name):
        if name == "grasp_center":
            return NS(xpos=np.array([.2, 0., .1]), xmat=np.eye(3))
        return NS(xpos=np.array([0., 0., self.sample[name] / 1000.]))

    body = site


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.guard = SafetyGuard(limits(), 0.)

    def plan(self, mode, samples, *, adapter=None, **options):
        # The real planner and safety functions run. Only FK positions and IK are scripted.
        if mode == "MoveJ":
            # Cartesian preflight and the delegated joint planner both read q_start.
            samples = [samples[0], *samples]
        samples = iter(samples)
        p = object.__new__(tp.TrajectoryPlanner)
        p.model = p.site_id = p.arm_dof_cols = p.ik_data = None
        p.safety = self.guard
        p.fk_data = Frame({})
        def forward(model, data):
            data.sample = next(samples)
        ik = (True, np.zeros(6), 0., 0.)
        with patch.object(tp.mujoco, "mj_forward", forward), patch.object(
                tp, "_solve_continuous_ik_step", return_value=ik):
            if mode == "joint":
                return p.plan_joint_sync([0.]*6, [.01]*6, **options)
            if adapter is not None:
                adapter._planner = p
                return adapter.move_cartesian_result([.21, 0., .1], mode=mode, wait=False)
            return p.plan_cartesian([0.]*6, [.21, 0., .1], mode=mode, **options)

    def assert_rejected(self, result):
        self.assertFalse(result.ok)
        self.assertEqual(result.q_path_rad, [])
        self.assertEqual(result.xyz_path, [])
        self.assertTrue(result.reason)

    def test_all_five_and_legacy_tip_min(self):
        frame = Frame(heights(1, -7, 44, 40, 25))
        rep = self.guard.check_table_clearance(frame)
        self.assertEqual(rep.min_clearance_mm, -7)
        self.assertEqual(rep.clearance_mm, frame.sample)
        self.assertAlmostEqual(rep.margin_mm["link5"], -5)
        self.assertEqual(len(rep.alerts), 5)
        self.assertEqual(set(rep.to_dict()["margin_mm"]), set(TABLE_PARTS))
        self.assertTrue(rep.blocked)

    def test_boundary_and_runtime(self):
        frame = Frame(heights(2, 2, 45, 45, 45))
        self.assertFalse(self.guard.check_table_clearance(frame).blocked)
        frame.sample["link6"] = 44.99
        rep = self.guard.inspect_mujoco_runtime(NS(body=lambda name: NS(id=1)), frame)
        self.assertTrue(rep.blocked)
        self.assertIn("WRIST_TABLE_COLLISION", [a.code for a in rep.alerts])

    def test_invalid_late_part_dominates_earlier_collision(self):
        for name in TABLE_PARTS:
            for bad in (np.nan, np.inf, -np.inf, None):
                h = heights(1, 1, 10, 10, 10)
                if bad is None:
                    del h[name]
                else:
                    h[name] = bad
                rep = self.guard.check_table_clearance(Frame(h))
                self.assertTrue(rep.blocked and rep.invalid_input)
                self.assertIn(name, rep.summary_text)

    def test_missing_reports_fail_closed(self):
        rep = self.guard.check_table_clearance(Frame(heights()))
        rep.clearance_mm.pop("link5")
        corrupt = self.guard.check_table_clearance(Frame(heights()))
        corrupt.margin_mm["right_tip_site"] = None
        for missing in (rep, corrupt, SafetyReport(), None):
            with patch.object(self.guard, "check_fk_pose_safety", return_value=missing):
                self.assert_rejected(self.plan("joint", [heights()]))

    def test_no_wrist_escape_from_safe_start(self):
        for mode in ("joint", "MoveJ", "MoveL", "Arch"):
            for wrist in ("link4", "link5", "link6"):
                for enabled in (True, False):
                    with self.subTest(mode=mode, wrist=wrist, enabled=enabled):
                        bad = heights(32, 32)
                        bad[wrist] = 40
                        res = self.plan(mode, [heights(), bad], safety_block_enabled=enabled)
                        self.assert_rejected(res)
                        self.assertIn(wrist, res.reason)
                        self.assertEqual(res.failed_index, 1)

    def test_adapter_does_not_dispatch_rejected_path(self):
        arm = AliciaMArmAdapter()
        arm._ctrl = Mock(is_connected=True)
        arm._safety = self.guard
        arm._ctrl.get_telemetry.return_value = NS(angles_deg=[0.]*6)
        for mode in ("MoveJ", "MoveL", "Arch"):
            for bad in (heights(32, 32, w5=43), heights(32, -7), heights(w6=np.nan)):
                result = self.plan(mode, [heights(), bad], adapter=arm)
                self.assertEqual(result.status, ActionStatus.REJECTED)
                self.assertEqual(result.error_code, ActionErrorCode.SAFETY_REJECTED)
                self.assertIs(result.details["dispatched"], False)
                arm._ctrl.stream_joint_path.assert_not_called()

    def test_late_collision_and_safe_path(self):
        for mode in ("joint", "MoveJ", "MoveL", "Arch"):
            self.assertTrue(self.plan(mode, [heights()]*100).ok)
            r = self.plan(mode, [heights()]*3 + [heights(40, 40, 10)])
            self.assert_rejected(r)
            self.assertEqual(r.failed_index, 3)

    def test_explicit_only_and_positive_recovery(self):
        seq = [heights(0, 1, 43, 44, 44), heights(1, 2, 44, 45, 45),
               heights(2, 2, 45, 45, 45)] + [heights()]*90
        for mode in ("joint", "MoveJ", "MoveL", "Arch"):
            with self.subTest(mode=mode):
                self.assert_rejected(self.plan(mode, seq))
                self.assert_rejected(self.plan(mode, seq, table_recovery=True, safety_block_enabled=False))
                self.assert_rejected(self.plan(mode, seq, table_recovery="true"))
                self.assert_rejected(self.plan(mode, [heights()]*100, table_recovery=True))
                plan = self.plan(mode, seq, table_recovery=True)
                self.assertTrue(plan.ok, plan.reason)

    def test_regression_new_violation_and_insufficient_progress(self):
        cases = [
            [heights(0, 0), heights(1, -1)],
            [heights(0, 0), heights(1, 0)],
            [heights(0), heights(.2)],
            [heights(0), heights(.3)],
            [heights(0), heights(1, 29)],
            [heights(w6=40), heights(31, 31, w6=39)],
            [heights(w5=40), heights(w5=41, w6=44)],
            [heights(0), heights(3), heights(1)],
            [heights(0, 0), heights(2, 1), heights(1, 2)],
            [heights(0), heights(1, w4=np.nan)],
        ]
        for mode in ("joint", "MoveJ", "MoveL", "Arch"):
            for i, seq in enumerate(cases):
                with self.subTest(mode=mode, case=i):
                    self.assert_rejected(self.plan(mode, seq+[heights()]*90, table_recovery=True))

    def test_terminal_violation_not_allowed(self):
        r = self.plan("joint", [heights(w4=35+i) for i in range(5)], table_recovery=True)
        self.assert_rejected(r)
        self.assertEqual(r.failed_index, 4)

    def test_unchecked_joint_sample_never_returned(self):
        # The first point after an out-of-range start would be checked at a
        # clamped angle but sent at its original angle.
        p = object.__new__(tp.TrajectoryPlanner)
        p.model, p.safety, p.fk_data = None, self.guard, Frame(heights())
        with patch.object(tp.mujoco, "mj_forward", return_value=None):
            result = p.plan_joint_sync([1.]*6, [0.]*6)
        self.assert_rejected(result)
        self.assertEqual(result.failed_index, 0)
        self.assertIn("软限位", result.reason)

    def test_bad_vectors_and_soft_start(self):
        p = object.__new__(tp.TrajectoryPlanner)
        p.safety = self.guard
        for bad in ([], [0], [0]*3, [0]*7, [[0]*6], [False]*6, ["0"]*6, [np.nan]*6):
            r = self.guard.check_fk_pose_safety(None, None, bad)
            self.assertTrue(r.blocked and r.invalid_input)
            self.assert_rejected(p.plan_joint_sync([0]*6, bad))
            self.assert_rejected(p.plan_joint_sync(bad, [0]*6))
        for mode in ("MoveL", "MoveJ", "Arch", "joint"):
            q = np.deg2rad([46,0,0,0,0,0])
            result = (p.plan_joint_sync(q, np.zeros(6)) if mode == "joint" else
                      p.plan_cartesian(q, [.21,0,.1], mode=mode))
            self.assert_rejected(result)
            self.assertEqual(result.failed_index, 0)

    def test_home_requires_a_new_legal_start(self):
        cfg = limits()
        for name in ("hard_max_deg", "soft_max_deg"):
            cfg["joints"][name][1:3] = [0., 0.]
        guard = SafetyGuard(cfg, 0.)
        p = object.__new__(tp.TrajectoryPlanner)
        p.model, p.safety, p.fk_data = None, guard, Frame(heights())
        goal = np.deg2rad([0, -20, -20, 0, 0, 0])
        with patch.object(tp.mujoco, "mj_forward", return_value=None):
            for axis in (1, 2):
                for excess in (1e-9, .0005, .04):
                    raw = np.zeros(6)
                    raw[axis] = excess
                    rep = guard.check_and_clamp_joints_deg(raw)
                    self.assertTrue(rep.blocked)
                    self.assertEqual(rep.alerts[0].code, "HARD_JOINT_LIMIT")
                    q = np.deg2rad(raw)
                    for r in (p.plan_joint_sync(q, goal), p.plan_cartesian(q, [.21,0,.1]),
                              p.plan_joint_sync(q, goal, table_recovery=True)):
                        self.assert_rejected(r)
                        self.assertEqual(r.failed_index, 0)
                        self.assertIn(f"J{axis+1}", r.reason)
                        self.assertIn("硬限位", r.reason)
                    self.assertEqual(raw[axis], excess)
            self.assertTrue(p.plan_joint_sync(np.zeros(6), goal).ok)
            self.assertTrue(p.plan_joint_sync(goal/2, goal).ok)
            self.assertIn("软限位", p.plan_joint_sync(np.deg2rad([46,0,0,0,0,0]), goal).reason)

    def test_legacy_joint_inputs_fail_closed(self):
        for bad in ([0]*7, [0]*5, [np.nan]+[0]*5, [True]*6, ["0"]*6, [[0]*6]):
            self.assertTrue(self.guard.check_and_clamp_joints_deg(bad).invalid_input)
            for start, end in ((bad, [0]*6), ([0]*6, bad)):
                report, path, *_ = self.guard.sanitize_real_command(start, end, 10, 100, 2)
                self.assertTrue(report.blocked)
                self.assertEqual(path, [])

    def test_cartesian_shape_and_floor_are_mandatory(self):
        self.guard.block_unsafe = False
        for xyz in ([.2,0,.1,np.nan], {0:.2,1:0,2:.1}, [.2,0], [.2,0,True]):
            self.assertTrue(self.guard.check_cartesian_target(xyz).invalid_input)
        for x in (.2, 2.):
            self.assertTrue(self.guard.check_cartesian_target([x,0,-.05]).blocked)
        self.assertFalse(self.guard.check_cartesian_target([.2,0,.1]).blocked)

    def test_parameter_contract(self):
        p = object.__new__(tp.TrajectoryPlanner)
        p.safety = self.guard
        self.assert_rejected(p.plan_cartesian([0]*6, [.21,0,.1], mode="bad"))
        for bad in (np.nan, np.inf, 0, -1, True, "3"):
            for key in ("arch_clearance_m", "max_step_jump_deg", "step_m"):
                self.assert_rejected(p.plan_cartesian([0]*6, [.21,0,.1], **{key:bad}))
            self.assert_rejected(p.plan_joint_sync([0]*6, [0]*6, max_step_deg=bad))

    def test_report_isolation_and_micro_recovery(self):
        base = SafetyReport(clamped_joints_deg=[0]*6)
        rep = self.guard.check_table_clearance(Frame(heights(0)), joints=base)
        self.assertTrue(rep.blocked)
        self.assertFalse(base.alerts)
        self.assertIsNot(rep.clamped_joints_deg, base.clamped_joints_deg)
        self.assert_rejected(self.plan("joint", [heights(1.8), heights(2.05)]+[heights()]*5,
                                       table_recovery=True))

    def test_no_floor_bypass_with_disabled_fence(self):
        for mode in ("MoveJ", "MoveL", "Arch"):
            with patch.object(tp.TrajectoryPlanner, "_current_grasp_pose_and_clearance",
                              return_value=(np.ones(3), np.ones(3),
                                            self.guard.check_table_clearance(Frame(heights())))):
                p = object.__new__(tp.TrajectoryPlanner)
                p.safety = self.guard
                self.assert_rejected(p.plan_cartesian([0.]*6, [.2,0,-.01], mode=mode,
                                                      safety_block_enabled=False))


if __name__ == "__main__":
    require_env("msdk", task_name="R06-A offline table recovery")
    unittest.main(verbosity=2)
