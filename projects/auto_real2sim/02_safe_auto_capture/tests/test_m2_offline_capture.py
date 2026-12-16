"""
tests/test_m2_offline_capture.py — M2.1（Phase 2）完整离线分层验收与反例回归测试套件

覆盖 M2 复审 (`M2_OFFLINE_ENGINEERING_REVIEW.md`) 全部阻断项：
    1. 契约 2 八项反例（bad_hash / stale_hash / no_path / unsafe_leg / no_fk / bad_time / no_views / bad_table）
       + NaN 拒止 + 四层分离判定（归档读取 / 可信输入绑定 / 可执行 / 可重建）；
    2. 桌面发现空交集拒止（outside）、目标越界拒止、5° 倾斜桌面高边保守与倾斜 MuJoCo 实体建桌；
    3. MuJoCo 真实正间隙距离查询（`mj_geomDistance` + `geom_margin > 0`）三态回归：安全外 / 正间隙违例 / 穿透；
    4. 非权威 `safety_limits.yaml` 路径与空 `collision_monitor` 拒止；
    5. 5-DoF 光轴 IK + 实际 FK 视场边距/遮挡审计 + 上位机 7 段 S 曲线运动后端解耦与锁定验证。

运行命令（msdk 环境，在 02_safe_auto_capture 目录下）：
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe -B -m unittest discover -s tests -v
"""

from __future__ import annotations

import copy
import hashlib
import math
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import mujoco
import numpy as np
import yaml

PHASE2_DIR = Path(__file__).resolve().parents[1]
AUTO_REAL2SIM_ROOT = Path(__file__).resolve().parents[2]
PHASE1_DIR = AUTO_REAL2SIM_ROOT / "01_camera_calibration"
ROBOTIC_ROOT = Path(__file__).resolve().parents[4]
for _p in (str(ROBOTIC_ROOT), str(PHASE1_DIR), str(PHASE2_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import SAFETY_YAML_PATH

from calibration.profile_io import (
    CameraProfile,
    ExtrinsicCalibration,
    compute_profile_file_sha256,
    invert_transform,
    save_camera_profile,
)
from cameras.base import CameraIntrinsics
from capture_core import (
    CAPTURE_FRAME_ROLE,
    SYNTHETIC_CAPTURE_FRAME_ROLE,
    CandidateViewpoint,
    CaptureManifest,
    DryRunSafetyParams,
    ReplayFrameInput,
    StudioRealRobotMotionAdapter,
    StudioSCurveDryRunBackend,
    TableDiscoveryConfig,
    build_look_at_cv,
    build_m2_collision_model,
    check_mujoco_state_safety,
    check_target_inside_safe_bounds,
    compute_file_sha256,
    compute_whole_model_min_distances,
    discover_table_plane,
    generate_orbit_3d_viewpoints,
    generate_recognition_viewpoints,
    generate_synthetic_tabletop_replay_frame,
    get_link6_pose,
    load_and_gate_camera_profile,
    load_authoritative_safety_limits,
    load_capture_manifest,
    replay_rgbd_frames_to_base_points,
    run_mujoco_capture_dry_run,
    validate_manifest_for_execution,
    validate_manifest_for_reconstruction,
    validate_manifest_for_synthetic_reconstruction,
    verify_manifest_trusted_bindings,
)
from capture_core.mujoco_dry_run import _set_arm_qpos_rad

DRY_RUN_CLI = PHASE2_DIR / "scripts" / "run_safe_capture_dry_run.py"

REALISTIC_D405_T_LINK6_CAM = np.array(
    [
        [0.020955, 0.850812, 0.525052, -0.064074],
        [-0.999775, 0.016171, 0.013698, 0.008302],
        [0.003164, -0.525221, 0.850960, 0.057670],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def _run_cli(cmd: list[str]) -> subprocess.CompletedProcess:
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        env=env,
    )


def _make_m2_synthetic_d405_profile(*, has_depth: bool = True, calibrated: bool = True) -> CameraProfile:
    intr = CameraIntrinsics(
        width=640,
        height=480,
        fx=393.542145,
        fy=393.124481,
        cx=321.670959,
        cy=241.632751,
        coeffs=(-0.04765045, 0.0479336, 0.00156071, -0.000177, -0.01448894),
        distortion_model="inverse_brown_conrady",
        calibrated=calibrated,
        source="factory_eeprom" if calibrated else "offline_placeholder",
    )
    ext = ExtrinsicCalibration(
        mount_mode="eye_in_hand",
        parent_frame="link6",
        T_parent_cam_cv=REALISTIC_D405_T_LINK6_CAM,
        calibrated=True,
        source="hand_eye_solver",
        method="charuco_eye_in_hand_horaud",
        rmse_mm=4.03,
        corner_rmse_mm=4.30,
        loo_corner_rmse_mm=5.50,
        num_samples=10,
        camera_serial_bound="SYN_D405_M2",
        mount_id="wrist_link6",
        mount_revision="rev_m2_sim",
        samples_sha256="b" * 64,
    )
    return CameraProfile.create(
        camera={
            "adapter_type": "realsense",
            "device_id": "SYN_D405_M2",
            "name": "Synthetic D405 (M2 Offline)",
            "serial": "SYN_D405_M2",
            "firmware": "5.17.0.10",
            "has_depth": has_depth,
            "default_resolution": [640, 480],
            "default_fps": 30,
            "extra": {"depth_scale_m_per_unit": 0.0001},
        },
        intrinsics=intr,
        extrinsics=ext,
    )


class TestM2GatesTableAndGeometry(unittest.TestCase):
    def test_gate1_gate2_authoritative_safety_and_empty_collision_monitor(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)

            bad_intr = save_camera_profile(_make_m2_synthetic_d405_profile(calibrated=False), tmp_dir / "bad_intr.yaml")
            with self.assertRaises(ValueError):
                load_and_gate_camera_profile(bad_intr, require_depth=True)

            no_depth = save_camera_profile(_make_m2_synthetic_d405_profile(has_depth=False), tmp_dir / "no_depth.yaml")
            with self.assertRaises(ValueError):
                load_and_gate_camera_profile(no_depth, require_depth=True)

            # 非权威路径（即使是权威配置副本）默认必须被拒止
            cfg, _ = load_authoritative_safety_limits(SAFETY_YAML_PATH)
            alt_copy = tmp_dir / "alt_limits.yaml"
            alt_copy.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_authoritative_safety_limits(alt_copy)

            # 空 collision_monitor 即使在测试放行路径模式下也必须拒止
            bad_cm = copy.deepcopy(cfg)
            bad_cm["collision_monitor"] = {}
            bad_cm_path = tmp_dir / "bad_cm.yaml"
            bad_cm_path.write_text(yaml.safe_dump(bad_cm, sort_keys=False), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_authoritative_safety_limits(bad_cm_path, allow_non_authoritative_for_test=True)

            # 缺失文件必须 FileNotFoundError
            with self.assertRaises(FileNotFoundError):
                load_authoritative_safety_limits(tmp_dir / "missing_limits.yaml")

    def test_table_empty_intersection_tilted_slope_and_fail_closed_replay(self) -> None:
        cfg, _ = load_authoritative_safety_limits(SAFETY_YAML_PATH)
        x, y = np.meshgrid(np.linspace(-0.2, 0.2, 41), np.linspace(-0.15, 0.15, 31))

        # 1) 完全位于围栏外（x_min=1.02 > x_max=0.54）→ 必须 ok=False！
        pts_outside = np.column_stack([(x + 1.2).ravel(), y.ravel(), np.zeros(x.size)])
        t_out = discover_table_plane(pts_outside, workspace_fence=cfg["workspace_fence"])
        self.assertFalse(t_out.ok)
        self.assertIn("交集为空", t_out.failure_reason)
        self.assertFalse(check_target_inside_safe_bounds((0.30, 0.0), t_out)[0])

        # 2) 5° 倾斜桌面：通过发现并精确记录完整法向 + 高边比中位高 ~17.5 mm
        pts_slope = np.column_stack([(x + 0.25).ravel(), y.ravel(), (x * np.tan(np.radians(5.0))).ravel()])
        t_slope = discover_table_plane(pts_slope, workspace_fence=cfg["workspace_fence"])
        self.assertTrue(t_slope.ok, t_slope.failure_reason)
        assert t_slope.z_table_m is not None and t_slope.table_z_max_in_bounds_m is not None
        self.assertAlmostEqual(t_slope.tilt_deg or 0.0, 5.0, delta=0.1)
        self.assertGreater((t_slope.table_z_max_in_bounds_m - t_slope.z_table_m) * 1000.0, 14.0)

        # 倾斜桌面的 MuJoCo 模型必须比水平中位面更早发现高边间隙缩小！
        prof = _make_m2_synthetic_d405_profile()
        m_flat, d_flat = build_m2_collision_model(t_slope.z_table_m, prof)
        m_tilt, d_tilt = build_m2_collision_model(
            t_slope.z_table_m,
            prof,
            table_plane_normal=t_slope.plane_normal,
            table_plane_point_m=t_slope.plane_point_m,
        )
        # 用 IK 把末端相机放到倾斜桌面高边 (+X=0.42 m, Z=0.14 m 俯视)，此时指尖低至 ~3-5 cm，高边抬升 ~15 mm 必被检出
        from capture_core import solve_camera_lookat_5dof_ik

        soft_min_r = np.deg2rad(cfg["joints"]["soft_min_deg"])
        soft_max_r = np.deg2rad(cfg["joints"]["soft_max_deg"])
        ik_ok, q_probe, _, _ = solve_camera_lookat_5dof_ik(
            m_flat, d_flat, [0.42, 0.0, 0.14], [0.0, 0.0, -1.0], soft_min_r, soft_max_r
        )
        self.assertTrue(ik_ok)
        _set_arm_qpos_rad(m_flat, d_flat, q_probe)
        _set_arm_qpos_rad(m_tilt, d_tilt, q_probe)
        dist_flat = compute_whole_model_min_distances(m_flat, d_flat)["min_table_geom_dist_m"]
        dist_tilt = compute_whole_model_min_distances(m_tilt, d_tilt)["min_table_geom_dist_m"]
        self.assertLess(dist_tilt, dist_flat - 0.008)

        # 3) 坐标链负例：缺深度、uint16、时间错配、严重倾斜均拒止
        _set_arm_qpos_rad(m_flat, d_flat, np.deg2rad([0.0, -65.0, -58.0, 0.0, -50.0, 0.0]))
        T_bl6 = get_link6_pose(d_flat)
        frame_ok = generate_synthetic_tabletop_replay_frame(prof, T_bl6, table_z_m=0.015, noise_sigma_m=0.0004)
        self.assertTrue(replay_rgbd_frames_to_base_points([frame_ok], prof).ok)
        self.assertFalse(
            replay_rgbd_frames_to_base_points(
                [ReplayFrameInput("no_d", None, T_bl6, 100.0, 100.0)], prof
            ).ok
        )
        assert frame_ok.depth_m is not None
        self.assertFalse(
            replay_rgbd_frames_to_base_points(
                [ReplayFrameInput("u16", (frame_ok.depth_m * 10000).astype(np.uint16), T_bl6, 100.0, 100.0)], prof
            ).ok
        )
        self.assertFalse(
            replay_rgbd_frames_to_base_points(
                [ReplayFrameInput("skew", frame_ok.depth_m, T_bl6, 100.0, 100.12)], prof, max_timestamp_skew_ms=50.0
            ).ok
        )

    def test_mujoco_positive_gap_three_regimes_outside_inside_penetration(self) -> None:
        """三态正间隙回归：模型具备正 geom_margin，且能准确区分 >2mm(安全) / 0..2mm(正间隙不足) / <0(穿透)。"""
        prof = _make_m2_synthetic_d405_profile()
        cfg, _ = load_authoritative_safety_limits(SAFETY_YAML_PATH)
        q_test = np.deg2rad([0.0, -62.0, -58.0, 0.0, -52.0, 0.0])

        # 先求在 z_table = -0.20 时的最低几何点离桌距离，精确摆放三档桌面高度
        m0, d0 = build_m2_collision_model(-0.20, prof)
        self.assertGreater(float(m0.geom_margin.max()), 0.0)
        self.assertGreater(float(m0.geom_gap.max()), 0.0)
        _set_arm_qpos_rad(m0, d0, q_test)
        base_dist_m = compute_whole_model_min_distances(m0, d0, distmax_m=1.0)["min_table_geom_dist_m"]
        lowest_robot_z = -0.20 + base_dist_m

        params = DryRunSafetyParams(
            table_contact_margin_m=0.002,  # 2.0 mm 正间隙红线
            min_camera_table_clearance_m=0.0,
        )
        # 为孤立测试几何距离逻辑，放宽站点 Z 阈值仅看 TABLE_COLLISION
        cfg_geom_only = copy.deepcopy(cfg)
        cfg_geom_only["workspace_fence"]["wrist_link_z_min_m"] = 0.0
        cfg_geom_only["workspace_fence"]["grasp_center_z_min_m"] = 0.0
        cfg_geom_only["workspace_fence"]["fingertip_z_min_m"] = 0.0

        # 1) 阈值外 (+6.0 mm > 2.0 mm) → 无 TABLE_COLLISION
        m_safe, d_safe = build_m2_collision_model(lowest_robot_z - 0.006, prof)
        ok_s, r_s, met_s = check_mujoco_state_safety(m_safe, d_safe, q_test, cfg_geom_only, lowest_robot_z - 0.006, params)
        self.assertTrue(ok_s, r_s)
        self.assertGreater(met_s["min_table_geom_dist_mm"], 4.0)

        # 2) 阈值内正间隙 (+1.0 mm，0 < d < 2.0 mm，尚未穿透!) → 必须报 TABLE_COLLISION 正间隙不足！
        m_gap, d_gap = build_m2_collision_model(lowest_robot_z - 0.001, prof)
        ok_g, r_g, met_g = check_mujoco_state_safety(m_gap, d_gap, q_test, cfg_geom_only, lowest_robot_z - 0.001, params)
        self.assertFalse(ok_g)
        self.assertGreater(met_g["min_table_geom_dist_mm"], 0.0)
        self.assertLess(met_g["min_table_geom_dist_mm"], 2.0)
        self.assertTrue(any("TABLE_COLLISION" in x and "正间隙不足" in x for x in r_g), r_g)

        # 3) 负穿透 (-3.0 mm < 0) → 必须报 TABLE_COLLISION 穿透！
        m_pen, d_pen = build_m2_collision_model(lowest_robot_z + 0.003, prof)
        ok_p, r_p, met_p = check_mujoco_state_safety(m_pen, d_pen, q_test, cfg_geom_only, lowest_robot_z + 0.003, params)
        self.assertFalse(ok_p)
        self.assertLess(met_p["min_table_geom_dist_mm"], 0.0)
        self.assertTrue(any("TABLE_COLLISION" in x and "穿透" in x for x in r_p), r_p)


class TestM2ManifestLayeredValidationAndStudioBackend(unittest.TestCase):
    def test_studio_scurve_backend_and_locked_real_adapter(self) -> None:
        backend = StudioSCurveDryRunBackend()
        plan = backend.plan_segment(
            "v0",
            "v1",
            [0.0, -50.0, -50.0, 0.0, -45.0, 0.0],
            [45.0, -60.0, -55.0, 10.0, -50.0, 5.0],
            speed=18.0,
            max_single_step_deg=20.0,
            sampling_step_deg=5.0,  # 故意传大步长，必须被硬限幅至 <= 2.0°
        )
        self.assertLessEqual(plan.sampling_step_deg, 2.0)
        self.assertEqual(len(plan.command_waypoints_deg), 3)  # 45° / 20° -> 3 子步
        self.assertGreater(plan.duration_s, 0.1)
        with self.assertRaises(RuntimeError):
            backend.execute_segment(plan)

        # 真机适配器默认必须硬锁止，禁止执行
        real_adapter = StudioRealRobotMotionAdapter(allow_real_robot=False)
        with self.assertRaises(RuntimeError):
            real_adapter.execute_segment(plan)

    def test_manifest_8_negative_mutations_and_4_layer_separation(self) -> None:
        """将 M2 复审 8 项契约 2 反例转为硬断言，并验证 4 层分离判定。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            prof_path = save_camera_profile(_make_m2_synthetic_d405_profile(), tmp_dir / "v11_ready.yaml")
            out_dir = tmp_dir / "cli_orbit"

            # 1) --execute 硬阻断
            self.assertEqual(
                _run_cli([sys.executable, "-B", str(DRY_RUN_CLI), "--camera-profile", str(prof_path), "--synthetic-replay", "--execute"]).returncode,
                4,
            )

            # 2) 正常跑通 orbit_3d dry-run
            proc = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(DRY_RUN_CLI),
                    "--camera-profile",
                    str(prof_path),
                    "--mode",
                    "orbit_3d",
                    "--synthetic-replay",
                    "--synthetic-table-z",
                    "0.0",
                    "--out-dir",
                    str(out_dir),
                ]
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            manifest = load_capture_manifest(out_dir / "capture_manifest.json")

            # 第 2/3 层通过，但第 4 层（真实重建）必须拒绝仅有 table_discovery_replay 的预演清单！
            ok_exec, r_exec = validate_manifest_for_execution(manifest, trusted_profile_path=prof_path)
            self.assertTrue(ok_exec, r_exec)
            ok_rec, r_rec = validate_manifest_for_reconstruction(manifest, run_dir=out_dir, trusted_profile_path=prof_path)
            self.assertFalse(ok_rec)
            self.assertTrue(any("table_discovery_replay" in x or "capture_frame" in x for x in r_rec), r_rec)

            # 逐项测试 7 个结构/自洽反例：CaptureManifest.from_dict 必须全部抛 ValueError！
            base_dict = manifest.to_dict()
            structural_cases = {
                "bad_hash": lambda d: d.__setitem__("safety_limits_sha256", "g" * 64),
                "no_path": lambda d: d.__setitem__("transitions", []),
                "unsafe_leg": lambda d: d["transitions"][0].__setitem__("safe", False),
                "no_fk": lambda d: next(v for v in d["viewpoints"] if v["status"] == "accepted").pop("T_base_cam_cv_fk"),
                "bad_time": lambda d: d["frames"][0].__setitem__("robot_timestamp_s", d["frames"][0]["robot_timestamp_s"] + 1.0),
                "no_views": lambda d: d.__setitem__("viewpoints", []),
                "bad_table": lambda d: d["table_discovery"].__setitem__("ok", False),
                "nan_value": lambda d: d["table_discovery"].__setitem__("z_table_m", float("nan")),
            }
            for cname, mutator in structural_cases.items():
                d = copy.deepcopy(base_dict)
                mutator(d)
                with self.assertRaises(ValueError, msg=f"{cname} 必须在结构/自洽校验阶段被拒"):
                    CaptureManifest.from_dict(d)

            # 第 8 个反例 stale_hash：在可信输入绑定层（第 2/3 层）必须被拒！
            d_stale = copy.deepcopy(base_dict)
            d_stale["camera_profile_file_sha256"] = "0" * 64
            m_stale = CaptureManifest.from_dict(d_stale)
            ok_b, r_b = verify_manifest_trusted_bindings(m_stale, trusted_profile_path=prof_path)
            self.assertFalse(ok_b)
            self.assertTrue(any("SHA-256 失配" in x for x in r_b))
            self.assertFalse(validate_manifest_for_execution(m_stale, trusted_profile_path=prof_path)[0])

            # 缺失必需列表键不得静默补空
            d_missing_list = copy.deepcopy(base_dict)
            del d_missing_list["transitions"]
            with self.assertRaises(ValueError):
                CaptureManifest.from_dict(d_missing_list)

    def test_m22_execution_validation_all_8_mutations_and_both_park_shift(self) -> None:
        """将 M2.1 复审 §1 的全部 8 项执行校验变异 + 双端偏移停泊转为硬断言。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            prof_path = save_camera_profile(_make_m2_synthetic_d405_profile(), tmp_dir / "v11_ready.yaml")
            out_dir = tmp_dir / "cli_orbit"
            proc = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(DRY_RUN_CLI),
                    "--camera-profile",
                    str(prof_path),
                    "--mode",
                    "orbit_3d",
                    "--synthetic-replay",
                    "--out-dir",
                    str(out_dir),
                ]
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            doc = load_capture_manifest(out_dir / "capture_manifest.json")

            ok_orig, errs_orig = validate_manifest_for_execution(doc, trusted_profile_path=prof_path)
            self.assertTrue(ok_orig, errs_orig)

            # 8 项与 m2_1_review_probe.py 1:1 对应的单点变异 + 双向停泊偏移 + MJCF 篡改
            cases = (
                "stale_profile",
                "stale_config",
                "stale_mjcf",
                "no_bindings",
                "no_endpoints",
                "unchecked",
                "negative_gap",
                "no_waypoints",
                "wrong_park",
                "wrong_park_both_ends",
            )
            for case in cases:
                d = copy.deepcopy(doc)
                tr = d.transitions[0]
                if case == "stale_profile":
                    d.camera_profile_file_sha256 = "0" * 64
                elif case == "stale_config":
                    d.provenance_bindings["planning_config_sha256"] = "0" * 64
                elif case == "stale_mjcf":
                    d.provenance_bindings["mjcf_sha256"] = "0" * 64
                elif case == "no_bindings":
                    d.provenance_bindings.clear()
                elif case == "no_endpoints":
                    tr.pop("q_start_deg")
                    tr.pop("q_end_deg")
                elif case == "unchecked":
                    tr["samples_checked"] = 0
                elif case == "negative_gap":
                    tr["min_table_geom_dist_mm"] = -1.0
                elif case == "no_waypoints":
                    tr["command_waypoints_deg"] = []
                elif case == "wrong_park":
                    tr["q_start_deg"][0] += 3.0
                elif case == "wrong_park_both_ends":
                    # 即使首尾停泊同步偏移以绕过首尾相等检查，也必须被权威 safe_park_joints_deg 拦截！
                    tr["q_start_deg"][0] += 3.0
                    d.transitions[-1]["q_end_deg"][0] += 3.0
                    d.transitions[-1]["command_waypoints_deg"][-1][0] += 3.0

                ok_case, reasons_case = validate_manifest_for_execution(d, trusted_profile_path=prof_path)
                self.assertFalse(ok_case, f"变异用例 {case} 必须被 validate_manifest_for_execution 拒绝！")
                self.assertTrue(len(reasons_case) > 0, f"变异用例 {case} 必须返回明确拒绝原因")

    def test_m22_real_format_frame_positive_and_single_mutations(self) -> None:
        """M2.1 复审 §2：真实格式离线帧正例 + 全部单项变异负例 + 独立合成重建入口验证。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            prof = _make_m2_synthetic_d405_profile()
            prof_path = save_camera_profile(prof, tmp_dir / "v11_ready.yaml")
            out_dir = tmp_dir / "run_real_fmt"
            proc = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(DRY_RUN_CLI),
                    "--camera-profile",
                    str(prof_path),
                    "--mode",
                    "orbit_3d",
                    "--synthetic-replay",
                    "--out-dir",
                    str(out_dir),
                ]
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            base_doc = load_capture_manifest(out_dir / "capture_manifest.json")

            # 构造 4 帧真实格式（640x480 uint8 PNG + 640x480 float32 .npy 米制深度）离线实采资产
            frames_dir = out_dir / "frames"
            frames_dir.mkdir(parents=True, exist_ok=True)
            accepted_vps = [vp for vp in base_doc.viewpoints if vp["status"] == "accepted"][:4]
            self.assertEqual(len(accepted_vps), 4)

            valid_frames = []
            for idx, vp in enumerate(accepted_vps):
                rgb_img = np.full((480, 640, 3), 80 + idx * 10, dtype=np.uint8)
                ok_enc, enc_buf = cv2.imencode(".png", rgb_img)
                self.assertTrue(ok_enc)
                rgb_rel = f"frames/rgb_{idx:02d}.png"
                (out_dir / rgb_rel).write_bytes(enc_buf.tobytes())

                depth_m = np.full((480, 640), 0.35 + idx * 0.02, dtype=np.float32)
                depth_rel = f"frames/depth_{idx:02d}.npy"
                np.save(str(out_dir / depth_rel), depth_m)

                t_now = 1765860100.0 + idx * 2.0
                valid_frames.append(
                    {
                        "frame_id": f"cap_{idx:02d}",
                        "role": CAPTURE_FRAME_ROLE,
                        "view_id": vp["view_id"],
                        "camera_serial": prof.camera["serial"],
                        "rgb_path": rgb_rel,
                        "rgb_sha256": compute_file_sha256(out_dir / rgb_rel),
                        "depth_m_path": depth_rel,
                        "depth_m_sha256": compute_file_sha256(out_dir / depth_rel),
                        "depth_unit": "meters",
                        "depth_aligned_to": "color",
                        "timestamp_s": t_now,
                        "robot_timestamp_s": t_now + 0.005,
                        "time_base": "unix_epoch_s",
                        "exposure_us": 10000,
                        "exposure_interval_s": [t_now - 0.005, t_now + 0.005],
                        "T_base_cam_cv_measured_interp": vp["T_base_cam_cv_fk"],
                    }
                )

            real_doc = copy.deepcopy(base_doc)
            real_doc.dry_run = False
            real_doc.frames = copy.deepcopy(valid_frames)

            # 正例：完整真实格式实采清单必须通过 validate_manifest_for_reconstruction
            ok_pos, r_pos = validate_manifest_for_reconstruction(
                real_doc, run_dir=out_dir, trusted_profile_path=prof_path
            )
            self.assertTrue(ok_pos, r_pos)

            # 合成入口应拒绝 dry_run=False 的实采清单；反之亦然
            ok_syn_on_real, _ = validate_manifest_for_synthetic_reconstruction(
                real_doc, run_dir=out_dir, trusted_profile_path=prof_path
            )
            self.assertFalse(ok_syn_on_real)

            syn_doc = copy.deepcopy(real_doc)
            syn_doc.dry_run = True
            for fr in syn_doc.frames:
                fr["role"] = SYNTHETIC_CAPTURE_FRAME_ROLE
            ok_syn, r_syn = validate_manifest_for_synthetic_reconstruction(
                syn_doc, run_dir=out_dir, trusted_profile_path=prof_path
            )
            self.assertTrue(ok_syn, r_syn)
            ok_real_on_syn, _ = validate_manifest_for_reconstruction(
                syn_doc, run_dir=out_dir, trusted_profile_path=prof_path
            )
            self.assertFalse(ok_real_on_syn)

            # 准备恶意/损坏辅助文件
            bad_txt = out_dir / "frames" / "not_media.bin"
            bad_txt.write_bytes(b"not a frame")
            bad_txt_sha = compute_file_sha256(bad_txt)

            u16_path = out_dir / "frames" / "depth_u16.npy"
            np.save(str(u16_path), np.full((480, 640), 3500, dtype=np.uint16))
            u16_sha = compute_file_sha256(u16_path)

            small_rgb = out_dir / "frames" / "small.png"
            _, small_buf = cv2.imencode(".png", np.zeros((240, 320, 3), dtype=np.uint8))
            small_rgb.write_bytes(small_buf.tobytes())
            small_sha = compute_file_sha256(small_rgb)

            outside_png = tmp_dir / "escaped.png"
            _, esc_buf = cv2.imencode(".png", np.zeros((480, 640, 3), dtype=np.uint8))
            outside_png.write_bytes(esc_buf.tobytes())
            outside_sha = compute_file_sha256(outside_png)

            # 全部单项变异负例（每次只改一个点！）
            single_mutations = {
                "dry_run_true": lambda d: setattr(d, "dry_run", True),
                "duplicate_frame_id": lambda d: d.frames[1].__setitem__("frame_id", d.frames[0]["frame_id"]),
                "wrong_role_capture": lambda d: [f.__setitem__("role", "capture") for f in d.frames],
                "wrong_camera_serial": lambda d: d.frames[0].__setitem__("camera_serial", "WRONG_SERIAL"),
                "missing_view_id": lambda d: d.frames[0].__setitem__("view_id", "non_existent_view"),
                "bad_pose_1x1": lambda d: d.frames[0].__setitem__("T_base_cam_cv_measured_interp", [[1]]),
                "bad_rgb_bytes": lambda d: d.frames[0].update({"rgb_path": "frames/not_media.bin", "rgb_sha256": bad_txt_sha}),
                "bad_depth_bytes": lambda d: d.frames[0].update({"depth_m_path": "frames/not_media.bin", "depth_m_sha256": bad_txt_sha}),
                "uint16_depth": lambda d: d.frames[0].update({"depth_m_path": "frames/depth_u16.npy", "depth_m_sha256": u16_sha}),
                "wrong_rgb_size": lambda d: d.frames[0].update({"rgb_path": "frames/small.png", "rgb_sha256": small_sha}),
                "path_traversal": lambda d: d.frames[0].update({"rgb_path": "../escaped.png", "rgb_sha256": outside_sha}),
                "bad_exposure": lambda d: d.frames[0].__setitem__("exposure_us", 0),
                "bad_time_base": lambda d: d.frames[0].__setitem__("time_base", "unknown_clock"),
            }
            for mname, mutator in single_mutations.items():
                d_mut = copy.deepcopy(real_doc)
                mutator(d_mut)
                ok_m, reasons_m = validate_manifest_for_reconstruction(
                    d_mut, run_dir=out_dir, trusted_profile_path=prof_path
                )
                self.assertFalse(ok_m, f"单项变异 {mname} 必须被 validate_manifest_for_reconstruction 拒绝！")
                self.assertTrue(len(reasons_m) > 0, f"单项变异 {mname} 缺少拒绝原因")

    def test_m22_scurve_adaptive_sampling_across_full_speed_range(self) -> None:
        """M2.1 复审 §3：覆盖全速度边界 [5, 18, 35, 50]，包含首尾点的每一相邻步长严格 <= 2.0°。"""
        from studio.core.smooth_motion import MultiAxisSCurveTrajectory

        backend = StudioSCurveDryRunBackend()
        test_legs = [
            ([0.0, -70.0, -50.0, 0.0, -50.0, 0.0], [85.0, -45.0, -80.0, 25.0, -35.0, 40.0]),
            ([-95.0, -40.0, -90.0, -30.0, -65.0, -50.0], [95.0, -85.0, -25.0, 35.0, -30.0, 50.0]),
            ([10.0, -60.0, -60.0, 0.0, -50.0, 0.0], [11.5, -60.2, -59.8, 0.0, -50.1, 0.0]),
        ]
        for speed in (5.0, 18.0, 35.0, 50.0):
            for idx, (q0, q1) in enumerate(test_legs):
                plan = backend.plan_segment(
                    f"a{idx}",
                    f"b{idx}",
                    q0,
                    q1,
                    speed=speed,
                    max_single_step_deg=20.0,
                    sampling_step_deg=2.0,
                )
                samples = np.vstack([np.deg2rad(plan.q_start_deg), plan.sample_points_rad])
                max_step = float(np.max(np.abs(np.rad2deg(np.diff(samples, axis=0)))))
                self.assertLessEqual(
                    max_step,
                    2.0,
                    f"speed={speed}, leg={idx}: 含首尾点的最大相邻步长 {max_step:.4f}° 超过 2.0°！",
                )
                self.assertAlmostEqual(plan.max_actual_sample_step_deg, max_step, places=4)
                self.assertTrue(np.allclose(np.rad2deg(plan.sample_points_rad[-1]), q1, atol=1e-5))
                self.assertAlmostEqual(plan.v_max_deg_s, math.degrees(plan.v_max_rad_s), places=4)
                if speed == 18.0:
                    self.assertAlmostEqual(plan.v_max_rad_s, 0.45, places=4)
                    self.assertAlmostEqual(plan.v_max_deg_s, math.degrees(0.45), places=2)

                pts = np.deg2rad([plan.q_start_deg, *plan.command_waypoints_deg])
                traj = MultiAxisSCurveTrajectory(
                    pts,
                    v_max_rad_s=plan.v_max_rad_s,
                    a_max_rad_s2=plan.a_max_rad_s2,
                    j_max_rad_s3=plan.j_max_rad_s3,
                )
                self.assertAlmostEqual(traj.duration, plan.duration_s, places=9)

    def test_m23_trusted_policy_anti_relaxation_and_transition_evidence_completeness(self) -> None:
        """M2.2 复审 §2 & §3：覆盖全部 8 项策略自放宽/过渡证据缺失反例，并同步验证重建入口。"""
        default_cfg = PHASE2_DIR / "configs" / "default_safe_capture.yaml"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            prof = _make_m2_synthetic_d405_profile()
            prof_path = save_camera_profile(prof, tmp_dir / "v11_ready.yaml")
            out_dir = tmp_dir / "cli_m23"
            proc = _run_cli(
                [
                    sys.executable,
                    "-B",
                    str(DRY_RUN_CLI),
                    "--camera-profile",
                    str(prof_path),
                    "--config",
                    str(default_cfg),
                    "--mode",
                    "orbit_3d",
                    "--synthetic-replay",
                    "--out-dir",
                    str(out_dir),
                ]
            )
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            doc = load_capture_manifest(out_dir / "capture_manifest.json")

            # 正例必须通过
            ok_pos, r_pos = validate_manifest_for_execution(
                doc, trusted_profile_path=prof_path, trusted_config_path=default_cfg
            )
            self.assertTrue(ok_pos, r_pos)

            # 与 m2_2_review_probe.py 对应的全部 8 项变异 + 全程最大步长篡改 + 自碰边距自放宽
            cases = (
                "missing_step",
                "missing_speed",
                "zero_speed",
                "sample_count",
                "late_frame",
                "late_frame_relaxed",
                "small_gap",
                "small_gap_relaxed",
                "self_gap_relaxed",
                "summary_max_step_mismatch",
                "interp_model_mismatch",
            )
            for case in cases:
                d = copy.deepcopy(doc)
                tr = d.transitions[0]
                if case == "missing_step":
                    tr.pop("max_actual_sample_step_deg")
                elif case == "missing_speed":
                    tr.pop("speed_param")
                elif case == "zero_speed":
                    tr["speed_param"] = 0
                elif case == "sample_count":
                    tr["samples_checked"] = tr["samples_planned"] = 1
                elif case.startswith("late_frame"):
                    d.frames[0]["robot_timestamp_s"] = d.frames[0]["timestamp_s"] + 1.0
                    if case.endswith("relaxed"):
                        d.provenance_bindings["sync_policy"]["max_timestamp_skew_ms"] = 1500.0
                elif case.startswith("small_gap"):
                    tr["min_table_geom_dist_mm"] = 1.0
                    d.planning_summary["min_table_geom_dist_mm"] = 1.0
                    if case.endswith("relaxed"):
                        d.planning_summary["table_contact_margin_mm"] = 0.5
                elif case == "self_gap_relaxed":
                    tr["min_self_geom_dist_mm"] = 0.4
                    d.planning_summary["min_self_geom_dist_mm"] = 0.4
                    d.planning_summary["self_contact_margin_mm"] = 0.2
                elif case == "summary_max_step_mismatch":
                    d.planning_summary["max_actual_sample_step_deg"] = 0.01
                elif case == "interp_model_mismatch":
                    tr["interpolation_model"] = "linear_fake"

                ok_case, reasons_case = validate_manifest_for_execution(
                    d, trusted_profile_path=prof_path, trusted_config_path=default_cfg
                )
                self.assertFalse(ok_case, f"M2.3 变异用例 {case} 必须被 validate_manifest_for_execution 拒绝！")
                self.assertTrue(len(reasons_case) > 0, f"M2.3 变异用例 {case} 缺少拒绝原因")

            # 进一步验证真实重建与合成重建入口同样拦截清单自放宽时间偏差与几何边距！
            frames_dir = out_dir / "frames"
            frames_dir.mkdir(parents=True, exist_ok=True)
            accepted_vps = [vp for vp in doc.viewpoints if vp["status"] == "accepted"][:4]
            valid_frames = []
            for idx, vp in enumerate(accepted_vps):
                ok_enc, enc_buf = cv2.imencode(".png", np.full((480, 640, 3), 100, dtype=np.uint8))
                self.assertTrue(ok_enc)
                rgb_rel = f"frames/rgb_{idx:02d}.png"
                (out_dir / rgb_rel).write_bytes(enc_buf.tobytes())
                depth_rel = f"frames/depth_{idx:02d}.npy"
                np.save(str(out_dir / depth_rel), np.full((480, 640), 0.35, dtype=np.float32))
                t_now = 1765860200.0 + idx * 2.0
                valid_frames.append(
                    {
                        "frame_id": f"m23_{idx:02d}",
                        "role": CAPTURE_FRAME_ROLE,
                        "view_id": vp["view_id"],
                        "camera_serial": prof.camera["serial"],
                        "rgb_path": rgb_rel,
                        "rgb_sha256": compute_file_sha256(out_dir / rgb_rel),
                        "depth_m_path": depth_rel,
                        "depth_m_sha256": compute_file_sha256(out_dir / depth_rel),
                        "depth_unit": "meters",
                        "depth_aligned_to": "color",
                        "timestamp_s": t_now,
                        "robot_timestamp_s": t_now + 0.005,
                        "time_base": "unix_epoch_s",
                        "exposure_us": 10000,
                        "T_base_cam_cv_measured_interp": vp["T_base_cam_cv_fk"],
                    }
                )

            real_doc = copy.deepcopy(doc)
            real_doc.dry_run = False
            real_doc.frames = copy.deepcopy(valid_frames)
            self.assertTrue(
                validate_manifest_for_reconstruction(
                    real_doc, run_dir=out_dir, trusted_profile_path=prof_path, trusted_config_path=default_cfg
                )[0]
            )
            # 真实重建入口拦截自放宽 sync_policy (1500ms) + 1s 迟到帧
            real_late_relaxed = copy.deepcopy(real_doc)
            real_late_relaxed.frames[0]["robot_timestamp_s"] = real_late_relaxed.frames[0]["timestamp_s"] + 1.0
            real_late_relaxed.provenance_bindings["sync_policy"]["max_timestamp_skew_ms"] = 1500.0
            self.assertFalse(
                validate_manifest_for_reconstruction(
                    real_late_relaxed, run_dir=out_dir, trusted_profile_path=prof_path, trusted_config_path=default_cfg
                )[0]
            )

            # 合成重建入口同样拦截自放宽 sync_policy 与自放宽桌距下限
            syn_doc = copy.deepcopy(real_doc)
            syn_doc.dry_run = True
            for fr in syn_doc.frames:
                fr["role"] = SYNTHETIC_CAPTURE_FRAME_ROLE
            self.assertTrue(
                validate_manifest_for_synthetic_reconstruction(
                    syn_doc, run_dir=out_dir, trusted_profile_path=prof_path, trusted_config_path=default_cfg
                )[0]
            )
            syn_gap_relaxed = copy.deepcopy(syn_doc)
            syn_gap_relaxed.transitions[0]["min_table_geom_dist_mm"] = 1.0
            syn_gap_relaxed.planning_summary["min_table_geom_dist_mm"] = 1.0
            syn_gap_relaxed.planning_summary["table_contact_margin_mm"] = 0.5
            self.assertFalse(
                validate_manifest_for_synthetic_reconstruction(
                    syn_gap_relaxed, run_dir=out_dir, trusted_profile_path=prof_path, trusted_config_path=default_cfg
                )[0]
            )


if __name__ == "__main__":
    unittest.main()
