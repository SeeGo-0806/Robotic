"""
test_v4_modules.py — V4 全模块离线自动化验收测试：
    1. SafetyGuard 逐关节 MIT 增益限幅 & 动态工作区安全围栏联动
    2. KinematicsVerifier: 官方 SDK (RoboCore v1_2) vs MuJoCo FK 结构一致性实测核验
    3. WorkspaceManager: 合成 D405 深度图 ROI 框选 RANSAC 平面拟合 + ArUco 标牌自动工作区发现
    4. HandEyeCalibrator: 合成 8 姿态 Eye-in-Hand 标定解算精度 (< 1 mm) + ChArUco PNG 生成
    5. MitAutoTuner: 阶跃响应指标评估 & Kp/Kd 收敛推荐算法验证
    6. PySide6 V4 主窗口无头实例化 + 压触/波形/相机组件渲染闭环验证
"""

from __future__ import annotations

import os
import sys
import tempfile
from pathlib import Path

APPS_ROOT = Path(__file__).resolve().parents[2]
REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (str(REPO_ROOT), str(APPS_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cv2
import numpy as np

from studio.calibration.hand_eye import (
    HandEyeCalibrator,
    fit_table_height_from_depth,
    generate_charuco_board_png,
    load_wrist_extrinsic_cv,
    make_T,
    rpy_deg_to_rot,
)
from studio.calibration.kinematics_verifier import KinematicsVerifier
from studio.calibration.mit_autotuner import (
    evaluate_sweep_response,
    generate_benchmark_trajectory,
    recommend_smooth_gains,
    score_benchmark_recording,
)
from studio.calibration.workspace_manager import WorkspaceManager
from studio.core.safety_guard import SafetyGuard
from studio.drivers.realsense_d405 import CameraIntrinsics
from studio.drivers.tactile_driver import TactileDriverWorker


def test_safety_per_joint_mit_and_workspace_fence() -> None:
    print("\n[V4 测试 1] 逐关节 MIT 限幅 & 动态多工作区围栏")
    safety = SafetyGuard.load()
    kp, kd = safety.sanitize_mit_gains([500, 500, 500, 500, 500, 500, 500], [0.0, 0.2, 0.5, 6.0, 0.1, 2.0, 0.0])
    assert all(kp[i] <= safety.mit_kp_per_joint_max[i] for i in range(7))
    assert all((safety.mit_kd_min if i in (0, 1, 2, 6) else 0.50) <= kd[i] <= 5.0 for i in range(7))
    print(f"  ✓ PASS 逐关节安全限幅: kp={kp}, kd={kd}")

    safety.apply_workspace_bounds("tray_a", "托盘 A", 0.20, 0.38, -0.15, 0.15, z_table_m=0.045, z_clearance_m=0.015)
    # Z=0.050 低于托盘 A 的 0.045 + 0.015 = 0.060 -> 必须拦截
    rep_low = safety.check_cartesian_target([0.28, 0.0, 0.050])
    assert rep_low.blocked
    # Z=0.080 在托盘 A 安全范围内 -> 放行
    rep_ok = safety.check_cartesian_target([0.28, 0.0, 0.080])
    assert not rep_ok.blocked
    # Y=0.25 超出托盘 A 围栏 -> 拦截
    rep_out = safety.check_cartesian_target([0.28, 0.25, 0.080])
    assert rep_out.blocked
    print("  ✓ PASS 动态工作区围栏联动 (独立台面 Z + XY 边界) 精确拦截/放行")


def test_kinematics_verifier_sdk_vs_mujoco() -> None:
    print("\n[V4 测试 2] 官方 SDK (v1_2) vs MuJoCo FK 结构一致性核验")
    kv = KinematicsVerifier()
    rep = kv.run_audit(current_joints_deg=[10.0, -60.0, -70.0, 0.0, -45.0, 15.0], save_yaml=False)
    print(f"  {rep.summary}")
    assert len(rep.comparisons) >= 4
    assert rep.max_pos_diff_mm < 2.0, f"FK 位置差异过大: {rep.max_pos_diff_mm} mm"
    assert rep.max_rot_diff_deg < 1.0, f"FK 姿态差异过大: {rep.max_rot_diff_deg} deg"
    print(f"  ✓ PASS SDK vs MuJoCo 多姿态 FK 一致性通过 (最大误差 {rep.max_pos_diff_mm:.3f} mm / {rep.max_rot_diff_deg:.3f}°)")


def test_workspace_roi_and_table_fit() -> None:
    print("\n[V4 测试 3] 腕部 D405 深度图 ROI 框选 RANSAC 建区 & 桌面高度拟合")
    intr = CameraIntrinsics(width=640, height=480, fx=385.0, fy=385.0, cx=320.0, cy=240.0)
    # 模拟腕部相机垂直向下悬停在 (0.28, 0.0, 0.35)，看到 Z=0.032 m 的抬高托盘平面
    R_cam = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
    T_base_cam = make_T(R_cam, [0.28, 0.0, 0.35])
    true_z = 0.032
    depth_m = np.full((480, 640), 0.35 - true_z, dtype=np.float32)
    rng = np.random.default_rng(7)
    depth_m += rng.normal(0.0, 0.001, size=depth_m.shape).astype(np.float32)

    with tempfile.TemporaryDirectory() as td:
        mgr = WorkspaceManager(calib_yaml=Path(td) / "ws.yaml")
        zone, msg = mgr.create_zone_from_roi(200, 140, 440, 340, depth_m, intr, T_base_cam, label="托盘测试区")
        assert zone is not None, msg
        assert abs(zone.z_table_m - true_z) < 0.003, f"RANSAC 台面高度偏差过大: {zone.z_table_m} vs {true_z}"
        print(f"  {msg}")

        ok_t, tz_fit, tilt, tmsg = fit_table_height_from_depth(depth_m, intr, T_base_cam, np.eye(4), save_yaml=False)
        assert ok_t and abs(tz_fit - true_z) < 0.003 and tilt < 1.0
        print(f"  {tmsg}")


def test_hand_eye_solver_and_charuco_png() -> None:
    print("\n[V4 测试 4] Eye-in-Hand 手眼标定数值解算 (< 1 mm) + ChArUco 生成")
    T_true_l6_cam = make_T(rpy_deg_to_rot([5.0, 16.0, -90.0]), [-0.052, 0.006, 0.078])
    T_true_base_board = make_T(rpy_deg_to_rot([0.0, 0.0, 12.0]), [0.30, 0.02, 0.002])

    he = HandEyeCalibrator()
    pose_rpys = [
        ([0.25, -0.05, 0.30], [180, 0, 0]),
        ([0.32, 0.06, 0.28], [165, 15, 10]),
        ([0.22, 0.08, 0.34], [170, -18, -20]),
        ([0.35, -0.08, 0.32], [160, 12, 25]),
        ([0.28, 0.00, 0.26], [175, -14, 35]),
        ([0.24, -0.04, 0.36], [162, 20, -30]),
        ([0.33, 0.05, 0.35], [168, -10, 15]),
        ([0.29, -0.09, 0.29], [158, 8, -18]),
    ]
    for i, (pos, rpy) in enumerate(pose_rpys):
        T_b_l6 = make_T(rpy_deg_to_rot(rpy), pos)
        T_cam_board = np.linalg.inv(T_b_l6 @ T_true_l6_cam) @ T_true_base_board
        ok, _ = he.add_sample(T_b_l6, T_cam_board, [0.0] * 6)
        assert ok

    ok_s, T_est, rmse_mm, smsg = he.solve(save_yaml=False)
    assert ok_s and T_est is not None
    assert len(he.last_comparison) == 4, f"应返回 4 种算法对比: {he.last_comparison}"
    pos_err_mm = float(np.linalg.norm(T_est[:3, 3] - T_true_l6_cam[:3, 3]) * 1000.0)
    assert pos_err_mm < 0.5 and rmse_mm < 0.5
    print(f"  {smsg.splitlines()[0]} (真值误差 {pos_err_mm:.4f} mm)")

    with tempfile.TemporaryDirectory() as td:
        p = generate_charuco_board_png(Path(td) / "test_charuco.png", also_save_pdf=True)
        assert p.exists() and p.stat().st_size > 5000
        assert p.with_suffix(".pdf").exists() and p.with_suffix(".pdf").stat().st_size > 5000
    print("  ✓ PASS 300 DPI ChArUco A4 标定板 PNG + PDF 生成正常")


def test_mit_autotuner_and_smoothness_benchmark() -> None:
    print("\n[V4.2 测试 5] 平滑扫频防卡顿 MIT 调参 + 7.5s 全 6 关节与夹爪平稳度基准测试")
    # 5.1 顿挫/齿槽高频抖动场景（“卡卡的”）-> 必须降低 Kd（绝不拉高 Kd！）
    t = np.linspace(0.0, 2.2, 221)
    q_tgt = 12.0 * np.sin(2.0 * np.pi * t / 2.2)
    v_tgt = 12.0 * (2.0 * np.pi / 2.2) * np.cos(2.0 * np.pi * t / 2.2)
    # 模拟高 Kd 引发高频速度与力矩齿槽抖动
    rng = np.random.default_rng(12)
    q_choppy = q_tgt + 0.35 * np.sin(55.0 * t)
    v_choppy = v_tgt + rng.normal(0.0, 10.5, size=t.shape)
    tau_choppy = 1.5 * np.sin(2.0 * np.pi * t / 2.2) + rng.normal(0.0, 0.75, size=t.shape)
    m_choppy = evaluate_sweep_response(t, q_tgt, q_choppy, v_tgt, v_choppy, tau_choppy, joint_idx=4, kp=170.0, kd=2.4)
    kp_c, kd_c, conv_c = recommend_smooth_gains(m_choppy, kp_max=200.0, kd_max=2.0, kd_min=1.0)
    assert kd_c < 2.4 and not conv_c, f"顿挫场景必须降低 Kd防卡顿: kd={kd_c}"
    print(f"  ✓ PASS 卡顿/顿挫场景: 顿挫={m_choppy.vel_ripple_deg_s:.1f}°/s, 评分={m_choppy.smoothness_score:.0f} -> 自动降 Kd: 2.4→{kd_c}, Kp: 170→{kp_c}")

    # 5.2 运动丝滑但滞后偏大 -> 温和提升 Kp，保持 Kd 在丝滑甜点
    q_lag = 0.80 * q_tgt
    v_lag = 0.80 * v_tgt
    m_lag = evaluate_sweep_response(t, q_tgt, q_lag, v_tgt, v_lag, np.zeros_like(t), joint_idx=1, kp=150.0, kd=1.8)
    kp_l, kd_l, conv_l = recommend_smooth_gains(m_lag, kp_max=320.0, kd_max=3.0, kd_min=1.0)
    assert kp_l > 150.0 and kd_l <= 2.0 and not conv_l
    print(f"  ✓ PASS 丝滑滞后场景: RMS={m_lag.track_rms_deg:.2f}° -> 温和升 Kp: 150→{kp_l}, Kd={kd_l}")

    # 5.3 验证 7.5s 全 6 关节 + 夹爪平稳度验证轨迹：全关节与夹爪覆盖 + 全程 FK 安全 + S/C 评级区分度
    safety = SafetyGuard.load()
    from studio.sim.scene_builder import build_workbench_model
    model, data = build_workbench_model()
    ts, q_traj, v_traj, g_traj, p2_slice = generate_benchmark_trajectory()
    for j in range(6):
        span = float(np.max(q_traj[:, j]) - np.min(q_traj[:, j]))
        assert span >= 20.0, f"J{j+1} 摆幅不足: {span}"
    assert float(np.max(g_traj) - np.min(g_traj)) >= 600.0, "夹爪行程覆盖不足！"
    for k in range(0, len(q_traj), 15):
        fk_rep = safety.check_fk_pose_safety(model, data, np.deg2rad(q_traj[k]))
        assert not fk_rep.blocked, f"验证轨迹第 {k} 帧不安全: {fk_rep.summary_text}"

    # 丝滑好 PD 模拟
    rep_good = score_benchmark_recording(
        ts, q_traj, q_traj + rng.normal(0.0, 0.15, size=q_traj.shape),
        v_traj, v_traj + rng.normal(0.0, 0.8, size=v_traj.shape),
        rng.normal(0.0, 0.04, size=q_traj.shape),
        g_traj, g_traj + rng.normal(0.0, 5.0, size=g_traj.shape),
        p2_slice, safety.mit_kp_per_joint_default, safety.mit_kd_per_joint_default,
        fk_model=model, fk_data=data,
    )
    assert rep_good.overall_score >= 90.0 and rep_good.gripper_z_droop_mm < 2.0
    print(f"  ✓ PASS 丝滑参数验证报告: {rep_good.summary}")

    # 卡顿+下坠差 PD 模拟（Phase 2 夹爪开合时 J2/J3 下垂 4° + 高频抖动）
    q_bad = q_traj + rng.normal(0.0, 1.4, size=q_traj.shape)
    q_bad[p2_slice[0]:p2_slice[1], 1] -= 4.0
    rep_bad = score_benchmark_recording(
        ts, q_traj, q_bad,
        v_traj, v_traj + rng.normal(0.0, 12.0, size=v_traj.shape),
        rng.normal(0.0, 0.65, size=q_traj.shape),
        g_traj, g_traj,
        p2_slice, [260]*7, [3.0]*7,
        fk_model=model, fk_data=data,
    )
    assert rep_bad.overall_score < 70.0 and rep_bad.gripper_z_droop_mm > 3.0
    print(f"  ✓ PASS 卡顿参数识别报告: {rep_bad.summary}")


def test_gripper_latched_target_prevents_droop() -> None:
    print("\n[V4.1 测试 6] 仅调夹爪时锁存期望目标角 + 重力前馈（根治 -Z 下坠）")
    from studio.drivers.real_robot_worker import RealRobotController

    safety = SafetyGuard.load()
    ctrl = RealRobotController(safety)
    captured = {}

    class _FakeRobot:
        def set_robot_state(self, **kwargs):
            captured.update(kwargs)
            return True

    ctrl._robot = _FakeRobot()
    # 假设期望目标角是 [0, -60, -60, 0, -45, 0]，而实际角因重力下垂了 3° -> [0, -63, -63, 0, -45, 0]
    latched = [0.0, -60.0, -60.0, 0.0, -45.0, 0.0]
    ctrl._latched_target_deg = list(latched)
    ctrl._telemetry.angles_deg = [0.0, -63.0, -63.0, 0.0, -45.0, 0.0]
    ctrl._gravity_comp = True
    ctrl._gravity_scale = 0.65

    ctrl._send_latched_gripper_only(320.0, speed=20.0)
    assert captured["target_joints"] == latched, f"必须发送锁存目标角而非下垂实际角: {captured['target_joints']}"
    assert captured["gripper_value"] == 320.0
    assert any(abs(t) > 0.05 for t in captured["torque"][:6]), "必须保留重力前馈力矩而非清零！"
    print(f"  ✓ PASS 调夹爪严格保持目标角 {latched} + 重力前馈 {[round(x, 2) for x in captured['torque'][:6]]} N·m")


def test_qt_v4_window_keyboard_and_full_replay() -> None:
    print("\n[V4.1 测试 7] PySide6 V4.1 极简主窗 + 高级弹窗 + 键盘步进 + 跨线程多路点全序回放")
    import threading
    import time
    assert TactileDriverWorker.sdk_available(), "tactile_sdk 未安装！"
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtCore import Qt
    from PySide6.QtGui import QKeyEvent
    from PySide6.QtWidgets import QApplication
    from studio.ui_qt.main_window import AliciaStudioV4Window

    app = QApplication.instance() or QApplication([])
    win = AliciaStudioV4Window(launch_viewer=False, enable_d405_sim=False)
    app.processEvents()

    # 0. 验证 V5.1 单窗口默认停在轻量主页（未提前拉起 MuJoCo 空转）且 4 页无报错切换
    assert win.page_stack.currentIndex() == 0 and not win._sim_started
    for p_idx in (3, 2, 1, 0):
        win._switch_page(p_idx)
        app.processEvents()
    assert win._sim_started is True

    # 1. 验证内嵌高级标定面板、压触 60 点与 8Hz 节流波形渲染正常
    win.tactile_widget.update_from_real_60pt(np.full(60, 80.0, dtype=np.float32), np.zeros(60, dtype=np.float32))
    win.adv_dialog.telemetry_widget.push_sample(
        [0, -55, -55, 0, -45, 0], [0, -54, -55, 0, -45, 0], [1.2, 5.5, 3.1, 0.4, 0.3, 0.1], [34.0] * 6
    )

    # 2. 验证键盘可调步长微调（步长设 2.0°，按 Q 键令 J1 +2.0°）
    win.jog_mode_cb.setCurrentIndex(0)
    win.jog_step_cb.setCurrentText("2.0°")
    j1_before = win.latest_target_deg[0]
    ev = QKeyEvent(QKeyEvent.KeyPress, Qt.Key_Q, Qt.NoModifier, "q")
    win.keyPressEvent(ev)
    assert abs((win.latest_target_deg[0] - j1_before) - 2.0) < 1e-6, f"键盘步进未生效: {win.latest_target_deg[0]}"
    print(f"  ✓ PASS 键盘微调生效: J1 {j1_before:+.1f}° → {win.latest_target_deg[0]:+.1f}° (步长 2.0°)")

    # 3. 验证真机跨线程多路点全序回放（3 个路点从后台线程触发完成回调，必须连续走完 3/3！）
    win.is_real_mode = True
    executed_indices = []

    def _fake_exec(idx, wait_real_done=False):
        executed_indices.append(idx)
        # 模拟 RealRobotController 后台 Python 线程完成一帧后发射 Qt Signal
        def _bg():
            time.sleep(0.03)
            win.sig_real_traj_done.emit(True)
        threading.Thread(target=_bg, daemon=True).start()
        return True

    win._execute_single_waypoint = _fake_exec
    win.waypoints = [
        {"mode": "MoveJ", "xyz": [0.28, 0.0, 0.18], "joints_deg": [0, -60, -60, 0, -45, 0], "gripper": 900.0, "arch_h": 0.05},
        {"mode": "MoveL", "xyz": [0.32, 0.0, 0.16], "joints_deg": [0, -55, -65, 0, -45, 0], "gripper": 500.0, "arch_h": 0.05},
        {"mode": "Arch", "xyz": [0.26, 0.05, 0.18], "joints_deg": [10, -60, -60, 0, -45, 0], "gripper": 900.0, "arch_h": 0.06},
    ]
    win._on_replay_waypoints()
    deadline = time.perf_counter() + 2.5
    while time.perf_counter() < deadline and win._replay_active:
        app.processEvents()
        time.sleep(0.02)

    assert executed_indices == [0, 1, 2], f"多路点顺序回放未走完全部点: {executed_indices}"
    assert not win._replay_active
    print(f"  ✓ PASS 跨线程多路点顺序回放走完全部 {len(executed_indices)}/3 个路点: {executed_indices}")

    win.is_real_mode = False
    win.close()
    app.processEvents()
    print("  ✓ PASS PySide6 V4.1 极简主窗与独立高级弹窗验证全通过")


def test_speed_band_gain_schedule_and_closed_loop_90() -> None:
    print("\n[V4.3 测试 8] 8 档速度增益调度表自动查表 + 闭环自校准收敛至 ≥90 并自动落盘")
    import shutil
    from studio.calibration.mit_autotuner import MitAutoTuner, SmoothnessBenchmarkReport, SweepMetrics
    from studio.drivers.real_robot_worker import RealRobotController

    with tempfile.TemporaryDirectory() as td:
        tmp_yaml = Path(td) / "safety_limits.yaml"
        shutil.copyfile(r"C:\Robotic\hardware\configs\safety_limits.yaml", tmp_yaml)
        safety = SafetyGuard.load(safety_yaml=tmp_yaml)

        # 1. 验证 8 档速度区间查表 (11-15 ~ 46-50) 与切速自动调度
        keys = safety.get_speed_band_keys()
        assert keys == ["11-15", "16-20", "21-25", "26-30", "31-35", "36-40", "41-45", "46-50"], keys
        ctrl = RealRobotController(safety)
        _, bk1, kp1, _, _ = ctrl.set_speed(13.0)
        _, bk2, kp2, _, _ = ctrl.set_speed(48.0)
        assert bk1 == "11-15" and bk2 == "46-50"
        assert kp2[1] > kp1[1], "高速段 Kp 应自动高于低速段！"
        print(f"  ✓ PASS 速度自动查表调度: speed=13→[{bk1}] J2_Kp={kp1[1]}, speed=48→[{bk2}] J2_Kp={kp2[1]}")

        # 2. 模拟闭环校准：第 1 轮得分 72 (顿挫偏高 + Z下坠 2.5mm)，自动调参后第 2 轮收敛至 93.5 >= 90 并自动写入 YAML！
        tuner = MitAutoTuner(safety)
        round_counter = {"n": 0}

        def _fake_bench(c, speed_setting=None, band_key="", on_progress=None):
            round_counter["n"] += 1
            kp_now = list(c._kp7)
            kd_now = list(c._kd7)
            gs_now = float(c._gravity_scale)
            if round_counter["n"] == 1:
                # 第 1 轮：刻意给顿挫偏高与 Z 下坠
                per_j = [
                    SweepMetrics(j, kp_now[j], kd_now[j], 12.0, 1.8 if j == 1 else 0.7, 2.5, 6.8 if j == 4 else 2.0, 0.2, 3.0, 72.0 if j in (1, 4) else 92.0, "顿挫/滞后", "自动微调")
                    for j in range(6)
                ]
                return SmoothnessBenchmarkReport(
                    True, False, 76.0, "B", 2.4, 20.0, per_j, kp_now, kd_now, gs_now, band_key, float(speed_setting or 18.0)
                )
            else:
                # 第 2 轮：验证上一轮自动更新已经把 J4 Kd 降下来、J2 Kp 升上去、重力前馈升上去！
                assert kd_now[4] < kp1[4] and gs_now > 0.65
                per_j = [
                    SweepMetrics(j, kp_now[j], kd_now[j], 12.0, 0.5, 0.9, 1.5, 0.05, 2.0, 94.0, "丝滑精准", "保持")
                    for j in range(6)
                ]
                return SmoothnessBenchmarkReport(
                    True, False, 94.0, "S 丝滑优秀", 0.8, 12.0, per_j, kp_now, kd_now, gs_now, band_key, float(speed_setting or 18.0)
                )

        # 将持久化路径重定向到临时文件避免污染实验室实测 YAML
        orig_save = safety.save_speed_band_gains
        safety.save_speed_band_gains = lambda bk, kp, kd, gs, score, calibrated=True: orig_save(
            bk, kp, kd, gs, score, calibrated=calibrated, safety_yaml=tmp_yaml
        )
        tuner.run_smoothness_benchmark = _fake_bench

        res = tuner.run_closed_loop_speed_calibration(ctrl, band_keys=["16-20"], target_score=90.0, max_iters_per_band=5)
        assert res.ok and not res.aborted
        assert res.band_scores["16-20"] >= 90.0 and round_counter["n"] == 2

        # 重新从临时 YAML 加载，验证已自动落盘且下次切 speed=18 自动调用！
        reloaded = SafetyGuard.load(safety_yaml=tmp_yaml)
        bk_r, kp_r, kd_r, gs_r, cal_r, sc_r = reloaded.lookup_mit_gains_for_speed(18.0)
        assert bk_r == "16-20" and cal_r is True and sc_r >= 90.0 and gs_r > 0.65
        print(f"  ✓ PASS 闭环 2 轮自动达标 {sc_r:.1f}分 (≥90) 并自动写入 YAML: [{bk_r}] gs={gs_r}, Kp={kp_r[:6]}")


def test_dynamics_sysid_recovery_and_passivity() -> None:
    print("\n[V5.0 测试 9] 工业级 34 参动力学/摩擦 SysID 辨识 + 3秒负载快检 + 无源安全前馈")
    import mujoco
    from studio.calibration.dynamics_sysid import (
        GRAVITY_ACCEL,
        DynamicsProfileManager,
        compute_urdf_gravity_and_payload_regressor,
        generate_static_payload_poses,
        generate_sysid_excitation_trajectory,
        identify_dynamics_from_recording,
        identify_payload_from_static_samples,
    )
    from studio.core.safety_guard import ARM_JOINTS
    from studio.sim.scene_builder import build_workbench_model

    safety = SafetyGuard.load()
    model, data = build_workbench_model()
    dof_cols = [int(model.joint(j).dofadr[0]) for j in ARM_JOINTS]

    # 9.1 解析校验 link6 负载回归矩阵 Y_payload(q) 与势能数值微分的绝对一致性 (< 1e-6 N·m)
    q_chk = np.deg2rad([15.0, -50.0, -65.0, 25.0, -35.0, 40.0])
    m_true = 0.28
    com_true = np.array([0.025, -0.015, 0.065], dtype=np.float64)
    theta_p_true = np.array([m_true, m_true * com_true[0], m_true * com_true[1], m_true * com_true[2]])
    _, Y_chk = compute_urdf_gravity_and_payload_regressor(model, data, dof_cols, q_chk)
    tau_analytic = Y_chk @ theta_p_true

    def _payload_potential(q_r: np.ndarray) -> float:
        for i, jn in enumerate(ARM_JOINTS):
            data.joint(jn).qpos[0] = float(q_r[i])
        mujoco.mj_forward(model, data)
        p_w = data.body("link6").xpos + data.body("link6").xmat.reshape(3, 3) @ com_true
        return float(m_true * GRAVITY_ACCEL * p_w[2])

    tau_fd = np.zeros(6, dtype=np.float64)
    h = 1e-6
    for j in range(6):
        qp = q_chk.copy()
        qm = q_chk.copy()
        qp[j] += h
        qm[j] -= h
        tau_fd[j] = (_payload_potential(qp) - _payload_potential(qm)) / (2.0 * h)
    max_diff = float(np.max(np.abs(tau_analytic - tau_fd)))
    assert max_diff < 1e-5, f"Y_payload 回归矩阵与势能梯度不匹配: {max_diff}"
    print(f"  ✓ PASS link6 负载重力回归矩阵解析精度验证通过 (最大偏差 {max_diff:.2e} N·m)")

    # 9.2 验证 15s 傅里叶激励轨迹全程 FK 安全且起止速度≈0
    ts, q_deg, dq_deg, ddq_deg = generate_sysid_excitation_trajectory(duration_s=15.0, dt=0.010, safety=safety)
    for idx in range(0, len(q_deg), 20):
        rep_fk = safety.check_fk_pose_safety(model, data, np.deg2rad(q_deg[idx]))
        assert not rep_fk.blocked, f"SysID 激励第 {idx} 帧未通过 FK 预检: {rep_fk.summary_text}"
    assert float(np.max(np.abs(dq_deg[0]))) < 0.5 and float(np.max(np.abs(dq_deg[-1]))) < 0.5

    # 9.3 合成带真实噪声的 100 Hz 力矩记录，验证 29 参满秩联合辨识恢复精度 (R² > 0.98)
    q_rad = np.deg2rad(q_deg)
    dq_rad = np.deg2rad(dq_deg)
    ddq_rad = np.deg2rad(ddq_deg)
    g_true = np.full(6, 1.04, dtype=np.float64)
    I_true = np.array([0.035, 0.085, 0.055, 0.018, 0.014, 0.010], dtype=np.float64)
    fc_true = np.array([0.35, 0.55, 0.42, 0.22, 0.18, 0.15], dtype=np.float64)
    fv_true = np.array([0.18, 0.25, 0.20, 0.12, 0.10, 0.08], dtype=np.float64)
    bias_true = np.array([0.005, -0.008, 0.006, -0.004, 0.004, -0.004], dtype=np.float64)
    rng = np.random.default_rng(42)

    tau_meas = np.zeros_like(q_rad)
    for k in range(len(ts)):
        t_u, Y_p = compute_urdf_gravity_and_payload_regressor(model, data, dof_cols, q_rad[k])
        tau_meas[k] = (
            g_true * t_u
            + Y_p @ theta_p_true
            + I_true * ddq_rad[k]
            + fc_true * np.tanh(dq_rad[k] / 0.06)
            + fv_true * dq_rad[k]
            + bias_true
            + rng.normal(0.0, 0.025, size=6)
        )

    prof, rep_sys = identify_dynamics_from_recording(
        ts, q_rad, dq_rad, tau_meas, model, data, dof_cols, profile_id="with_d405_tactile"
    )
    assert rep_sys.ok and prof.r2_overall > 0.98, f"SysID 拟合度不足: R²={prof.r2_overall}"
    assert abs(prof.payload_mass_kg - m_true) < 0.02, f"负载质量恢复偏差大: {prof.payload_mass_kg} vs {m_true}"
    assert float(np.max(np.abs(np.asarray(prof.coulomb_nm) - fc_true))) < 0.06, f"静摩擦恢复偏差大: {prof.coulomb_nm}"
    assert float(np.max(np.abs(np.asarray(prof.viscous_nms_rad) - fv_true))) < 0.06, f"粘性摩擦恢复偏差大: {prof.viscous_nms_rad}"
    assert float(np.max(np.abs(np.asarray(prof.inertia_kgm2) - I_true))) < 0.015, f"惯量恢复偏差大: {prof.inertia_kgm2}"
    print(f"  ✓ PASS {rep_sys.summary}")

    # 9.4 验证无源性：静止时摩擦/惯量前馈严格为 0（绝不引起零速震颤），运动时平滑开启
    tau_rest_all = prof.compute_feedforward_torque_7(model, data, dof_cols, q_chk, dq_ref_rad=[0.0] * 6, ddq_ref_rad=[0.0] * 6)
    tau_rest_g = prof.compute_feedforward_torque_7(model, data, dof_cols, q_chk, dq_ref_rad=None, ddq_ref_rad=None, friction_enabled=False, inertia_enabled=False)
    assert np.allclose(tau_rest_all, tau_rest_g, atol=1e-9), "静止时摩擦与惯量前馈必须严格为 0！"
    tau_move = prof.compute_feedforward_torque_7(model, data, dof_cols, q_chk, dq_ref_rad=[0.4] * 6, ddq_ref_rad=[1.0] * 6)
    assert all(tau_move[j] > tau_rest_all[j] for j in range(6)), "正向加速运动时摩擦+惯量前馈必须正向助力！"

    # 9.5 验证 3 秒静态末端负载快检（换装 450g 末端件，保持原摩擦/惯量不变）
    poses_deg = generate_static_payload_poses(safety=safety)
    m_new = 0.45
    com_new = np.array([0.012, 0.018, 0.080], dtype=np.float64)
    tp_new = np.array([m_new, m_new * com_new[0], m_new * com_new[1], m_new * com_new[2]])
    q_s = [np.deg2rad(p) for p in poses_deg]
    t_s = []
    for qr in q_s:
        t_u, Y_p = compute_urdf_gravity_and_payload_regressor(model, data, dof_cols, qr)
        t_s.append(np.asarray(prof.gravity_scale_per_joint) * t_u + Y_p @ tp_new + np.asarray(prof.bias_nm))
    prof_new, rep_pay = identify_payload_from_static_samples(q_s, t_s, prof, model, data, dof_cols)
    assert rep_pay.ok and abs(prof_new.payload_mass_kg - m_new) < 0.02, f"负载快检偏差: {prof_new.payload_mass_kg}"
    assert np.allclose(prof_new.coulomb_nm, prof.coulomb_nm, atol=1e-4), "负载快检不得篡改已辨识摩擦参数！"
    print(f"  ✓ PASS {rep_pay.summary}")

    # 9.6 验证命名档案 YAML 持久化与重载
    with tempfile.TemporaryDirectory() as td:
        mgr = DynamicsProfileManager(yaml_path=Path(td) / "dynamics_sysid.yaml")
        mgr.upsert_profile(prof_new, activate=True, save_yaml=True)
        mgr2 = DynamicsProfileManager(yaml_path=Path(td) / "dynamics_sysid.yaml")
        p_re = mgr2.get_active()
        assert p_re.calibrated and abs(p_re.payload_mass_kg - m_new) < 0.02
        kp_p, kd_p = p_re.suggest_physics_pd_priors(25.0, safety)
        assert len(kp_p) == 7 and len(kd_p) == 7
        print(f"  ✓ PASS 命名动力学档案持久化与物理 PD 先验推荐通过: Kp={[int(x) for x in kp_p[:6]]}, Kd={kd_p[:6]}")


def test_bayesian_optimizer_convergence() -> None:
    print("\n[V5.0 测试 10] 逐轴 2D Matérn-5/2 高斯过程贝叶斯寻优 (GP-EI) 少样本收敛验证")
    from studio.calibration.mit_autotuner import PerJointBayesianOptimizer, SmoothnessBenchmarkReport, SweepMetrics

    safety = SafetyGuard.load()
    bo = PerJointBayesianOptimizer(safety)
    rng = np.random.default_rng(2026)

    # 模拟 6 个轴各自不同的真实最优平滑甜点 (kp*, kd*)：偏高 Kd 产生卡顿惩罚，偏低 Kp 产生滞后惩罚
    true_kp = [175.0, 230.0, 210.0, 145.0, 130.0, 105.0]
    true_kd = [1.55, 1.95, 1.75, 1.25, 1.15, 1.05]

    def _sim_eval(kp7, kd7):
        per_j = []
        for j in range(6):
            dkp = (kp7[j] - true_kp[j]) / 55.0
            dkd = (kd7[j] - true_kd[j]) / 0.55
            # 模拟 Kd 过高造成显著顿挫、Kp 过低造成滞后
            rip = 1.6 + max(0.0, (kd7[j] - true_kd[j]) * 8.5) + 0.8 * abs(dkp)
            rms = 0.45 + max(0.0, (true_kp[j] - kp7[j]) * 0.022) + 0.25 * abs(dkd)
            sc = float(np.clip(97.5 - 16.0 * (dkp ** 2) - 22.0 * (dkd ** 2) + rng.normal(0.0, 0.35), 25.0, 99.0))
            per_j.append(SweepMetrics(j, kp7[j], kd7[j], 12.0, round(rms, 2), round(rms * 1.5, 2), round(rip, 2), 0.1, 2.0, round(sc, 1)))
        mean_sc = float(np.mean([m.smoothness_score for m in per_j]))
        return SmoothnessBenchmarkReport(True, False, round(mean_sc, 1), "S", 0.6, 15.0, per_j, list(kp7), list(kd7), 0.92, "21-25", 23.0)

    # 故意从远离最优的糟糕初值出发（J2/J3 Kp 偏低滞后 + J4~J6 Kd 偏高发涩）
    kp_cur = [120.0, 145.0, 135.0, 195.0, 185.0, 155.0, 150.0]
    kd_cur = [2.40, 2.75, 2.55, 2.05, 1.90, 1.70, 1.80]
    gs = 0.90

    first_score = None
    best_score = -1.0
    for trial in range(1, 8):
        rep = _sim_eval(kp_cur, kd_cur)
        if first_score is None:
            first_score = rep.overall_score
        best_score = max(best_score, rep.overall_score)
        kp_cur, kd_cur, gs = bo.suggest_next(rep, gs)
        # 严格校验每次 GP-EI 推荐都在安全边界内
        skp, skd = safety.sanitize_mit_gains(kp_cur, kd_cur)
        assert skp == kp_cur and skd == kd_cur

    comb_kp, comb_kd = bo.get_combined_best(150.0, 1.8)
    comb_rep = _sim_eval(comb_kp, comb_kd)
    final_score = max(best_score, comb_rep.overall_score)
    assert first_score < 78.0 and final_score >= 92.0, f"GP-BO 收敛不足: init={first_score} -> final={final_score}"
    print(f"  ✓ PASS GP-EI 贝叶斯寻优 7 轮内从劣质初值 {first_score:.1f} 分收敛至 {final_score:.1f} 分 (≥92)!")


def test_opencv51_charuco_and_vision_lesson_plugins() -> None:
    print("\n[V5.1 测试 11] OpenCV 5.1 ChArUco 回归 + D405 畸变 coeffs + 课程视觉插件挂载与异常隔离")
    from studio.calibration.hand_eye import T_LINK6_TOOL0
    from studio.calibration.lesson_plugin_runner import AsyncVisionPluginRunner, discover_lesson_plugins

    # 11.1 构造标准合成 ChArUco 图像，验证 OpenCV 5.1.0 下 HandEyeCalibrator.detect_board_pose 不崩溃且准确检出
    he = HandEyeCalibrator()
    board_gray = he._board.generateImage((300, 420), marginSize=16, borderBits=1)
    canvas = np.full((480, 640), 235, dtype=np.uint8)
    canvas[30:450, 170:470] = board_gray
    rgb = cv2.cvtColor(canvas, cv2.COLOR_GRAY2RGB)
    depth_m = np.full((480, 640), 0.30, dtype=np.float32)
    intr = CameraIntrinsics(640, 480, 385.0, 385.0, 320.0, 240.0, coeffs=(-0.03, 0.01, 0.0, 0.0, 0.0))

    ok, T_cb, vis, msg = he.detect_board_pose(rgb, intr)
    assert ok and T_cb is not None and vis.shape == rgb.shape, f"OpenCV 5.1 ChArUco 检测失败: {msg}"
    print(f"  ✓ PASS OpenCV 5.1 ChArUco 检出与安全绘制通过: {msg}")

    # 11.2 扫描并加载 my_examples/02a, 02b, 02c 课程插件 + 验证 02c 采样接口
    metas = discover_lesson_plugins()
    stems = [m.module_stem for m in metas]
    assert "02a_d405_intrinsics_depth" in stems and "02b_fiducial_tags_pnp" in stems and "02c_hand_eye_calibration" in stems, stems
    print(f"  ✓ PASS 自动发现课程插件 ({len(stems)} 个): {stems}")

    runner = AsyncVisionPluginRunner()
    robot_st = {
        "T_base_link6": np.eye(4, dtype=np.float64),
        "T_base_tool0": T_LINK6_TOOL0.copy(),
        "joints_deg": [0.0, -55.0, -55.0, 0.0, -45.0, 0.0],
    }
    intr_d = intr.to_plugin_dict()
    try:
        for meta in metas:
            ok_l, lmsg = runner.load(meta.file_path)
            assert ok_l, lmsg
            res = runner.process_sync(rgb, depth_m, intr_d, robot_st)
            assert not res.error_text and res.annotated_rgb is not None, f"{meta.module_stem} 帧处理失败: {res.error_text}"
            if meta.module_stem == "02c_hand_eye_calibration":
                assert runner.has_capture_support()
                ok_c, cmsg = runner.capture_sample(robot_st["T_base_link6"], robot_st["joints_deg"])
                assert ok_c, f"02c 插件采样失败: {cmsg}"
                print(f"  ✓ PASS 02c 挂载采样通过: {cmsg}")

        # 11.3 异常隔离验证：损坏插件抛异常不能崩溃主程序
        with tempfile.TemporaryDirectory() as td:
            bad_py = Path(td) / "bad_plugin.py"
            bad_py.write_text(
                "class Bad:\n"
                "    name = 'bad'\n"
                "    def process_frame(self, rgb, depth_m, intr, robot_state=None):\n"
                "        raise RuntimeError('simulated bug')\n"
                "def create_plugin():\n"
                "    return Bad()\n",
                encoding="utf-8",
            )
            ok_b, _ = runner.load(bad_py)
            assert ok_b
            res_b = runner.process_sync(rgb, depth_m, intr_d, robot_st)
            assert res_b.error_text and res_b.annotated_rgb is None
            print("  ✓ PASS 插件帧异常隔离通过（自动捕获异常并回退原图）")
    finally:
        runner.stop()


def test_scurve_soft_start_all_regimes_and_zero_kick() -> None:
    print("\n[V5.2 测试 12] 7 段限加加速度 S 曲线全 4 工况解析校验 + 高速 MoveJ 柔顺缓启零冲击验证")
    from studio.core.smooth_motion import MultiAxisSCurveTrajectory, SCurveProfile
    from studio.drivers.real_robot_worker import RealRobotController

    # 12.1 全部 4 种几何工况边界与三重上限校验 (v_max, a_max, j_max)
    cases = [
        ("长程高速巡航", 1.80, 1.25, 1.40, 4.50),
        ("低速三角加速", 0.80, 0.25, 1.40, 4.50),
        ("中短程无巡航", 0.65, 1.25, 1.40, 4.50),
        ("极短程双三角", 0.08, 1.25, 1.40, 4.50),
    ]
    for cname, dist, vm, am, jm in cases:
        prof = SCurveProfile.build(dist, v_max=vm, a_max=am, j_max=jm)
        ts = np.linspace(0.0, prof.duration, 400)
        vals = [prof.evaluate(float(t)) for t in ts]
        ss = np.array([v[0] for v in vals])
        vs = np.array([v[1] for v in vals])
        accs = np.array([v[2] for v in vals])
        assert abs(ss[0]) < 1e-9 and abs(ss[-1] - dist) < 1e-6, f"{cname} 端点位置偏差"
        assert abs(vs[0]) < 1e-9 and abs(vs[-1]) < 1e-6, f"{cname} 端点速度非零"
        assert abs(accs[0]) < 1e-9 and abs(accs[-1]) < 1e-6, f"{cname} 端点加速度非零"
        assert float(np.max(vs)) <= vm + 1e-5, f"{cname} 超速: {np.max(vs)} > {vm}"
        assert float(np.max(np.abs(accs))) <= am + 1e-5, f"{cname} 超加速度: {np.max(np.abs(accs))} > {am}"
        # 校验高速下首 10ms 速度严格平滑缓启（绝无速度阶跃！）
        _, v_10ms, a_10ms, _ = prof.evaluate(0.010)
        assert v_10ms < 0.005 and a_10ms <= jm * 0.010 + 1e-5
        print(
            f"  ✓ PASS {cname}: T={prof.duration:.2f}s | v_peak={prof.peak_vel:.2f}≤{vm} rad/s | "
            f"a_peak={prof.peak_acc:.2f}≤{am} rad/s² | t=10ms v={v_10ms:.4f} rad/s"
        )

    # 12.2 验证 6 轴 MoveL PCHIP + 7 段 S 曲线无拐点尖峰
    nodes = np.deg2rad([
        [0.0, -55.0, -55.0, 0.0, -45.0, 0.0],
        [12.0, -60.0, -50.0, 8.0, -40.0, 10.0],
        [25.0, -65.0, -45.0, 16.0, -35.0, 20.0],
        [38.0, -58.0, -52.0, 22.0, -42.0, 30.0],
    ])
    traj = MultiAxisSCurveTrajectory(nodes, v_max_rad_s=1.25, a_max_rad_s2=1.40, j_max_rad_s3=4.50)
    q0, dq0, ddq0 = traj.sample(0.0)
    q1, dq1, ddq1 = traj.sample(traj.duration)
    assert np.allclose(q0, nodes[0], atol=1e-6) and np.allclose(q1, nodes[-1], atol=1e-6)
    assert float(np.max(np.abs(dq0))) < 1e-6 and float(np.max(np.abs(dq1))) < 1e-6

    # 12.3 验证真机 MoveJ (speed=45, 跨度 40°) 自动路由走 100 Hz S 曲线缓启而非固件线性速度阶跃！
    safety = SafetyGuard.load()
    ctrl = RealRobotController(safety)
    sent_frames = []

    class _FakeMitRobot:
        def send_mit_command(self, params):
            sent_frames.append(params)

        def set_robot_state(self, **kwargs):
            return True

        def get_robot_state(self, *_args, **_kwargs):
            from types import SimpleNamespace
            return SimpleNamespace(angles=np.deg2rad([0., -55., -55., 0., -45., 0.]),
                                   velocities=[0.] * 6, gripper=900., timestamp=ctrl._wall_clock(),
                                   torques=None, kps=None, kds=None, temperatures=None)

    ctrl._robot = _FakeMitRobot()
    ctrl._telemetry.control_mode = "MIT"
    ctrl._telemetry.angles_deg = [0.0, -55.0, -55.0, 0.0, -45.0, 0.0]
    ctrl._telemetry.gripper = 900.0
    ok_m = ctrl._execute_firmware_move([40.0, -55.0, -55.0, 0.0, -45.0, 0.0], gripper=900.0, speed=45.0, wait_done=True)
    assert ok_m and len(sent_frames) >= 40, f"MoveJ 未走 100Hz S 曲线流控: frames={len(sent_frames)}"
    v_first = abs(float(sent_frames[0][0].vel_ref))
    v_peak = max(abs(float(f[0].vel_ref)) for f in sent_frames)
    assert v_first < 0.01 and v_peak > 0.50, f"起步未缓启或未达高速: v_first={v_first}, v_peak={v_peak}"
    print(f"  ✓ PASS MoveJ (speed=45, 40°) 自动走 100Hz 7段S曲线: 共 {len(sent_frames)} 帧, 首帧速度 {v_first:.4f} rad/s → 峰值 {v_peak:.2f} rad/s (零起步阶跃!)")


def test_tactile_adaptive_gripper_multi_material_and_slip() -> None:
    print("\n[V5.4 测试 13] 最小充分力 50Hz 压触自适应力控（轻硬物小mN / 软弹包络 / 薄壁防扁 / 重物抬升滑移按需补力 / 搬运同帧保力）")
    from studio.drivers.real_robot_worker import RealRobotController
    from studio.robot_pack import AliciaControlPack
    from studio.tactile.gripper_force_ctrl import (
        AdaptiveGraspStrategy,
        AdaptiveTactileGripperController,
        TactileFeatures,
        TactileGraspProfile,
        TactileGraspProfileManager,
    )

    def _run_virtual_material(
        g_touch: float,
        force_fn,
        *,
        active_taxels: int = 16,
        stress_conc: float = 0.14,
        slip_at_step: Optional[int] = None,
        total_steps: int = 240,
    ):
        ctrl = AdaptiveTactileGripperController(TactileGraspProfile())
        g_act = 820.0
        ctrl.start_grasp(g_act)
        dt = 0.020
        hold_forces: List[float] = []
        min_g_seen = 1000.0
        cop_x = 24.0
        slip_drop = 1.0

        for step_i in range(total_steps):
            if slip_at_step is not None and step_i == slip_at_step:
                cop_x = 28.5     # 模拟抬升时物体滑移导致 CoP 瞬移 +4.5 mm
                slip_drop = 0.72  # 同步切向滑移引起法向力骤降 28%
            elif slip_at_step is not None and step_i > slip_at_step + 4:
                slip_drop = 1.0

            dg = max(0.0, g_touch - g_act)
            f_mn = max(0.0, float(force_fn(dg, step_i, ctrl.state == "PROBING" and ctrl._probe_in_relax)) * slip_drop)
            feat = TactileFeatures(
                left_force_mn=f_mn,
                right_force_mn=f_mn,
                effective_force_mn=f_mn,
                peak_taxel_mn=f_mn * stress_conc,
                active_taxels=active_taxels if f_mn > 50 else 0,
                stress_conc=stress_conc if f_mn > 50 else 0.0,
                cop_left_mm=(cop_x, 0.0) if f_mn > 50 else None,
                cop_right_mm=(cop_x, 0.0) if f_mn > 50 else None,
                connected_left=True,
                connected_right=True,
                valid=True,
            )
            g_cmd, kp7_cmd, st = ctrl.step(dt, g_act, feat, m7_temp_c=36.0)
            g_act = g_act + 0.36 * (g_cmd - g_act)
            min_g_seen = min(min_g_seen, g_act)
            if st.state == "HOLDING" and ctrl._hold_t > 0.65 and (slip_at_step is None or step_i < slip_at_step):
                hold_forces.append(st.force_mn)

        return ctrl.get_status(), hold_forces, min_g_seen

    # 13.1 轻质硬物（笔/小石块，K=135 mN/u，小接触面 6 点 -> 指尖早停 + 极轻巧初力 140~360 mN，绝不硬挤！）
    st_rigid, hf_rigid, _ = _run_virtual_material(
        g_touch=580.0,
        force_fn=lambda dg, _i, _rel: 135.0 * dg,
        active_taxels=6,
        stress_conc=0.28,
    )
    assert st_rigid.state == "HOLDING" and st_rigid.strategy is not None
    assert 135.0 <= st_rigid.strategy.target_force_mn <= 380.0, f"轻硬物初力应贴合实测指尖轻握区间: {st_rigid.strategy.target_force_mn}"
    assert st_rigid.strategy.max_safe_force_mn >= 2000.0, f"硬物滑移防掉落天花板应留足余量: {st_rigid.strategy.max_safe_force_mn}"
    assert st_rigid.strategy.adaptive_kp7 >= 200.0, f"硬物 Kp7 应偏刚: {st_rigid.strategy.adaptive_kp7}"
    ripple_rigid = 100.0 * float(np.std(hf_rigid)) / max(1.0, float(np.mean(hf_rigid)))
    assert ripple_rigid < 6.0, f"硬物恒力振荡过大: {ripple_rigid:.2f}%"
    print(
        f"  ✓ PASS 轻硬物指尖轻握: K={st_rigid.strategy.k_eff_mn_per_u:.1f} mN/u (6点) → "
        f"温和初力 F_tgt={st_rigid.target_force_mn:.0f}mN (纹波 {ripple_rigid:.1f}%), 防滑上限={st_rigid.strategy.max_safe_force_mn:.0f}mN"
    )

    # 13.2 软弹性体（大面积包络海绵，K=7.5 mN/u，28 个有效受力点，均匀低面压 -> 总 mN 可高于轻硬物！）
    st_soft, hf_soft, _ = _run_virtual_material(
        g_touch=600.0,
        force_fn=lambda dg, _i, in_rel: (7.5 * dg) * (0.90 if in_rel else 1.0),
        active_taxels=28,
        stress_conc=0.14,
    )
    assert st_soft.state == "HOLDING" and st_soft.strategy is not None
    assert st_soft.strategy.target_force_mn > st_rigid.strategy.target_force_mn, "大面积包络软物总 mN 应自然高于小面积轻硬物！"
    assert st_soft.strategy.adaptive_kp7 <= 130.0, f"软物 Kp7 应自动柔顺降刚度: {st_soft.strategy.adaptive_kp7}"
    ripple_soft = 100.0 * float(np.std(hf_soft)) / max(1.0, float(np.mean(hf_soft)))
    assert ripple_soft < 6.0, f"软物恒力振荡过大: {ripple_soft:.2f}%"
    print(
        f"  ✓ PASS 软弹包络自适应: K={st_soft.strategy.k_eff_mn_per_u:.1f} mN/u (28点) → "
        f"均匀面压 F_tgt={st_soft.target_force_mn:.0f}mN > 轻硬物 {st_rigid.target_force_mn:.0f}mN (纹波 {ripple_soft:.1f}%), Kp7={st_soft.kp7_cmd:.0f}"
    )

    # 13.3 易形变薄壁（空纸杯/瓶盖：贴合实测 6 点接触，前段 K=46 mN/u，压过 Δg=6 后屈服塌陷 K_late=8 mN/u）
    st_cup, _, min_g_cup = _run_virtual_material(
        g_touch=600.0,
        force_fn=lambda dg, _i, in_rel: (46.0 * min(dg, 6.0) + 8.0 * max(0.0, dg - 6.0)) * (0.86 if in_rel else 1.0),
        active_taxels=6,
        stress_conc=0.24,
    )
    assert st_cup.state == "HOLDING" and st_cup.strategy is not None
    assert st_cup.strategy.target_force_mn <= 220.0, f"易形变薄壁未主动降力保护: {st_cup.strategy.target_force_mn}"
    assert min_g_cup >= st_cup.strategy.g_min_guard - 2.0, f"薄壁被压破硬底线: min_g={min_g_cup} < {st_cup.strategy.g_min_guard}"
    print(
        f"  ✓ PASS 薄壁防捏扁: yield_ratio={st_cup.strategy.yield_ratio:.2f} → "
        f"自动护形 F_tgt={st_cup.target_force_mn:.0f}mN, 守住形变底线 g={min_g_cup:.1f}≥{st_cup.strategy.g_min_guard:.1f}"
    )

    # 13.4 重硬物抬升滑移按需补力（静止轻握，抬升触发滑移才按需加力！）
    st_slip, _, _ = _run_virtual_material(
        g_touch=580.0,
        force_fn=lambda dg, _i, _rel: 65.0 * dg,
        active_taxels=10,
        stress_conc=0.20,
        slip_at_step=190,
        total_steps=240,
    )
    assert st_slip.state == "HOLDING" and st_slip.strategy is not None
    assert st_slip.slip_events >= 1 and st_slip.slip_boost_mn > 0.0, f"未触发抬升滑移补力: {st_slip}"
    assert st_slip.target_force_mn <= st_slip.strategy.max_safe_force_mn + 1e-3
    print(f"  ✓ PASS 抬升按需防滑补力: 触发 {st_slip.slip_events} 次, 补力 +{st_slip.slip_boost_mn:.0f}mN ≤ 安全上限 {st_slip.strategy.max_safe_force_mn:.0f}mN")

    # 13.4b HOLDING 防过压最高优先级回归（覆写 067 反例：单独/组合保护、多帧、目标差不误判滑移、解除恢复、正常滑移）
    def _make_hold_ctrl():
        c = AdaptiveTactileGripperController(TactileGraspProfile())
        c.state = "HOLDING"
        c.g_cmd = 500.0
        c.strategy = AdaptiveGraspStrategy(520.0, 20.0, 20.0, 20.0, 1.0, 1.0, 0.4, 0.4, g_min_guard=480.0)
        # 按真实 PROBING -> HOLDING 进入状态补齐初始 CoP 参考
        c._cop_ref_l = (24.0, 0.0)
        c._cop_ref_r = (24.0, 0.0)
        return c

    def _prime_stable_50(c: AdaptiveTactileGripperController) -> None:
        f_ok = TactileFeatures(
            left_force_mn=250.0, right_force_mn=250.0, effective_force_mn=500.0,
            peak_taxel_mn=60.0, active_taxels=10, cop_left_mm=(24.0, 0.0), cop_right_mm=(24.0, 0.0),
            connected_left=True, connected_right=True, valid=True,
        )
        for _ in range(50):
            g_out, _, _ = c.step(0.01, 500.0, f_ok, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
            assert g_out == 500.0
        assert c._slip_events == 0 and c._slip_boost_mn == 0.0

    # (1) 复现 hold2.py 组合反例：50 帧稳定后第 51~55 帧同时出现力骤降 + CoP 漂移 + 单点饱和 + 堵转力矩 -> 严禁收紧、严禁积攒补力！
    fc_combo = _make_hold_ctrl()
    _prime_stable_50(fc_combo)
    f_combo_lock = TactileFeatures(
        left_force_mn=120.0, right_force_mn=80.0, effective_force_mn=200.0,
        peak_taxel_mn=120.0, active_taxels=4, cop_left_mm=(29.0, 0.0), cop_right_mm=(29.0, 0.0),
        connected_left=True, connected_right=True, valid=True,
    )
    for _ in range(5):
        g_out, _, st_lk = fc_combo.step(0.01, 500.0, f_combo_lock, m7_temp_c=35.0, m7_torque_nm=0.40, g_sent=500.0)
        assert g_out >= 500.0, f"组合锁停期间仍收紧: g_out={g_out}"
        assert fc_combo._slip_events == 0 and fc_combo._slip_boost_mn == 0.0, f"锁停期间积攒了补力: {fc_combo._slip_events}/{fc_combo._slip_boost_mn}"
        assert "已锁停防过压" in st_lk.message

    # (2) 解除锁停后的短锁/长锁恢复（覆盖 1、2、3、5 帧锁停 + 30 帧恒定 200mN 恢复，消除 EMA 残差误补，并保留恢复后的真实新滑移检测）
    f_recover = TactileFeatures(
        left_force_mn=100.0, right_force_mn=100.0, effective_force_mn=200.0,
        peak_taxel_mn=60.0, active_taxels=8, cop_left_mm=(29.0, 0.0), cop_right_mm=(29.0, 0.0),
        connected_left=True, connected_right=True, valid=True,
    )
    for locked_frames in (1, 2, 3, 5):
        fc_rec = _make_hold_ctrl()
        _prime_stable_50(fc_rec)
        for _ in range(locked_frames):
            g_lk, _, st_lk2 = fc_rec.step(0.01, 500.0, f_combo_lock, m7_temp_c=35.0, m7_torque_nm=0.40, g_sent=500.0)
            assert g_lk >= 500.0 and fc_rec._slip_events == 0 and fc_rec._slip_boost_mn == 0.0
            assert "已锁停防过压" in st_lk2.message
        g_rec = 500.0
        for _ in range(30):
            g_rec, _, _ = fc_rec.step(0.01, 500.0, f_recover, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
        assert g_rec < 500.0, f"locked={locked_frames} 解除锁停后导纳未恢复: g_rec={g_rec}"
        assert fc_rec._slip_events == 0 and fc_rec._slip_boost_mn == 0.0, (
            f"locked={locked_frames} 短锁恢复误触发滑移补力: events={fc_rec._slip_events}, boost={fc_rec._slip_boost_mn}"
        )
        # 恢复后若出现真实新滑移（历史力再次骤降 200 -> 100 mN），必须仍能正常检测并补力
        if locked_frames in (1, 2):
            f_new_drop = TactileFeatures(
                left_force_mn=50.0, right_force_mn=50.0, effective_force_mn=100.0,
                peak_taxel_mn=35.0, active_taxels=6, cop_left_mm=(29.0, 0.0), cop_right_mm=(29.0, 0.0),
                connected_left=True, connected_right=True, valid=True,
            )
            for _ in range(3):
                fc_rec.step(0.01, 500.0, f_new_drop, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
            assert fc_rec._slip_events >= 1 and fc_rec._slip_boost_mn > 0.0, (
                f"locked={locked_frames} 恢复后真实新力降滑移未被检测"
            )
    # 恢复后若出现真实新 CoP 漂移，也必须正常检测
    fc_rec_cop = _make_hold_ctrl()
    _prime_stable_50(fc_rec_cop)
    fc_rec_cop.step(0.01, 500.0, f_combo_lock, m7_temp_c=35.0, m7_torque_nm=0.40, g_sent=500.0)
    for _ in range(10):
        fc_rec_cop.step(0.01, 500.0, f_recover, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
    assert fc_rec_cop._slip_events == 0 and fc_rec_cop._slip_boost_mn == 0.0
    f_new_cop = TactileFeatures(
        left_force_mn=100.0, right_force_mn=100.0, effective_force_mn=200.0,
        peak_taxel_mn=60.0, active_taxels=8, cop_left_mm=(33.5, 0.0), cop_right_mm=(33.5, 0.0),
        connected_left=True, connected_right=True, valid=True,
    )
    for _ in range(2):
        fc_rec_cop.step(0.01, 500.0, f_new_cop, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
    assert fc_rec_cop._slip_events >= 1 and fc_rec_cop._slip_boost_mn > 0.0, "短锁恢复后真实 CoP 漂移未被检测"

    # (3) 单独保护验证（峰值饱和单独 / 滞后堵转单独 / 力矩堵转单独）在伴随力降与 CoP 漂移下多帧均禁止收紧与补力
    single_cases = [
        ("peak_only", 120.0, 500.0, 500.0, 0.0),
        ("lag_only", 60.0, 515.0, 500.0, 0.0),
        ("torque_only", 60.0, 500.0, 500.0, -0.40),
    ]
    for cname, pk_v, g_act_v, g_snt_v, tau_v in single_cases:
        fc_one = _make_hold_ctrl()
        _prime_stable_50(fc_one)
        f_one = TactileFeatures(
            left_force_mn=120.0, right_force_mn=80.0, effective_force_mn=200.0,
            peak_taxel_mn=pk_v, active_taxels=4, cop_left_mm=(29.0, 0.0), cop_right_mm=(29.0, 0.0),
            connected_left=True, connected_right=True, valid=True,
        )
        for _ in range(5):
            g_one, _, st_one = fc_one.step(0.01, g_act_v, f_one, m7_temp_c=35.0, m7_torque_nm=tau_v, g_sent=g_snt_v)
            assert g_one >= 500.0, f"{cname} 保护失效发生收紧: g={g_one}"
            assert fc_one._slip_events == 0 and fc_one._slip_boost_mn == 0.0, f"{cname} 期间误攒补力"
            assert "已锁停防过压" in st_one.message

    # (4) 目标差绝不当作历史力降：恒定 f=200 (< target=500) 跑 50 帧，无论锁停与否均不得产生滑移补力
    for hold_init in (0.0, 0.1, 0.5):
        fc_const = _make_hold_ctrl()
        fc_const._hold_t = hold_init
        f_const_unlocked = TactileFeatures(
            left_force_mn=100.0, right_force_mn=100.0, effective_force_mn=200.0,
            peak_taxel_mn=60.0, active_taxels=6, cop_left_mm=(24.0, 0.0), cop_right_mm=(24.0, 0.0),
            connected_left=True, connected_right=True, valid=True,
        )
        for _ in range(50):
            fc_const.step(0.01, 500.0, f_const_unlocked, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
        assert fc_const._slip_events == 0 and fc_const._slip_boost_mn == 0.0, f"恒定目标差误判滑移 (hold={hold_init})"

    # (5) 非锁停态下的正常滑移：真实历史力骤降 & CoP 漂移均可正常触发有界补力并收紧
    fc_drop = _make_hold_ctrl()
    _prime_stable_50(fc_drop)
    f_drop = TactileFeatures(
        left_force_mn=125.0, right_force_mn=125.0, effective_force_mn=250.0,
        peak_taxel_mn=40.0, active_taxels=8, cop_left_mm=(24.0, 0.0), cop_right_mm=(24.0, 0.0),
        connected_left=True, connected_right=True, valid=True,
    )
    for _ in range(3):
        g_drop, _, _ = fc_drop.step(0.01, 500.0, f_drop, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
    assert fc_drop._slip_events >= 1 and fc_drop._slip_boost_mn > 0.0 and g_drop < 500.0

    fc_cop = _make_hold_ctrl()
    _prime_stable_50(fc_cop)
    f_cop = TactileFeatures(
        left_force_mn=250.0, right_force_mn=250.0, effective_force_mn=500.0,
        peak_taxel_mn=60.0, active_taxels=10, cop_left_mm=(28.5, 0.0), cop_right_mm=(28.5, 0.0),
        connected_left=True, connected_right=True, valid=True,
    )
    for _ in range(2):
        g_cop, _, _ = fc_cop.step(0.01, 500.0, f_cop, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
    assert fc_cop._slip_events >= 1 and fc_cop._slip_boost_mn > 0.0 and g_cop < 500.0

    # (6) 相同/倒退正时间戳防重推回归（复现 check.py LIMIT 反例 + 保留过温/超载/无效/释放 + 探测不推进 + 新任务复位）
    fc_ts = _make_hold_ctrl()
    for i in range(50):
        f_ts_ok = TactileFeatures(
            left_force_mn=250.0, right_force_mn=250.0, effective_force_mn=500.0,
            peak_taxel_mn=60.0, active_taxels=10, cop_left_mm=(24.0, 0.0), cop_right_mm=(24.0, 0.0),
            connected_left=True, connected_right=True, valid=True, timestamp=i * 0.01,
        )
        fc_ts.step(0.01, 500.0, f_ts_ok, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
    f_ts_low = TactileFeatures(
        left_force_mn=120.0, right_force_mn=80.0, effective_force_mn=200.0,
        peak_taxel_mn=60.0, active_taxels=8, cop_left_mm=(24.0, 0.0), cop_right_mm=(24.0, 0.0),
        connected_left=True, connected_right=True, valid=True, timestamp=0.50,
    )
    g_first, _, _ = fc_ts.step(0.01, 500.0, f_ts_low, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
    ema_first, ev_first, boost_first, hold_t_first = fc_ts._f_ema, fc_ts._slip_events, fc_ts._slip_boost_mn, fc_ts._hold_t
    # 同一正时间戳 0.50 重复 29 次 + 倒退正时间戳 0.45 重复 5 次 -> 严禁再改目标、滤波、计数或时长
    for _ in range(29):
        g_rep, _, _ = fc_ts.step(0.01, 500.0, f_ts_low, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
        assert g_rep == g_first
    f_ts_back = TactileFeatures(
        left_force_mn=120.0, right_force_mn=80.0, effective_force_mn=200.0,
        peak_taxel_mn=60.0, active_taxels=8, cop_left_mm=(30.0, 0.0), cop_right_mm=(30.0, 0.0),
        connected_left=True, connected_right=True, valid=True, timestamp=0.45,
    )
    for _ in range(5):
        g_back, _, _ = fc_ts.step(0.01, 500.0, f_ts_back, m7_temp_c=35.0, m7_torque_nm=0.0, g_sent=500.0)
        assert g_back == g_first
    assert fc_ts._f_ema == ema_first and fc_ts._slip_events == ev_first and fc_ts._slip_boost_mn == boost_first and fc_ts._hold_t == hold_t_first

    # 同一正时间戳先低力后首次超载：按原超载保护响应一次且不更新滤波，再重复同一超载时间戳不得再次累计泄压
    g_ov, _, _ = fc_ts.step(0.01, 500.0, TactileFeatures(effective_force_mn=6000.0, valid=True, timestamp=0.50), m7_temp_c=35.0)
    assert g_ov > g_first and fc_ts._f_ema == ema_first
    g_ov_rep, _, _ = fc_ts.step(0.01, 500.0, TactileFeatures(effective_force_mn=6000.0, valid=True, timestamp=0.50), m7_temp_c=35.0)
    assert g_ov_rep == g_ov and fc_ts._f_ema == ema_first

    # 重复正时间戳下仍保留过温、无效反馈与释放处理；同一超载样本重复 35 次/倒退不得反复累计泄压，新鲜超载帧仍须响应
    fc_ov = _make_hold_ctrl()
    f_ov_51 = TactileFeatures(effective_force_mn=6000.0, valid=True, timestamp=0.51)
    ov_seq = [fc_ov.step(0.01, 500.0, f_ov_51, m7_temp_c=35.0)[0] for _ in range(35)]
    assert ov_seq[0] > 500.0 and len(set(ov_seq)) == 1, f"同一超载时间戳反复累计泄压: {ov_seq[:3]}..{ov_seq[-1]}"
    # 倒退正时间戳的超载帧同样不得再次泄压
    g_ov_back, _, _ = fc_ov.step(0.01, 500.0, TactileFeatures(effective_force_mn=6000.0, valid=True, timestamp=0.49), m7_temp_c=35.0)
    assert g_ov_back == ov_seq[0]
    # 新鲜递增时间戳的超载帧仍须继续响应泄压
    g_ov_fresh, _, _ = fc_ov.step(0.01, 500.0, TactileFeatures(effective_force_mn=6000.0, valid=True, timestamp=0.52), m7_temp_c=35.0)
    assert g_ov_fresh > ov_seq[0]
    # 新任务 start_grasp 复位时间戳历史后，较小正时间戳超载帧仍须触发超载保护
    fc_ov.start_grasp(500.0)
    g_ov_new, _, st_ov_new = fc_ov.step(0.01, 500.0, TactileFeatures(effective_force_mn=6000.0, valid=True, timestamp=0.05), m7_temp_c=35.0)
    assert st_ov_new.state == "SAFETY_STOP" and g_ov_new > 500.0

    fc_ts_hot = _make_hold_ctrl()
    fc_ts_hot.step(0.01, 500.0, f_ts_low, m7_temp_c=35.0)
    g_ht, _, st_ht = fc_ts_hot.step(0.01, 500.0, f_ts_low, m7_temp_c=68.5)
    assert st_ht.state == "SAFETY_STOP" and g_ht > 500.0
    fc_ts_inv = _make_hold_ctrl()
    fc_ts_inv.step(0.01, 500.0, f_ts_low, m7_temp_c=35.0)
    _, _, st_iv = fc_ts_inv.step(0.01, 500.0, TactileFeatures(effective_force_mn=200.0, valid=False, timestamp=0.50), m7_temp_c=35.0)
    assert st_iv.state == "SAFETY_STOP"
    fc_ts.start_release(500.0, g_open=560.0)
    for _ in range(30):
        fc_ts.step(0.01, fc_ts.g_cmd, f_ts_low, m7_temp_c=35.0)
    assert fc_ts.state == "IDLE" and fc_ts.g_cmd == 560.0

    # APPROACHING / PROBING 重复或倒退正时间戳不推进，且 start_grasp 复位时间戳历史
    fc_ap = AdaptiveTactileGripperController(TactileGraspProfile())
    fc_ap.start_grasp(800.0)
    f_air_1 = TactileFeatures(effective_force_mn=0.0, valid=True, timestamp=1.00)
    g_ap1, _, _ = fc_ap.step(0.02, 800.0, f_air_1, m7_temp_c=35.0)
    for ts_stale in (1.00, 1.00, 0.80):
        g_ap_s, _, _ = fc_ap.step(0.02, g_ap1, TactileFeatures(effective_force_mn=0.0, valid=True, timestamp=ts_stale), m7_temp_c=35.0)
        assert g_ap_s == g_ap1 and fc_ap.state == "APPROACHING"
    # 触发进入 PROBING 后重复/倒退时间戳不得推进探测序列或 g_cmd
    fc_ap.step(0.02, g_ap1, TactileFeatures(left_force_mn=35.0, right_force_mn=35.0, effective_force_mn=70.0, valid=True, timestamp=1.02), m7_temp_c=35.0)
    assert fc_ap.state == "PROBING"
    g_pr1, _, _ = fc_ap.step(0.02, g_ap1, TactileFeatures(left_force_mn=45.0, right_force_mn=45.0, effective_force_mn=90.0, valid=True, timestamp=1.04), m7_temp_c=35.0)
    pr_len, pr_ema = len(fc_ap._probe_dg), fc_ap._f_ema
    for ts_stale in (1.04, 1.04, 1.01):
        g_pr_s, _, _ = fc_ap.step(0.02, g_pr1, TactileFeatures(left_force_mn=45.0, right_force_mn=45.0, effective_force_mn=90.0, valid=True, timestamp=ts_stale), m7_temp_c=35.0)
        assert g_pr_s == g_pr1 and len(fc_ap._probe_dg) == pr_len and fc_ap._f_ema == pr_ema
    # 新任务 start_grasp 复位历史后，较小正时间戳 0.02 可正常推进
    fc_ap.start_grasp(800.0)
    g_new, _, _ = fc_ap.step(0.02, 800.0, TactileFeatures(effective_force_mn=0.0, valid=True, timestamp=0.02), m7_temp_c=35.0)
    assert g_new < 800.0
    print("  ✓ PASS 067 防过压最高优先级回归全覆盖: 组合反例/单独保护(峰/滞后/力矩)/恒定目标差/短锁恢复/正常滑移/重复时间戳防重推")

    # 13.5 安全护栏（过温 68°C 泄压 + 空抓保护 + 无压触拒绝盲压）
    fc_safe = AdaptiveTactileGripperController(TactileGraspProfile())
    fc_safe.start_grasp(700.0)
    _, _, st_nodata = fc_safe.step(0.02, 700.0, TactileFeatures(valid=False), m7_temp_c=35.0)
    assert st_nodata.state == "SAFETY_STOP"

    fc_safe.start_grasp(700.0)
    g_hot, _, st_hot = fc_safe.step(0.02, 700.0, TactileFeatures(effective_force_mn=500.0, valid=True), m7_temp_c=68.5)
    assert st_hot.state == "SAFETY_STOP" and g_hot > 700.0

    # 13.6 YAML 持久化 + AliciaControlPack 封装 + 真机搬运同帧 50Hz 保力闭环
    with tempfile.TemporaryDirectory() as td:
        tmp_prof = Path(td) / "tactile_grasp_profile.yaml"
        mgr = TactileGraspProfileManager(tmp_prof)
        mgr.profile.k_soft_ref = 7.34
        mgr.profile.k_rigid_ref = 128.0
        mgr.profile.calibrated = True
        mgr.save()
        reloaded = TactileGraspProfileManager(tmp_prof).load()
        assert reloaded.calibrated and abs(reloaded.k_rigid_ref - 128.0) < 0.01

    pack = AliciaControlPack()
    assert pack.robot is not None and pack.tactile is not None

    # 验证真机 _execute_stream_path 搬运中实时查询 _force_ctrl 并在累计偏移 >= 12u 时通过 FW108 迟滞门控同帧补力
    safety = SafetyGuard.load()
    rctrl = RealRobotController(safety)
    frames_transit = []

    class _FakeMitTransit:
        def send_mit_command(self, params):
            frames_transit.append(params)
            # 模拟真实 M7 夹爪随指令平滑跟踪（避免假死锁触发机械滞后停压保护）
            rctrl._telemetry.gripper = 0.5 * rctrl._telemetry.gripper + 0.5 * float(params[6].pos_ref)

        def set_robot_state(self, **kwargs):
            return True

        def get_robot_state(self, *_a, **_k):
            from types import SimpleNamespace
            return SimpleNamespace(angles=np.deg2rad([0., -55., -55., 0., -45., 0.]),
                                   velocities=[0.] * 6, gripper=rctrl._telemetry.gripper, timestamp=rctrl._wall_clock(),
                                   torques=None, kps=None, kds=None, temperatures=None)

    rctrl._robot = _FakeMitTransit()
    rctrl._telemetry.control_mode = "MIT"
    rctrl._telemetry.enabled = True
    rctrl._telemetry.angles_deg = [0.0, -55.0, -55.0, 0.0, -45.0, 0.0]
    rctrl._telemetry.gripper = 560.0
    # 模拟搬运期间软弹物体测得接触力跌至 200 mN（远低于 800+ mN 目标），触发 50 Hz 搬运补力
    rctrl.attach_tactile_source(lambda: TactileFeatures(effective_force_mn=200.0, valid=True, connected_left=True, connected_right=True))
    rctrl._force_ctrl.start_grasp(560.0)
    rctrl._force_ctrl.strategy = st_soft.strategy
    rctrl._force_ctrl.state = "HOLDING"
    rctrl._force_ctrl.g_cmd = 555.0
    rctrl._m7_last_sent_g = 555.0
    rctrl._force_ctrl.kp7_cmd = 115.0
    ok_tr = rctrl._execute_stream_path([[12.0, -55.0, -55.0, 0.0, -45.0, 0.0]], gripper_end=None, speed=25.0)
    assert ok_tr and len(frames_transit) >= 20
    g_last = float(frames_transit[-1][6].pos_ref)
    kp7_last = float(frames_transit[-1][6].kp)
    assert g_last <= 543.0 and abs(kp7_last - 115.0) < 0.5, f"搬运中未执行 50Hz 迟滞门控补力: g_last={g_last}, kp7={kp7_last}"
    print(f"  ✓ PASS 搬运全程同帧 50Hz 压触保力: 100Hz MoveL 期间夹爪自动从 555→{g_last:.1f} 补力, Kp7={kp7_last:.0f} (零串口冲突!)")


if __name__ == "__main__":
    test_safety_per_joint_mit_and_workspace_fence()
    test_kinematics_verifier_sdk_vs_mujoco()
    test_workspace_roi_and_table_fit()
    test_hand_eye_solver_and_charuco_png()
    test_mit_autotuner_and_smoothness_benchmark()
    test_gripper_latched_target_prevents_droop()
    test_qt_v4_window_keyboard_and_full_replay()
    test_speed_band_gain_schedule_and_closed_loop_90()
    test_dynamics_sysid_recovery_and_passivity()
    test_bayesian_optimizer_convergence()
    test_opencv51_charuco_and_vision_lesson_plugins()
    test_scurve_soft_start_all_regimes_and_zero_kick()
    test_tactile_adaptive_gripper_multi_material_and_slip()
    print("\n==================================================")
    print("ALL V5.3 TACTILE FORCE / S-CURVE / SYSID TESTS PASS!")
    print("==================================================")
