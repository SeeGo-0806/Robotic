"""
test_modular_grasp_stack.py — 模块化视觉识别 + 6-DoF 抓取预测 + robot_core V6 控制台自动化回归测试

零硬件依赖，使用 `mock_robot_dev.yaml` + 真实 `workbench_sim2real.yaml` + 真实 `grasp_v1_yolo11s.onnx` 验证全链路：
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\test_modular_grasp_stack.py
"""

from __future__ import annotations

import json
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

DEPLOY_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEPLOY_DIR.parents[2]
for _p in (str(REPO_ROOT), str(REPO_ROOT / "apps"), str(DEPLOY_DIR), str(Path(__file__).resolve().parent)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from shared.env_guard import prepare_runtime_logs_dir, require_env

require_env("msdk", task_name="模块化抓取部署栈 V6 回归测试")
prepare_runtime_logs_dir()

from grasp_pose_estimator import build_topdown_tool0_pose, load_calibration_context, tool0_to_link6
from interactive_hover_console import (
    VisionGraspHub,
    build_robot_profile_dict,
    extract_tactile_display_data,
    parse_move_command,
    parse_target_and_rank,
    rank_grasps_near_to_far,
    render_hd_v6_canvas,
)
from perception import BasePerceptionModel, DetectionResult, PerceptionManager, PerceptionRegistry
from predictors import (
    BaseGraspPredictor,
    GraspObservation,
    GraspPose6D,
    GraspPredictorRegistry,
    make_grasp_pose_from_axes,
)
from robot_core import RobotPlatform


class _DummyFruitPerception(BasePerceptionModel):
    def __init__(self) -> None:
        super().__init__(name="dummy_fruits", class_aliases={"苹果": "apple", "杯子": "cup"})
        self.class_names = ["apple", "cup"]

    def predict(self, rgb, depth_m=None, intrinsics=None):
        return [
            DetectionResult(class_id=0, class_name="apple", confidence=0.92, bbox_xyxy=[200, 150, 280, 230], mask=None)
        ]


def test_perception_manager_and_onnx() -> None:
    mgr = PerceptionManager()
    names = mgr.profile_names()
    assert "grasp_v1_yolo11s" in names, f"缺少默认模型档案: {names}"

    model = mgr.build("grasp_v1_yolo11s")
    assert model.class_names == ["block", "pen", "cap", "stone"], f"类别不匹配: {model.class_names}"
    assert model.resolve_class_name("方块") == "block"
    assert model.resolve_class_name("石头") == "stone"
    assert model.supports_class("pen") and not model.supports_class("banana")

    # 真实 ONNX 推理烟雾测试
    blank = np.zeros((720, 1280, 3), dtype=np.uint8)
    dets = model.predict(blank)
    assert isinstance(dets, list)

    # 外部类动态导入测试
    ext = mgr.build("perception.template_perception:ExampleCustomPerception")
    assert ext.class_names == ["target_obj"]

    # 自动发现 models/*.onnx 目录测试（临时目录隔离）
    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        (td_p / "demo_parts.onnx").write_bytes(b"fake")
        (td_p / "demo_parts_meta.json").write_text(
            json.dumps({"names": {"0": "gear", "1": "bolt"}}, ensure_ascii=False), encoding="utf-8"
        )
        mgr_tmp = PerceptionManager(profiles_yaml=td_p / "none.yaml", models_dir=td_p)
        assert "demo_parts" in mgr_tmp.profile_names()
        prof = mgr_tmp.get_profile("demo_parts")
        assert prof is not None and prof.source == "auto_scan" and "gear" in prof.description
    print("  [PASS] 1. PerceptionManager 自动发现 + 默认 YOLO11-Seg ONNX + 外部类导入")


def test_6dof_pose_math_and_predictors() -> None:
    # 1. 俯抓 SE(3) 与旧 build_topdown_tool0_pose 严格等价 (<1e-12)
    yaw = float(np.deg2rad(35.0))
    T_gc = make_grasp_pose_from_axes([0.30, 0.04, 0.05], [0.0, 0.0, -1.0], [np.cos(yaw), np.sin(yaw), 0.0])
    assert abs(np.linalg.det(T_gc[:3, :3]) - 1.0) < 1e-12
    assert np.allclose(T_gc[:3, :3].T @ T_gc[:3, :3], np.eye(3), atol=1e-12)

    p6 = GraspPose6D(T_base_grasp=T_gc, width_mm=24.0, score=0.95, class_name="block", pre_grasp_dist_m=0.07)
    T_t0_new = p6.to_tool0_pose(0.150, 0.122)
    T_t0_old = build_topdown_tool0_pose(0.30, 0.04, 0.05, yaw, 0.150, 0.122)
    assert np.allclose(T_t0_new, T_t0_old, atol=1e-12), "to_tool0_pose 与经典俯抓不一致！"

    T_pre = p6.to_pre_grasp_tool0_pose(dist_m=0.07)
    assert abs(T_pre[2, 3] - (T_t0_old[2, 3] + 0.07)) < 1e-12

    # 2. 任意 30° 倾斜 6-DoF 姿态正交性与退避方向验证
    tilt = np.deg2rad(30.0)
    app = np.array([np.sin(tilt), 0.0, -np.cos(tilt)])
    T_tilt = make_grasp_pose_from_axes([0.30, 0.0, 0.08], app, [0.2, 1.0, 0.1])
    assert abs(np.linalg.det(T_tilt[:3, :3]) - 1.0) < 1e-12
    assert np.allclose(T_tilt[:3, :3].T @ T_tilt[:3, :3], np.eye(3), atol=1e-12)
    p_tilt = GraspPose6D(T_base_grasp=T_tilt, width_mm=30.0, pre_grasp_dist_m=0.06)
    T_pre_tilt = p_tilt.to_pre_grasp_tool0_pose()
    T_grp_tilt = p_tilt.to_tool0_pose()
    delta = T_grp_tilt[:3, 3] - T_pre_tilt[:3, 3]
    assert np.allclose(delta, app * 0.06, atol=1e-10), "倾斜 6-DoF 预抓取退避方向错误！"

    # 3. MaskDepthTopDownPredictor 真实外参合成物体精度验证（含 mask=None 框回退）
    from robocore.kinematics import forward_kinematics
    from robocore.modeling import RobotModel
    from robocore.utils.backend import to_numpy
    from synriard import get_model_path

    calib_ctx = load_calibration_context()
    deploy_cfg = yaml.safe_load((DEPLOY_DIR / "configs" / "grasp_deploy_config.yaml").read_text(encoding="utf-8"))
    urdf = get_model_path("Alicia_M", version="v1_2", variant="follower", model_format="urdf")
    rm = RobotModel(str(urdf), base_link="base_link", end_link="tool0")
    T_l6 = tool0_to_link6(to_numpy(forward_kinematics(rm, np.deg2rad([0, -75, -65, 0, -40, 0]), return_end=True)))
    T_cam_base = np.linalg.inv(T_l6 @ calib_ctx["T_link6_cam_cv"])

    w, h = 640, 480
    intr = {"width": w, "height": h, "fx": 390.0, "fy": 390.0, "cx": 320.0, "cy": 240.0}
    mask = np.zeros((h, w), dtype=np.uint8)
    depth_m = np.full((h, w), 0.38, dtype=np.float32)
    gt_x, gt_y, gt_z_top, gt_yaw = 0.32, 0.02, calib_ctx["z_table_m"] + 0.030, 35.0
    c, s = np.cos(np.deg2rad(gt_yaw)), np.sin(np.deg2rad(gt_yaw))
    R_obj = np.array([[c, -s], [s, c]])
    ug, vg = np.meshgrid(np.linspace(-0.011, 0.011, 45), np.linspace(-0.029, 0.029, 95))
    world_xy = (R_obj @ np.column_stack([ug.ravel(), vg.ravel()]).T).T + np.array([gt_x, gt_y])
    pts_base = np.column_stack([world_xy, np.full(len(world_xy), gt_z_top)])
    pts_cam = (T_cam_base[:3, :3] @ pts_base.T).T + T_cam_base[:3, 3]
    us = np.round(pts_cam[:, 0] * intr["fx"] / pts_cam[:, 2] + intr["cx"]).astype(int)
    vs = np.round(pts_cam[:, 1] * intr["fy"] / pts_cam[:, 2] + intr["cy"]).astype(int)
    iv = (us >= 0) & (us < w) & (vs >= 0) & (vs < h) & (pts_cam[:, 2] > 0.06)
    for ui, vi, zi in zip(us[iv], vs[iv], pts_cam[iv, 2]):
        mask[vi, ui] = 1
        depth_m[vi, ui] = float(zi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    ys_m, xs_m = np.nonzero(mask)
    bbox = [int(xs_m.min()), int(ys_m.min()), int(xs_m.max()), int(ys_m.max())]

    pred = GraspPredictorRegistry.create("mask_depth_topdown")
    obs_mask = GraspObservation(
        rgb=np.zeros((h, w, 3), dtype=np.uint8),
        depth_m=depth_m,
        intrinsics=intr,
        T_base_link6=T_l6,
        calib_ctx=calib_ctx,
        geom_cfg=deploy_cfg["grasp_geometry"],
        detections=[DetectionResult(0, "block", 0.96, bbox, mask=mask)],
    )
    poses = pred.predict(obs_mask)
    assert len(poses) == 1 and poses[0].is_feasible
    assert np.hypot(poses[0].x_m - gt_x, poses[0].y_m - gt_y) * 1000.0 < 3.0
    assert abs(np.rad2deg(poses[0].yaw_rad) - gt_yaw) < 3.0

    # 测试 mask=None 的框检测回退能力
    obs_bbox = GraspObservation(
        rgb=np.zeros((h, w, 3), dtype=np.uint8),
        depth_m=depth_m,
        intrinsics=intr,
        T_base_link6=T_l6,
        calib_ctx=calib_ctx,
        geom_cfg=deploy_cfg["grasp_geometry"],
        detections=[DetectionResult(0, "block", 0.96, bbox, mask=None)],
    )
    poses_bbox = pred.predict(obs_bbox)
    assert len(poses_bbox) == 1 and poses_bbox[0].n_points > 10

    # 测试外部 6-DoF 模板预测器动态加载
    ext_pred = GraspPredictorRegistry.create("predictors.template_predictor:ExampleTilted6DofPredictor")
    ext_poses = ext_pred.predict(obs_bbox)
    assert len(ext_poses) == 1 and abs(np.linalg.det(ext_poses[0].T_base_grasp[:3, :3]) - 1.0) < 1e-12
    print("  [PASS] 2. GraspPose6D 6-DoF 数学契约 + 默认俯抓精度 + bbox 回退 + 外部预测器加载")


def test_commands_and_dynamic_classes() -> None:
    cur = np.array([0.25, -0.05, 0.14])
    wb = {"x_min": 0.14, "x_max": 0.44, "y_min": -0.20, "y_max": 0.20}

    ok, tag, xyz, _ = parse_move_command(["space"], cur, 0.12, wb)
    assert ok and tag == "SPACE" and np.allclose(xyz, [0.29, 0.0, 0.12], atol=1e-6)

    ok, tag, xyz, _ = parse_move_command(["space", "16"], cur, 0.12, wb)
    assert ok and tag == "SPACE" and np.allclose(xyz, [0.29, 0.0, 0.16], atol=1e-6)

    ok, tag, xyz, _ = parse_move_command(["park"], cur, 0.12, wb)
    assert ok and tag == "PARK" and xyz is None

    ok, tag, xyz, _ = parse_move_command(["o", "-", "-", "-2"], cur, 0.12, wb)
    assert ok and tag == "O" and np.allclose(xyz, [0.25, -0.05, 0.12], atol=1e-6)

    ok, tag, xyz, _ = parse_move_command(["o", "z", "3"], cur, 0.12, wb)
    assert ok and tag == "O" and np.allclose(xyz, [0.25, -0.05, 0.17], atol=1e-6)

    ok, tag, xyz, _ = parse_move_command(["a", "30", "5"], cur, 0.12, wb)
    assert ok and tag == "A" and np.allclose(xyz, [0.30, 0.05, 0.12], atol=1e-6)

    ok, tag, xyz, _ = parse_move_command(["a", "-", "-", "9"], cur, 0.12, wb)
    assert ok and tag == "A" and np.allclose(xyz, [0.25, -0.05, 0.09], atol=1e-6)

    # 动态模型类别解析测试
    fruit_m = _DummyFruitPerception()
    assert parse_target_and_rank(["苹果", "2"], fruit_m) == ("apple", 2)
    assert parse_target_and_rank(["杯子#3"], fruit_m) == ("cup", 3)
    print("  [PASS] 3. move space/park/o/a 指令解析 + 动态模型类别别名映射")


def test_robot_core_mock_end_to_end() -> None:
    cfg = build_robot_profile_dict("mock_robot_dev.yaml", {"width": 1280, "height": 720, "fps": 30})
    with RobotPlatform.from_profile(cfg) as bot:
        ok, rep = bot.connect(connect_cameras=True, connect_tactile=True)
        assert ok, f"Mock RobotPlatform 连接失败: {rep}"

        # 测试慢速夹爪下限放宽至 5
        assert bot.set_gripper_speed(5.0) == 5.0
        assert bot.set_gripper_speed(40.0) == 40.0
        assert bot.set_gripper_position(180.0, wait=True)
        assert abs(bot.gripper.get_state().position - 180.0) < 1e-3

        # 测试底层 adaptive_grasp & release
        bot.tactile.set_synthetic_contact(650.0, active_taxels=12)
        gst = bot.adaptive_grasp(timeout_s=2.0)
        assert gst.force_ctrl_state in ("HOLDING", "PROBING", "APPROACHING", "EMPTY", "IDLE")
        bot.release(g_open=950.0, wait=True)

        # 测试 VisionGraspHub 热切换感知模型与预测器 + HD 720p 渲染
        calib_ctx = load_calibration_context()
        deploy_cfg = yaml.safe_load((DEPLOY_DIR / "configs" / "grasp_deploy_config.yaml").read_text(encoding="utf-8"))
        perc1 = _DummyFruitPerception()
        pred1 = GraspPredictorRegistry.create("mask_depth_topdown")
        cam_name = next(iter(bot.cameras.keys()))
        hub = VisionGraspHub(
            cam_getter=lambda: bot.cameras[cam_name].get_frame(),
            perception=perc1,
            predictor=pred1,
            calib_ctx=calib_ctx,
            geom_cfg=deploy_cfg["grasp_geometry"],
            get_link6_T_fn=lambda: np.eye(4, dtype=np.float64),
        )
        hub.start()
        try:
            time.sleep(0.25)
            # 运行中热切换预测器
            pred2 = GraspPredictorRegistry.create("predictors.template_predictor:ExampleTilted6DofPredictor")
            hub.swap_predictor(pred2)
            assert hub.predictor.name == "example_tilted_6dof"
            ranked = hub.wait_fresh_ranked(timeout_s=1.0)
            assert len(ranked) >= 1

            tac_data = extract_tactile_display_data(bot.tactile.get_frame(), bot.gripper.get_state())
            ui_state = {
                "banner": "MOCK V6 TEST",
                "perception_name": hub.perception.name,
                "predictor_name": hub.predictor.name,
                "cur_xyz_cm": (29.0, 0.0, 12.0),
                "arm_speed": 20.0,
                "speed_band": "mock",
                "gripper_speed": 40.0,
                "hover_cm": 5.0,
                "max_width_mm": 68.0,
                "refine": True,
                "work_bounds": calib_ctx["work_bounds"],
                "place_xyz": [0.22, 0.18, 0.06],
            }
            canvas = hub.get_render_frame(ui_state, tac_data)
            assert canvas is not None and canvas.shape[0] == 720 and canvas.shape[2] == 3
        finally:
            hub.stop()
    print("  [PASS] 4. robot_core Mock 全链路 + 慢速 sg=5~300 + 热切换插件 + HD 720p V6 渲染")


if __name__ == "__main__":
    print("\n================ 模块化抓取部署栈 V6 自动化回归测试 ================")
    test_perception_manager_and_onnx()
    test_6dof_pose_math_and_predictors()
    test_commands_and_dynamic_classes()
    test_robot_core_mock_end_to_end()
    print("✓ 全部 4 组自动化回归测试 100% 通过！\n")
