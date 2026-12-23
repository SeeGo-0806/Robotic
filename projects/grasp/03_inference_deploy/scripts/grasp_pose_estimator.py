"""
grasp_pose_estimator.py — Stage 5 核心几何解算引擎：分割掩码 + D405 深度 + 手眼外参 -> 基座 3D 抓取位姿

输入：
    - YOLO11-Seg 检出的实例二值掩码 mask (H, W)
    - D405 对齐深度图 depth_m (H, W) float32 (米)
    - 相机内参 intr (fx, fy, cx, cy)
    - 机械臂当前 link6 位姿 T_base_link6 (4x4)
    - 已标定的腕部外参 T_link6_cam_cv (4x4，自动读取 workbench_sim2real.yaml)

输出（GraspCandidate）：
    - 物体中心 (x_m, y_m)、顶面高度 z_top_m、安全抓取高度 z_grasp_m
    - 物体窄边抓取宽度 width_mm、长边 length_mm
    - 夹爪 J6 水平旋转角 yaw_rad（垂直于物体长边，归一化至 [-pi/2, +pi/2]）
    - 可直接传给 `alicia_m_sdk` `robot.set_pose()` 的 4x4 目标矩阵 `T_base_tool0_grasp`（已自动换算 grasp_center <-> tool0 28 mm 偏置！）

运行自测：
    C:\\AGY\\Miniconda3\\envs\\msdk\\python.exe C:\\Robotic\\projects\\grasp\\03_inference_deploy\\scripts\\grasp_pose_estimator.py --self-test
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np
import yaml

CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")
DEPLOY_CFG_PATH = Path(r"C:\Robotic\projects\grasp\03_inference_deploy\configs\grasp_deploy_config.yaml")


@dataclass
class GraspCandidate:
    class_name: str
    confidence: float
    x_m: float
    y_m: float
    z_top_m: float
    z_grasp_m: float
    width_mm: float
    length_mm: float
    yaw_rad: float
    n_points: int
    T_base_tool0_grasp: np.ndarray
    is_feasible: bool
    reject_reason: str = ""


def load_calibration_context(calib_path: Path = CALIB_YAML_PATH) -> Dict[str, Any]:
    cfg = yaml.safe_load(calib_path.read_text(encoding="utf-8")) or {}
    wc = cfg.get("wrist_camera", {})
    T_link6_cam = np.asarray(wc["T_link6_cam_cv"], dtype=np.float64)
    if T_link6_cam.shape != (4, 4):
        raise ValueError("workbench_sim2real.yaml 中缺少合法 4x4 T_link6_cam_cv！")

    # 读取当前激活工作区或默认工作区范围与桌面高度
    active_ws = cfg.get("active_workspace", "")
    ws = (cfg.get("workspaces", {}) or {}).get(active_ws) or cfg.get("work_zone", {})
    wb = cfg.get("workbench", {})
    z_table = float(ws.get("z_table_m", wb.get("table_z_offset_m", 0.0)))
    bounds = {
        "x_min": float(ws.get("x_min", 0.12)),
        "x_max": float(ws.get("x_max", 0.48)),
        "y_min": float(ws.get("y_min", -0.24)),
        "y_max": float(ws.get("y_max", 0.24)),
    }
    ee = cfg.get("end_effector", {})
    gc_z = float((ee.get("grasp_center_in_link6_m") or [0.0, 0.0, 0.122])[2])
    return {
        "calibrated": wc.get("calibrated") is True,
        "camera_name": wc.get("camera_name"),
        "camera_model": wc.get("model"),
        "mount_link": wc.get("mount_link"),
        "rmse_mm": float(wc.get("calibration_rmse_mm", 0.0)),
        "T_link6_cam_cv": T_link6_cam,
        "z_table_m": z_table,
        "work_bounds": bounds,
        "grasp_center_z_m": gc_z,
    }


def tool0_to_link6(T_base_tool0: np.ndarray, link6_to_tool0_z_m: float = 0.150) -> np.ndarray:
    T_t0_l6 = np.eye(4, dtype=np.float64)
    T_t0_l6[2, 3] = -float(link6_to_tool0_z_m)
    return np.asarray(T_base_tool0, dtype=np.float64) @ T_t0_l6


def build_topdown_tool0_pose(
    x_m: float,
    y_m: float,
    z_grasp_center_m: float,
    yaw_rad: float,
    link6_to_tool0_z_m: float = 0.150,
    link6_to_grasp_center_z_m: float = 0.122,
) -> np.ndarray:
    """
    构造「垂直向下顶抓」的 `tool0` 4x4 位姿矩阵（供 `alicia_m_sdk` `robot.set_pose()` 使用）：
    - 约定垂直向下姿态时，link6 / tool0 的 +Z 轴指向基座 -Z（竖直朝下）；
    - `tool0` 比 `grasp_center` 多伸出 (0.150 - 0.122) = 0.028 m（沿末端 +Z 即基座 -Z 方向），
      因此要让两指中心精确落到 z_grasp_center_m，`tool0` 的 Z 坐标为 z_grasp_center_m - 0.028 m！
    """
    c, s = float(np.cos(yaw_rad)), float(np.sin(yaw_rad))
    # R_topdown: +Z_ee = [0, 0, -1], +X_ee = [cos(yaw), sin(yaw), 0], +Y_ee = [sin(yaw), -cos(yaw), 0] (det = +1)
    R = np.array(
        [
            [c, s, 0.0],
            [s, -c, 0.0],
            [0.0, 0.0, -1.0],
        ],
        dtype=np.float64,
    )
    dz_gc_to_tool0 = float(link6_to_tool0_z_m - link6_to_grasp_center_z_m)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [float(x_m), float(y_m), float(z_grasp_center_m - dz_gc_to_tool0)]
    return T


def estimate_grasp_from_mask(
    mask: np.ndarray,
    depth_m: np.ndarray,
    intr: Dict[str, Any],
    T_base_link6: np.ndarray,
    calib_ctx: Dict[str, Any],
    geom_cfg: Dict[str, Any],
    class_name: str = "object",
    confidence: float = 1.0,
) -> GraspCandidate:
    """核心 6 步几何解算：分割掩码 + 深度 + 手眼外参 -> 基座 3D 顶抓候选姿态。"""
    mask_u8 = (mask > 0).astype(np.uint8)
    erode_px = int(geom_cfg.get("mask_erode_px", 2))
    if erode_px > 0:
        kernel = np.ones((erode_px * 2 + 1, erode_px * 2 + 1), dtype=np.uint8)
        eroded = cv2.erode(mask_u8, kernel, iterations=1)
        if np.count_nonzero(eroded) >= 25:
            mask_u8 = eroded

    vs, us = np.nonzero(mask_u8)
    if us.size < 20:
        return GraspCandidate(class_name, confidence, 0, 0, 0, 0, 0, 0, 0, 0, np.eye(4), False, "掩码有效像素过少")

    zs = depth_m[vs, us].astype(np.float64)
    valid = np.isfinite(zs) & (zs >= 0.06) & (zs <= 1.2)
    if np.count_nonzero(valid) < 20:
        return GraspCandidate(class_name, confidence, 0, 0, 0, 0, 0, 0, 0, 0, np.eye(4), False, "掩码内有效深度点不足")

    us_v, vs_v, zs_v = us[valid].astype(np.float64), vs[valid].astype(np.float64), zs[valid]
    xs_c = (us_v - float(intr["cx"])) * zs_v / float(intr["fx"])
    ys_c = (vs_v - float(intr["cy"])) * zs_v / float(intr["fy"])
    pts_cam = np.column_stack([xs_c, ys_c, zs_v])

    # 坐标链：cam -> link6 -> base_link
    T_base_cam = np.asarray(T_base_link6, dtype=np.float64) @ calib_ctx["T_link6_cam_cv"]
    pts_base = (T_base_cam[:3, :3] @ pts_cam.T).T + T_base_cam[:3, 3]

    # 过滤残留桌面点，只保留桌面以上物体点云
    z_table = float(calib_ctx["z_table_m"])
    table_margin = float(geom_cfg.get("table_margin_m", 0.004))
    above = pts_base[:, 2] >= (z_table + table_margin)
    obj_pts = pts_base[above] if np.count_nonzero(above) >= 20 else pts_base

    # 在 base_link 水平 XY 平面用 minAreaRect 算无透视畸变的中心、宽窄边和抓取角
    # 剔除 XY 极端离群飞点（2%~98% 分位裁剪）
    q_lo = np.percentile(obj_pts[:, :2], 2, axis=0)
    q_hi = np.percentile(obj_pts[:, :2], 98, axis=0)
    inlier = (
        (obj_pts[:, 0] >= q_lo[0])
        & (obj_pts[:, 0] <= q_hi[0])
        & (obj_pts[:, 1] >= q_lo[1])
        & (obj_pts[:, 1] <= q_hi[1])
    )
    clean_pts = obj_pts[inlier] if np.count_nonzero(inlier) >= 15 else obj_pts

    # 转为毫米做 cv2.minAreaRect 提高浮点稳定性
    xy_mm = (clean_pts[:, :2] * 1000.0).astype(np.float32)
    (cx_mm, cy_mm), (w_mm, h_mm), angle_deg = cv2.minAreaRect(xy_mm)

    # OpenCV minAreaRect 的 angle_deg 为矩形宽边 w 相对 +X 的夹角；
    # 夹爪应沿【短边】方向夹紧（垂直于长边）！
    if w_mm <= h_mm:
        width_mm, length_mm = float(w_mm), float(h_mm)
        grasp_yaw_deg = float(angle_deg)
    else:
        width_mm, length_mm = float(h_mm), float(w_mm)
        grasp_yaw_deg = float(angle_deg + 90.0)

    # 平行两指对称：将角度归一化至 [-90°, +90°]，避免 J6 绕大圈撞限位
    while grasp_yaw_deg > 90.0:
        grasp_yaw_deg -= 180.0
    while grasp_yaw_deg < -90.0:
        grasp_yaw_deg += 180.0
    yaw_rad = float(np.deg2rad(grasp_yaw_deg))

    x_m, y_m = float(cx_mm / 1000.0), float(cy_mm / 1000.0)
    z_top_m = float(np.percentile(clean_pts[:, 2], 90))
    grasp_depth = float(geom_cfg.get("grasp_depth_from_top_m", 0.014))
    min_gc_z = max(float(geom_cfg.get("min_grasp_center_z_m", 0.015)), z_table + 0.015)
    z_grasp_m = max(min_gc_z, z_top_m - grasp_depth)

    T_tool0_grasp = build_topdown_tool0_pose(
        x_m,
        y_m,
        z_grasp_m,
        yaw_rad,
        link6_to_tool0_z_m=float(geom_cfg.get("link6_to_tool0_z_m", 0.150)),
        link6_to_grasp_center_z_m=float(geom_cfg.get("link6_to_grasp_center_z_m", calib_ctx["grasp_center_z_m"])),
    )

    # 安全可行性检查
    wb = calib_ctx["work_bounds"]
    max_w = float(geom_cfg.get("max_grasp_width_mm", 46.0))
    min_w = float(geom_cfg.get("min_grasp_width_mm", 5.0))
    reasons = []
    if not (wb["x_min"] <= x_m <= wb["x_max"] and wb["y_min"] <= y_m <= wb["y_max"]):
        reasons.append(f"超出工作区 ({x_m:.3f},{y_m:.3f})")
    if width_mm > max_w:
        reasons.append(f"物体宽度 {width_mm:.1f}mm > 最大夹持 {max_w:.1f}mm")
    if width_mm < min_w:
        reasons.append(f"物体宽度 {width_mm:.1f}mm 过窄")

    return GraspCandidate(
        class_name=class_name,
        confidence=float(confidence),
        x_m=x_m,
        y_m=y_m,
        z_top_m=z_top_m,
        z_grasp_m=z_grasp_m,
        width_mm=width_mm,
        length_mm=length_mm,
        yaw_rad=yaw_rad,
        n_points=int(len(clean_pts)),
        T_base_tool0_grasp=T_tool0_grasp,
        is_feasible=(len(reasons) == 0),
        reject_reason="; ".join(reasons),
    )


def run_self_test() -> None:
    """用你真实标定好的 workbench_sim2real.yaml 外参 + 合成倾斜木块验证 3D 抓取解算精度。"""
    from robocore.kinematics import forward_kinematics
    from robocore.modeling import RobotModel
    from robocore.utils.backend import to_numpy
    from synriard import get_model_path

    calib_ctx = load_calibration_context()
    deploy_cfg = yaml.safe_load(DEPLOY_CFG_PATH.read_text(encoding="utf-8")) or {}
    geom_cfg = deploy_cfg.get("grasp_geometry", {})

    # 用官方 Alicia-M v1.2 URDF 计算扫描位 link6 位姿
    urdf = get_model_path("Alicia_M", version="v1_2", variant="follower", model_format="urdf")
    rm = RobotModel(str(urdf), base_link="base_link", end_link="tool0")
    scan_q_rad = np.deg2rad(deploy_cfg["robot"]["scan_joints_deg"])
    T_base_tool0 = to_numpy(forward_kinematics(rm, scan_q_rad, return_end=True))
    T_base_link6 = tool0_to_link6(T_base_tool0)
    T_base_cam = T_base_link6 @ calib_ctx["T_link6_cam_cv"]
    T_cam_base = np.linalg.inv(T_base_cam)

    # 构造一个放在工作区中央的虚拟长方体木块（宽 22mm × 长 58mm × 高 30mm，旋转 35°）
    gt_x, gt_y = 0.34, 0.02
    gt_z_top = calib_ctx["z_table_m"] + 0.030
    gt_yaw_deg = 35.0  # 短边方向（夹爪方向）
    c, s = np.cos(np.deg2rad(gt_yaw_deg)), np.sin(np.deg2rad(gt_yaw_deg))
    R_obj = np.array([[c, -s], [s, c]])

    # 在物体顶面生成密集采样点并投影到 640x480 D405 图像
    w, h = 640, 480
    intr = {"width": w, "height": h, "fx": 390.0, "fy": 390.0, "cx": 320.0, "cy": 240.0}
    mask = np.zeros((h, w), dtype=np.uint8)
    depth_m = np.full((h, w), 0.38, dtype=np.float32)

    u_grid, v_grid = np.meshgrid(np.linspace(-0.011, 0.011, 45), np.linspace(-0.029, 0.029, 95))
    local_xy = np.column_stack([u_grid.ravel(), v_grid.ravel()])
    world_xy = (R_obj @ local_xy.T).T + np.array([gt_x, gt_y])
    pts_base = np.column_stack([world_xy, np.full(len(world_xy), gt_z_top)])
    pts_cam = (T_cam_base[:3, :3] @ pts_base.T).T + T_cam_base[:3, 3]

    us = np.round(pts_cam[:, 0] * intr["fx"] / pts_cam[:, 2] + intr["cx"]).astype(int)
    vs = np.round(pts_cam[:, 1] * intr["fy"] / pts_cam[:, 2] + intr["cy"]).astype(int)
    in_view = (us >= 0) & (us < w) & (vs >= 0) & (vs < h) & (pts_cam[:, 2] > 0.06)
    for ui, vi, zi in zip(us[in_view], vs[in_view], pts_cam[in_view, 2]):
        mask[vi, ui] = 255
        depth_m[vi, ui] = float(zi)
    # 闭合微孔形成完整实例掩码
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    cand = estimate_grasp_from_mask(mask, depth_m, intr, T_base_link6, calib_ctx, geom_cfg, class_name="block", confidence=0.95)
    yaw_est_deg = float(np.rad2deg(cand.yaw_rad))
    print("\n================ Stage 5 掩码 3D 抓取解算自测 ================")
    print(f"加载真实标定外参: calibrated={calib_ctx['calibrated']}, RMSE={calib_ctx['rmse_mm']} mm")
    print(f"真值: center=({gt_x:.4f}, {gt_y:.4f})m, z_top={gt_z_top:.4f}m, width=22.0mm, yaw={gt_yaw_deg:.1f}°")
    print(
        f"解算: center=({cand.x_m:.4f}, {cand.y_m:.4f})m, z_top={cand.z_top_m:.4f}m, "
        f"z_grasp={cand.z_grasp_m:.4f}m, width={cand.width_mm:.1f}mm, yaw={yaw_est_deg:.1f}°, feasible={cand.is_feasible}"
    )
    err_xy_mm = float(np.hypot(cand.x_m - gt_x, cand.y_m - gt_y) * 1000.0)
    err_yaw = abs(yaw_est_deg - gt_yaw_deg)
    print(f"误差: ΔXY={err_xy_mm:.2f} mm, ΔWidth={abs(cand.width_mm - 22.0):.2f} mm, ΔYaw={err_yaw:.2f}°")
    assert cand.is_feasible and err_xy_mm < 3.0 and err_yaw < 3.0
    print("✓ Stage 5 掩码 -> 基座 3D 抓取姿态解算引擎自测通过！\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Stage 5: 分割掩码 -> 基座 3D 抓取姿态解算引擎")
    parser.add_argument("--self-test", action="store_true", help="运行基于真实手眼外参的离线 3D 抓取精度自测")
    args = parser.parse_args()
    if args.self_test:
        run_self_test()
    else:
        print("本模块为可复用几何引擎，加 --self-test 可立即运行自测。")
