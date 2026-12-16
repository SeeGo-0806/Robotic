"""
capture_core/mujoco_dry_run.py — 权威 safety_limits.yaml + MuJoCo 全模型正间隙距离与上位机 S 曲线预演（M2.1）

M2.1 工程加固（落实 M2 复审 §1 / §3 / §4 与上位机运动复用）：
    1. 权威限位强校验：默认强制校验路径为主仓唯一 `C:\\Robotic\\hardware\\configs\\safety_limits.yaml`，
       校验全部必需字段（含 `collision_monitor`）、有限值、软硬限位包含关系与上下界，彻底删除无依据的
       `max_reach_m + 0.04` 放宽；
    2. 倾斜桌面法向碰撞体：按 RANSAC 发现的完整平面方程 `(plane_point_m, plane_normal)` 旋转建桌，
       并按有符号法向距离校验所有关键连杆/指尖/相机净空，绝不用水平中位面低估倾斜高边；
    3. 真实几何正间隙查询：为碰撞体配置有效 `geom_margin/geom_gap = 0.005 m` 并对全部活动几何对直接调用
       `mujoco.mj_geomDistance`，精确区分正间隙违例 (`0 <= d < margin`)、穿透 (`d < 0`) 与安全 (`d >= margin`)；
    4. 实际 FK 视场检查：在 5-DoF IK 得到的真实 `T_base_cam_cv_fk` 下投影目标包围盒与双指尖，校验边缘留白、
       可见面积与夹爪无遮挡；
    5. 复用上位机同源 7 段 S 曲线 (`StudioSCurveDryRunBackend`) 规划全部视角间过渡段，强制采样步长 `<= 2.0°`，
       完整记录命令子步、起止关节、动力学上限、段间连续性与最小几何距离。
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import mujoco
import numpy as np
import yaml

from shared.env_guard import SAFETY_YAML_PATH

from calibration.profile_io import (
    CameraProfile,
    cv_to_mujoco_cam_transform,
    invert_transform,
    make_transform,
    validate_se3_matrix,
)
from cameras.base import require_finite_float, require_strict_bool
from capture_core.motion_backend import (
    HARD_MAX_SAMPLING_STEP_DEG,
    BaseMotionBackend,
    StudioSCurveDryRunBackend,
)
from capture_core.viewpoint_planner import CandidateViewpoint

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
ROBOT_BODIES = ("base_link", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "link8")
WRIST_BODIES = ("link4", "link5", "link6")
GRIPPER_NEUTRAL_OPEN_M = 0.02

_ADJACENT_BODY_PAIRS = frozenset(
    {
        frozenset(("base_link", "link1")),
        frozenset(("link1", "link2")),
        frozenset(("link2", "link3")),
        frozenset(("link3", "link4")),
        frozenset(("link4", "link5")),
        frozenset(("link5", "link6")),
        frozenset(("link6", "link7")),
        frozenset(("link6", "link8")),
        frozenset(("link7", "link8")),
    }
)


@dataclass(frozen=True)
class DryRunSafetyParams:
    min_camera_table_clearance_m: float = 0.080
    table_contact_margin_m: float = 0.002
    self_contact_margin_m: float = 0.001
    ik_pos_tol_m: float = 0.004
    ik_rot_tol_deg: float = 3.0
    transition_step_deg: float = 2.0
    max_auto_speed_param: float = 18.0
    settle_time_per_view_s: float = 0.5
    min_accepted_views: int = 8
    min_target_border_margin_px: float = 12.0
    min_target_bbox_area_ratio: float = 0.002
    target_box_size_m: float = 0.060


@dataclass
class DryRunPlanResult:
    plan_executable: bool
    safety_limits_path: str
    safety_limits_sha256: str
    mjcf_path: str
    mjcf_sha256: str
    table_z_m: float
    table_plane_normal: Tuple[float, float, float]
    table_plane_point_m: Tuple[float, float, float]
    gripper_state: Dict[str, float]
    interpolation_spec: Dict[str, Any]
    viewpoints: List[Dict[str, Any]] = field(default_factory=list)
    accepted_order_ids: List[str] = field(default_factory=list)
    transitions: List[Dict[str, Any]] = field(default_factory=list)
    planning_summary: Dict[str, Any] = field(default_factory=dict)
    failure_reason: str = ""


def load_authoritative_safety_limits(
    safety_yaml_path: str | Path = SAFETY_YAML_PATH,
    *,
    allow_non_authoritative_for_test: bool = False,
) -> Tuple[Dict[str, Any], str]:
    """
    严格加载主仓唯一 `hardware/configs/safety_limits.yaml`（缺失、非权威路径、或任一必需字段非法即报错停机）。
    返回: (cfg_dict, raw_file_sha256)
    """
    p = Path(safety_yaml_path)
    if not p.is_file():
        raise FileNotFoundError(f"缺少安全限位配置 safety_limits.yaml，已强制停机: {p}")

    if not allow_non_authoritative_for_test:
        if p.resolve() != SAFETY_YAML_PATH.resolve():
            raise ValueError(
                f"禁止使用非权威安全配置路径 {p.resolve()}；"
                f"正式运行必须读取主仓唯一 {SAFETY_YAML_PATH.resolve()}"
            )

    raw_bytes = p.read_bytes()
    sha256 = hashlib.sha256(raw_bytes).hexdigest()
    cfg = yaml.safe_load(raw_bytes.decode("utf-8"))
    if not isinstance(cfg, dict):
        raise ValueError(f"safety_limits.yaml 格式无效（非映射对象）: {p}")

    for sec in ("joints", "workspace_fence", "collision_monitor", "real_robot_safety"):
        if not isinstance(cfg.get(sec), dict):
            raise ValueError(f"safety_limits.yaml 缺少必需节 '{sec}': {p}")

    # 1. joints 强校验：有限值 + 软硬限位严格包含关系 (hard_min <= soft_min < soft_max <= hard_max)
    joints = cfg["joints"]
    j_arrays: Dict[str, List[float]] = {}
    for k in ("hard_min_deg", "soft_min_deg", "soft_max_deg", "hard_max_deg"):
        arr = joints.get(k)
        if not isinstance(arr, list) or len(arr) != 6:
            raise ValueError(f"safety_limits.yaml joints.{k} 必须为长度为 6 的数值列表")
        j_arrays[k] = [require_finite_float(v, f"joints.{k}[{i}]") for i, v in enumerate(arr)]
    for i in range(6):
        hmin, smin, smax, hmax = (
            j_arrays["hard_min_deg"][i],
            j_arrays["soft_min_deg"][i],
            j_arrays["soft_max_deg"][i],
            j_arrays["hard_max_deg"][i],
        )
        if not (hmin <= smin < smax <= hmax):
            raise ValueError(
                f"safety_limits.yaml 关节 J{i+1} 软硬限位包含关系非法: "
                f"hard=[{hmin},{hmax}], soft=[{smin},{smax}]"
            )

    # 2. workspace_fence 强校验：有限值 + 上下界
    wf = cfg["workspace_fence"]
    wf_vals = {
        k: require_finite_float(wf.get(k), f"workspace_fence.{k}")
        for k in (
            "x_min_m",
            "x_max_m",
            "y_min_m",
            "y_max_m",
            "z_max_m",
            "max_reach_m",
            "grasp_center_z_min_m",
            "fingertip_z_min_m",
            "wrist_link_z_min_m",
        )
    }
    if wf_vals["x_min_m"] >= wf_vals["x_max_m"] or wf_vals["y_min_m"] >= wf_vals["y_max_m"]:
        raise ValueError("safety_limits.yaml workspace_fence X/Y 上下界非法")
    if wf_vals["z_max_m"] <= 0.0 or wf_vals["max_reach_m"] <= 0.0:
        raise ValueError("safety_limits.yaml workspace_fence z_max_m / max_reach_m 必须 > 0")
    for ck in ("grasp_center_z_min_m", "fingertip_z_min_m", "wrist_link_z_min_m"):
        if wf_vals[ck] < 0.0:
            raise ValueError(f"safety_limits.yaml workspace_fence.{ck} 必须 >= 0")

    # 3. collision_monitor 强校验（禁止空字典或残缺字段！）
    cm = cfg["collision_monitor"]
    for k in ("table_penetration_warn_m", "object_penetration_warn_m", "table_force_warn_n", "contact_force_warn_n"):
        if k not in cm:
            raise ValueError(f"safety_limits.yaml collision_monitor 缺少必需字段 '{k}'")
        require_finite_float(cm[k], f"collision_monitor.{k}", strictly_positive=True)
    if "block_unsafe_commands" not in cm:
        raise ValueError("safety_limits.yaml collision_monitor 缺少 block_unsafe_commands")
    require_strict_bool(cm["block_unsafe_commands"], "collision_monitor.block_unsafe_commands")

    # 4. real_robot_safety 强校验
    rs = cfg["real_robot_safety"]
    for k in ("default_speed", "max_speed", "max_single_step_deg", "interp_step_deg"):
        if k not in rs:
            raise ValueError(f"safety_limits.yaml real_robot_safety 缺少必需字段 '{k}'")
        require_finite_float(rs[k], f"real_robot_safety.{k}", strictly_positive=True)
    if float(rs["default_speed"]) > float(rs["max_speed"]):
        raise ValueError("safety_limits.yaml default_speed 不得超过 max_speed")
    park = rs.get("safe_park_joints_deg")
    if not isinstance(park, list) or len(park) != 6:
        raise ValueError("safety_limits.yaml real_robot_safety.safe_park_joints_deg 必须为 6 轴列表")
    for i, v in enumerate(park):
        fv = require_finite_float(v, f"real_robot_safety.safe_park_joints_deg[{i}]")
        if not (j_arrays["soft_min_deg"][i] <= fv <= j_arrays["soft_max_deg"][i]):
            raise ValueError(f"safe_park_joints_deg[{i}]={fv} 超出软限位")

    return cfg, sha256


def get_official_alicia_mjcf_path() -> Path:
    import synriard

    xml_path = Path(synriard.__file__).parent / "mjcf" / "Alicia_M_v1_2" / "Alicia_M_v1_2_follower.xml"
    if not xml_path.is_file():
        raise FileNotFoundError(f"找不到官方 Alicia-M MJCF 文件: {xml_path}")
    return xml_path


def _rot_to_quat_wxyz(R: np.ndarray) -> List[float]:
    q = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=np.float64).reshape(9))
    return [float(x) for x in q]


def _normal_to_rotation_matrix(normal: Sequence[float]) -> np.ndarray:
    """构造以 `normal` 为局部 +Z 轴的右手正交旋转矩阵（用于倾斜桌面实体碰撞盒）。"""
    z = np.asarray(normal, dtype=np.float64).ravel()[:3]
    z = z / max(1e-12, float(np.linalg.norm(z)))
    if z[2] < 0.0:
        z = -z
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    if abs(float(np.dot(z, ref))) > 0.95:
        ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    y = np.cross(z, ref)
    y /= max(1e-12, float(np.linalg.norm(y)))
    x = np.cross(y, z)
    x /= max(1e-12, float(np.linalg.norm(x)))
    return np.column_stack([x, y, z])


def build_m2_collision_model(
    table_z_m: float,
    camera_profile: CameraProfile,
    *,
    table_plane_normal: Sequence[float] = (0.0, 0.0, 1.0),
    table_plane_point_m: Optional[Sequence[float]] = None,
    camera_box_half_extents_m: Tuple[float, float, float] = (0.025, 0.025, 0.014),
    contact_margin_m: float = 0.005,
) -> Tuple[mujoco.MjModel, mujoco.MjData]:
    """
    构建用于 M2 安全预演的 Alicia-M MuJoCo 碰撞检测模型：
      - 实体桌面按完整平面方程 `(plane_point, plane_normal)` 旋转放置（忠实还原倾斜桌面高边）；
      - 所有参与碰撞的几何体均配置有效 `margin/gap = contact_margin_m`（5 mm 探测包络）；
      - `link6` 按冻结契约 1 唯一权威矩阵挂载 `wrist_camera_site` 与保守 D405 相机碰撞盒。
    """
    xml_path = get_official_alicia_mjcf_path()
    spec = mujoco.MjSpec.from_file(str(xml_path))
    spec.option.gravity = [0.0, 0.0, -9.81]

    # 为既有机械臂碰撞几何配置正 margin/gap（不改变物理包络，开启正间隙接触生成）
    for bname in ("link1", "link2", "link3", "link4", "link5", "link6"):
        b = spec.body(bname)
        for g in b.geoms:
            if g.contype != 0 or g.conaffinity != 0:
                g.margin = float(contact_margin_m)
                g.gap = float(contact_margin_m)

    for bname, sign_x, side in (("link7", -1.0, "left"), ("link8", +1.0, "right")):
        fb = spec.body(bname)
        for g in fb.geoms:
            g.contype = 0
            g.conaffinity = 0
        fb.add_geom(
            name=f"{side}_finger_pad_col",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sign_x * 0.020, 0.0, -0.0035],
            size=[0.019, 0.011, 0.0035],
            contype=1,
            conaffinity=1,
            margin=float(contact_margin_m),
            gap=float(contact_margin_m),
        )
        fb.add_geom(
            name=f"{side}_finger_body_col",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sign_x * 0.044, 0.0, -0.0155],
            size=[0.015, 0.016, 0.012],
            contype=1,
            conaffinity=1,
            margin=float(contact_margin_m),
            gap=float(contact_margin_m),
        )
        fb.add_site(name=f"{side}_tip_site", pos=[sign_x * 0.001, 0.0, -0.002])

    link6 = spec.body("link6")
    link6.add_site(name="grasp_center", pos=[0.0, 0.0, 0.122])

    if camera_profile.extrinsics is not None and camera_profile.extrinsics.mount_mode == "eye_in_hand":
        T_l6_cam_mj = cv_to_mujoco_cam_transform(camera_profile.extrinsics.T_parent_cam_cv)
        cam_pos = [float(v) for v in T_l6_cam_mj[:3, 3]]
        cam_quat = _rot_to_quat_wxyz(T_l6_cam_mj[:3, :3])
        link6.add_site(name="wrist_camera_site", pos=cam_pos, quat=cam_quat)
        link6.add_geom(
            name="wrist_camera_col",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=cam_pos,
            quat=cam_quat,
            size=list(camera_box_half_extents_m),
            contype=1,
            conaffinity=1,
            margin=float(contact_margin_m),
            gap=float(contact_margin_m),
        )
    else:
        link6.add_site(name="wrist_camera_site", pos=[0.0, 0.0, 0.05])

    # 按完整平面方程构建实体桌面（顶面严格重合 n · (p - p0) = 0，沿 -n 偏移半厚 0.02 m）
    n_vec = np.asarray(table_plane_normal, dtype=np.float64).ravel()[:3]
    n_vec = n_vec / max(1e-12, float(np.linalg.norm(n_vec)))
    if n_vec[2] < 0.0:
        n_vec = -n_vec
    p0 = (
        np.asarray(table_plane_point_m, dtype=np.float64).ravel()[:3]
        if table_plane_point_m is not None
        else np.array([0.22, 0.0, float(table_z_m)], dtype=np.float64)
    )
    # 将桌面中心 XY 锚定在工作区附近 (0.22, 0.0)，Z 由精确平面方程决定
    d_plane = -float(np.dot(n_vec, p0))
    z_center_top = -(n_vec[0] * 0.22 + n_vec[1] * 0.0 + d_plane) / max(1e-6, float(n_vec[2]))
    table_top_anchor = np.array([0.22, 0.0, z_center_top], dtype=np.float64)
    box_half_thick = 0.02
    table_center = table_top_anchor - box_half_thick * n_vec
    R_table = _normal_to_rotation_matrix(n_vec)

    spec.worldbody.add_geom(
        name="workbench_table",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[float(v) for v in table_center],
        quat=_rot_to_quat_wxyz(R_table),
        size=[0.60, 0.50, box_half_thick],
        contype=1,
        conaffinity=1,
        margin=float(contact_margin_m),
        gap=float(contact_margin_m),
    )

    model = spec.compile()
    data = mujoco.MjData(model)
    return model, data


def _set_arm_qpos_rad(model: mujoco.MjModel, data: mujoco.MjData, q_rad: Sequence[float]) -> None:
    for i, jname in enumerate(ARM_JOINTS):
        data.joint(jname).qpos[0] = float(q_rad[i])
    for fname in ("left_finger", "right_finger"):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, fname)
        if jid >= 0:
            data.joint(fname).qpos[0] = GRIPPER_NEUTRAL_OPEN_M
    mujoco.mj_forward(model, data)


def get_link6_pose(data: mujoco.MjData) -> np.ndarray:
    R = data.body("link6").xmat.reshape(3, 3).copy()
    p = data.body("link6").xpos.copy()
    return make_transform(R, p)


def compute_whole_model_min_distances(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    distmax_m: float = 0.25,
) -> Dict[str, Any]:
    """
    使用 `mujoco.mj_geomDistance` 对全模型所有活动碰撞几何对直接查询有符号最小几何距离：
      - `min_table_geom_dist_m`: 机械臂 (link1..link8 + 腕部相机盒) 到实体桌面的最小几何距离（负=穿透，正=真实间隙）；
      - `min_self_geom_dist_m` : 非相邻机械臂连杆/相机之间的最小几何距离。
    """
    table_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "workbench_table")
    robot_geoms: List[Tuple[int, str, str]] = []
    for gid in range(int(model.ngeom)):
        if gid == table_gid:
            continue
        if int(model.geom_contype[gid]) == 0 and int(model.geom_conaffinity[gid]) == 0:
            continue
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[gid])) or ""
        if bname in ROBOT_BODIES:
            gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or f"geom_{gid}"
            robot_geoms.append((gid, bname, gname))

    min_table_dist = float(distmax_m)
    min_table_pair = ""
    if table_gid >= 0:
        for gid, bname, gname in robot_geoms:
            if bname == "base_link":
                continue
            d = float(mujoco.mj_geomDistance(model, data, gid, table_gid, distmax_m, None))
            if d < min_table_dist:
                min_table_dist = d
                min_table_pair = f"{bname}:{gname}<->workbench_table"

    min_self_dist = float(distmax_m)
    min_self_pair = ""
    n_rg = len(robot_geoms)
    for i in range(n_rg):
        gid1, b1, g1 = robot_geoms[i]
        for j in range(i + 1, n_rg):
            gid2, b2, g2 = robot_geoms[j]
            if b1 == b2 or frozenset((b1, b2)) in _ADJACENT_BODY_PAIRS:
                continue
            d = float(mujoco.mj_geomDistance(model, data, gid1, gid2, distmax_m, None))
            if d < min_self_dist:
                min_self_dist = d
                min_self_pair = f"{b1}:{g1}<->{b2}:{g2}"

    return {
        "min_table_geom_dist_m": min_table_dist,
        "min_table_pair": min_table_pair,
        "min_self_geom_dist_m": min_self_dist,
        "min_self_pair": min_self_pair,
    }


def evaluate_fk_target_visibility(
    T_base_cam_cv_fk: np.ndarray,
    camera_profile: CameraProfile,
    target_xyz_m: Sequence[float],
    data: mujoco.MjData,
    *,
    target_box_size_m: float = 0.060,
    min_border_margin_px: float = 12.0,
    min_bbox_area_ratio: float = 0.002,
) -> Dict[str, Any]:
    """
    在 5-DoF IK 求得的真实滚转姿态 `T_base_cam_cv_fk` 下，校验目标包围盒的图像边距、
    可见面积占比以及双指尖是否落入目标投影框前方形成遮挡。
    """
    intr = camera_profile.intrinsics
    w, h = float(intr.width), float(intr.height)
    K = intr.to_matrix()
    dist = intr.to_dist_coeffs()

    T_cam_base = invert_transform(T_base_cam_cv_fk)
    tx, ty, tz = float(target_xyz_m[0]), float(target_xyz_m[1]), float(target_xyz_m[2])
    hs = float(target_box_size_m) * 0.5
    corners_base = np.array(
        [
            [tx + sx * hs, ty + sy * hs, tz + sz * hs]
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
            for sz in (-1.0, 1.0)
        ],
        dtype=np.float64,
    )
    corners_cam = (corners_base @ T_cam_base[:3, :3].T) + T_cam_base[:3, 3]
    z_min_cam = float(np.min(corners_cam[:, 2]))
    vr = (camera_profile.depth or {}).get("valid_range_m") or [0.05, 2.50]

    reasons: List[str] = []
    if z_min_cam <= float(vr[0]):
        reasons.append(f"TARGET_OUT_OF_FOV: 目标近面距相机 {z_min_cam:.3f}m <= 有效近限 {vr[0]:.3f}m")
        return {
            "visible_ok": False,
            "min_border_margin_px": -1.0,
            "projected_bbox_area_ratio": 0.0,
            "gripper_occludes_target": False,
            "reasons": reasons,
        }

    rvec_zero = np.zeros((3, 1), dtype=np.float64)
    tvec_zero = np.zeros((3, 1), dtype=np.float64)
    proj, _ = cv2.projectPoints(corners_cam, rvec_zero, tvec_zero, K, dist)
    uv = proj.reshape(-1, 2)
    u_min, u_max = float(np.min(uv[:, 0])), float(np.max(uv[:, 0]))
    v_min, v_max = float(np.min(uv[:, 1])), float(np.max(uv[:, 1]))

    border_margin_px = min(u_min, v_min, (w - 1.0) - u_max, (h - 1.0) - v_max)
    area_ratio = max(0.0, (u_max - u_min) * (v_max - v_min)) / max(1.0, w * h)

    if border_margin_px < min_border_margin_px:
        reasons.append(f"TARGET_OUT_OF_FOV: 目标投影边缘留白 {border_margin_px:.1f}px < {min_border_margin_px:.1f}px")
    if area_ratio < min_bbox_area_ratio:
        reasons.append(f"TARGET_OUT_OF_FOV: 目标投影面积占比 {area_ratio:.4f} < {min_bbox_area_ratio:.4f}")

    # 检查双指尖站点是否投影落入目标包围盒前方（粗略防夹爪遮挡）
    gripper_occludes = False
    target_center_cam_z = float(np.mean(corners_cam[:, 2]))
    for sname in ("left_tip_site", "right_tip_site"):
        tip_base = data.site(sname).xpos.reshape(1, 3)
        tip_cam = (tip_base @ T_cam_base[:3, :3].T) + T_cam_base[:3, 3]
        tz_c = float(tip_cam[0, 2])
        if 0.02 < tz_c < target_center_cam_z - 0.01:
            tp, _ = cv2.projectPoints(tip_cam, rvec_zero, tvec_zero, K, dist)
            tu, tv = float(tp[0, 0, 0]), float(tp[0, 0, 1])
            if (u_min <= tu <= u_max) and (v_min <= tv <= v_max):
                gripper_occludes = True
                reasons.append(f"GRIPPER_OCCLUSION: {sname} 投影 ({tu:.0f},{tv:.0f}) 遮挡目标区域")

    return {
        "visible_ok": len(reasons) == 0,
        "min_border_margin_px": round(border_margin_px, 2),
        "projected_bbox_area_ratio": round(area_ratio, 5),
        "gripper_occludes_target": gripper_occludes,
        "reasons": reasons,
    }


def solve_link6_6dof_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    T_base_link6_desired: np.ndarray,
    soft_min_rad: np.ndarray,
    soft_max_rad: np.ndarray,
    *,
    seeds_deg: Optional[Sequence[Sequence[float]]] = None,
    pos_tol_m: float = 0.004,
    rot_tol_deg: float = 3.0,
    max_iters: int = 120,
) -> Tuple[bool, np.ndarray, float, float]:
    T_des = validate_se3_matrix(T_base_link6_desired, name="T_base_link6_desired")
    p_des = T_des[:3, 3]
    R_des = T_des[:3, :3]

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    arm_dof_cols = [int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in ARM_JOINTS]

    default_seeds_deg = [
        [0.0, -60.0, -60.0, 0.0, -50.0, 0.0],
        [35.0, -58.0, -58.0, 0.0, -52.0, 0.0],
        [-35.0, -58.0, -58.0, 0.0, -52.0, 0.0],
        [0.0, -45.0, -75.0, 0.0, -45.0, 0.0],
        [0.0, -75.0, -45.0, 0.0, -55.0, 0.0],
    ]
    all_seeds = [np.deg2rad(s) for s in (list(seeds_deg or []) + default_seeds_deg)]
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    jacr = np.zeros((3, model.nv), dtype=np.float64)
    rot_tol_rad = math.radians(rot_tol_deg)

    global_best_q = np.clip(all_seeds[0].copy(), soft_min_rad, soft_max_rad)
    global_best_score, global_best_pos, global_best_rot = 1e9, 1e9, 1e9

    for q_init in all_seeds:
        q = np.clip(np.asarray(q_init, dtype=np.float64).ravel()[:6], soft_min_rad, soft_max_rad)
        for _ in range(max_iters):
            _set_arm_qpos_rad(model, data, q)
            p_cur = data.body("link6").xpos
            R_cur = data.body("link6").xmat.reshape(3, 3)
            e_pos = p_des - p_cur
            rvec, _ = cv2.Rodrigues(R_des @ R_cur.T)
            e_rot = rvec.ravel()
            pos_err = float(np.linalg.norm(e_pos))
            rot_err = float(np.linalg.norm(e_rot))
            score = pos_err + 0.12 * rot_err
            if score < global_best_score:
                global_best_score, global_best_q, global_best_pos, global_best_rot = score, q.copy(), pos_err, rot_err
            if pos_err <= pos_tol_m and rot_err <= rot_tol_rad:
                return True, q, round(pos_err * 1000.0, 3), round(math.degrees(rot_err), 3)
            mujoco.mj_jacBody(model, data, jacp, jacr, body_id)
            J = np.vstack([jacp[:, arm_dof_cols], jacr[:, arm_dof_cols] * 0.5])
            err_vec = np.concatenate([e_pos, e_rot * 0.5])
            damping = 0.006 if pos_err < 0.03 else 0.02
            dq = np.clip(J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), err_vec), -0.25, 0.25)
            q = np.clip(q + 0.7 * dq, soft_min_rad, soft_max_rad)

    ok = (global_best_pos <= pos_tol_m) and (global_best_rot <= rot_tol_rad)
    return ok, global_best_q, round(global_best_pos * 1000.0, 3), round(math.degrees(global_best_rot), 3)


def solve_camera_lookat_5dof_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    cam_pos_base_desired: Sequence[float],
    optical_z_base_desired: Sequence[float],
    soft_min_rad: np.ndarray,
    soft_max_rad: np.ndarray,
    *,
    seeds_deg: Optional[Sequence[Sequence[float]]] = None,
    pos_tol_m: float = 0.004,
    aim_tol_deg: float = 3.0,
    max_iters: int = 120,
) -> Tuple[bool, np.ndarray, float, float]:
    """精确 5×6 切平面相机光轴 IK（3-DoF 光学中心 + 2-DoF 光轴瞄准 + 1-DoF 滚转零空间）。"""
    p_des = np.asarray(cam_pos_base_desired, dtype=np.float64).ravel()[:3]
    z_des = np.asarray(optical_z_base_desired, dtype=np.float64).ravel()[:3]
    z_des = z_des / max(1e-12, float(np.linalg.norm(z_des)))

    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "wrist_camera_site")
    arm_dof_cols = [int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in ARM_JOINTS]

    default_seeds_deg = [
        [0.0, -60.0, -60.0, 0.0, -50.0, 0.0],
        [45.0, -58.0, -58.0, 0.0, -52.0, 0.0],
        [-45.0, -58.0, -58.0, 0.0, -52.0, 0.0],
        [0.0, -45.0, -75.0, 0.0, -45.0, 0.0],
        [0.0, -75.0, -45.0, 0.0, -55.0, 0.0],
        [80.0, -60.0, -60.0, 0.0, -50.0, 0.0],
        [-80.0, -60.0, -60.0, 0.0, -50.0, 0.0],
    ]
    all_seeds = [np.deg2rad(s) for s in (list(seeds_deg or []) + default_seeds_deg)]
    q_pref = np.deg2rad(np.array([0.0, -60.0, -60.0, 0.0, -50.0, 0.0], dtype=np.float64))

    jacp = np.zeros((3, model.nv), dtype=np.float64)
    jacr = np.zeros((3, model.nv), dtype=np.float64)
    aim_tol_rad = math.radians(aim_tol_deg)

    global_best_q = np.clip(all_seeds[0].copy(), soft_min_rad, soft_max_rad)
    global_best_score, global_best_pos, global_best_aim = 1e9, 1e9, 1e9

    for q_init in all_seeds:
        q = np.clip(np.asarray(q_init, dtype=np.float64).ravel()[:6], soft_min_rad, soft_max_rad)
        for _ in range(max_iters):
            _set_arm_qpos_rad(model, data, q)
            p_cur = data.site("wrist_camera_site").xpos
            R_mj = data.site("wrist_camera_site").xmat.reshape(3, 3)
            x_cur, y_cur, z_cur = R_mj[:, 0], R_mj[:, 1], -R_mj[:, 2]

            e_pos = p_des - p_cur
            dot_z = float(np.clip(np.dot(z_cur, z_des), -1.0, 1.0))
            aim_err = float(math.acos(dot_z))
            c = np.cross(z_cur, z_des)
            c_norm = float(np.linalg.norm(c))
            if c_norm > 1e-8:
                w_err = (aim_err / c_norm) * c
            elif aim_err > 1.0:
                w_err = aim_err * x_cur
            else:
                w_err = np.zeros(3, dtype=np.float64)

            pos_err = float(np.linalg.norm(e_pos))
            score = pos_err + 0.12 * aim_err
            if score < global_best_score:
                global_best_score, global_best_q, global_best_pos, global_best_aim = score, q.copy(), pos_err, aim_err

            if pos_err <= pos_tol_m and aim_err <= aim_tol_rad:
                return True, q, round(pos_err * 1000.0, 3), round(math.degrees(aim_err), 3)

            mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
            Jp = jacp[:, arm_dof_cols]
            Jr = jacr[:, arm_dof_cols]
            J_aim = np.vstack([x_cur @ Jr, y_cur @ Jr])
            e_aim = np.array([float(x_cur @ w_err), float(y_cur @ w_err)], dtype=np.float64)

            w_rot = 0.35
            J5 = np.vstack([Jp, w_rot * J_aim])
            err5 = np.concatenate([e_pos, w_rot * e_aim])
            damping = 0.004 if pos_err < 0.03 else 0.015
            J5_pinv = J5.T @ np.linalg.solve(J5 @ J5.T + damping * np.eye(5), np.eye(5))
            N_null = np.eye(6) - J5_pinv @ J5
            dq = np.clip((J5_pinv @ err5) + 0.06 * (N_null @ (q_pref - q)), -0.24, 0.24)
            q = np.clip(q + 0.72 * dq, soft_min_rad, soft_max_rad)

    ok = (global_best_pos <= pos_tol_m) and (global_best_aim <= aim_tol_rad)
    return ok, global_best_q, round(global_best_pos * 1000.0, 3), round(math.degrees(global_best_aim), 3)


def check_mujoco_state_safety(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_rad: Sequence[float],
    safety_cfg: Dict[str, Any],
    table_z_m: float,
    params: DryRunSafetyParams,
    *,
    table_plane_normal: Sequence[float] = (0.0, 0.0, 1.0),
    table_plane_point_m: Optional[Sequence[float]] = None,
) -> Tuple[bool, List[str], Dict[str, float]]:
    """
    对单个关节配置执行全模型安全核查：
      1. 软限位；
      2. 严格工作空间围栏（彻底移除 +0.04m 放宽）；
      3. 相对完整倾斜桌面方程的有符号法向净空；
      4. `mujoco.mj_geomDistance` 全模型真实最小几何距离（桌面 >= 2 mm、自碰 >= 1 mm）。
    返回: (safe, rejection_reasons, distance_metrics_mm)
    """
    reasons: List[str] = []
    q_arr = np.asarray(q_rad, dtype=np.float64).ravel()[:6]
    q_deg = np.rad2deg(q_arr)

    jcfg = safety_cfg["joints"]
    soft_min = np.asarray(jcfg["soft_min_deg"], dtype=np.float64)
    soft_max = np.asarray(jcfg["soft_max_deg"], dtype=np.float64)
    for i in range(6):
        if q_deg[i] < soft_min[i] - 1e-3 or q_deg[i] > soft_max[i] + 1e-3:
            reasons.append(f"SOFT_JOINT_LIMIT: J{i+1}={q_deg[i]:.1f}° 超出 [{soft_min[i]:.1f}°, {soft_max[i]:.1f}°]")

    _set_arm_qpos_rad(model, data, q_arr)

    wf = safety_cfg["workspace_fence"]
    x_min, x_max = float(wf["x_min_m"]), float(wf["x_max_m"])
    y_min, y_max = float(wf["y_min_m"]), float(wf["y_max_m"])
    z_max = float(wf["z_max_m"])
    max_reach = float(wf["max_reach_m"])
    wrist_z_min = float(wf["wrist_link_z_min_m"])
    grasp_z_min = float(wf["grasp_center_z_min_m"])
    tip_z_min = float(wf["fingertip_z_min_m"])

    # 严格工作空间围栏检查（无任何未授权放宽！）
    for pname, xyz in (
        ("link6", data.body("link6").xpos),
        ("grasp_center", data.site("grasp_center").xpos),
        ("wrist_camera", data.site("wrist_camera_site").xpos),
    ):
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        if not (x_min <= x <= x_max and y_min <= y <= y_max and z <= z_max):
            reasons.append(
                f"WORKSPACE_FENCE: {pname} ({x:+.3f},{y:+.3f},{z:+.3f}) 超出围栏 "
                f"X[{x_min},{x_max}] Y[{y_min},{y_max}] Z<={z_max}"
            )
        reach = float(np.linalg.norm([x, y, max(0.0, z - 0.10)]))
        if reach > max_reach:
            reasons.append(f"WORKSPACE_FENCE: {pname} 伸展半径 {reach:.3f}m 超过严格上限 {max_reach:.3f}m")

    # 相对完整倾斜桌面平面方程的有符号法向净空
    n_vec = np.asarray(table_plane_normal, dtype=np.float64).ravel()[:3]
    n_vec = n_vec / max(1e-12, float(np.linalg.norm(n_vec)))
    if n_vec[2] < 0.0:
        n_vec = -n_vec
    p0 = (
        np.asarray(table_plane_point_m, dtype=np.float64).ravel()[:3]
        if table_plane_point_m is not None
        else np.array([0.22, 0.0, float(table_z_m)], dtype=np.float64)
    )

    def _signed_plane_dist(pt: np.ndarray) -> float:
        return float(np.dot(np.asarray(pt, dtype=np.float64) - p0, n_vec))

    plane_clearances_m: List[float] = []
    for bname in WRIST_BODIES:
        clr = _signed_plane_dist(data.body(bname).xpos)
        plane_clearances_m.append(clr)
        if clr < wrist_z_min:
            reasons.append(f"CLEARANCE_VIOLATION: {bname} 法向离桌 {clr*1000:.1f}mm < {wrist_z_min*1000:.1f}mm")

    gc_clr = _signed_plane_dist(data.site("grasp_center").xpos)
    plane_clearances_m.append(gc_clr)
    if gc_clr < grasp_z_min:
        reasons.append(f"CLEARANCE_VIOLATION: grasp_center 法向离桌 {gc_clr*1000:.1f}mm < {grasp_z_min*1000:.1f}mm")

    for sname in ("left_tip_site", "right_tip_site"):
        t_clr = _signed_plane_dist(data.site(sname).xpos)
        plane_clearances_m.append(t_clr)
        if t_clr < tip_z_min:
            reasons.append(f"CLEARANCE_VIOLATION: {sname} 法向离桌 {t_clr*1000:.1f}mm < {tip_z_min*1000:.1f}mm")

    cam_clr = _signed_plane_dist(data.site("wrist_camera_site").xpos)
    plane_clearances_m.append(cam_clr)
    if cam_clr < params.min_camera_table_clearance_m:
        reasons.append(
            f"CLEARANCE_VIOLATION: wrist_camera 法向离桌 {cam_clr*1000:.1f}mm < {params.min_camera_table_clearance_m*1000:.1f}mm"
        )

    # 全模型真实几何距离查询（覆盖正间隙与负穿透！）
    geom_dists = compute_whole_model_min_distances(model, data, distmax_m=0.25)
    td_m = geom_dists["min_table_geom_dist_m"]
    sd_m = geom_dists["min_self_geom_dist_m"]

    if td_m < params.table_contact_margin_m:
        kind = "穿透" if td_m < 0.0 else "正间隙不足"
        reasons.append(
            f"TABLE_COLLISION: {geom_dists['min_table_pair']} {kind} "
            f"(geom_dist={td_m*1000:.2f}mm < {params.table_contact_margin_m*1000:.2f}mm)"
        )
    if sd_m < params.self_contact_margin_m:
        kind = "穿透" if sd_m < 0.0 else "正间隙不足"
        reasons.append(
            f"SELF_COLLISION: {geom_dists['min_self_pair']} {kind} "
            f"(geom_dist={sd_m*1000:.2f}mm < {params.self_contact_margin_m*1000:.2f}mm)"
        )

    metrics = {
        "min_site_plane_clearance_mm": round(min(plane_clearances_m) * 1000.0, 2) if plane_clearances_m else 0.0,
        "min_table_geom_dist_mm": round(td_m * 1000.0, 3),
        "min_self_geom_dist_mm": round(sd_m * 1000.0, 3),
    }
    return len(reasons) == 0, reasons, metrics


def _validate_transition_with_backend(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    motion_backend: BaseMotionBackend,
    q_start_rad: np.ndarray,
    q_end_rad: np.ndarray,
    from_id: str,
    to_id: str,
    safety_cfg: Dict[str, Any],
    table_z_m: float,
    params: DryRunSafetyParams,
    *,
    capped_speed: float,
    table_plane_normal: Sequence[float],
    table_plane_point_m: Optional[Sequence[float]],
) -> Dict[str, Any]:
    """用上位机同源 7 段 S 曲线生成过渡采样，并对每一点做全模型几何距离与净空预检。"""
    max_single_step_deg = float(safety_cfg["real_robot_safety"]["max_single_step_deg"])
    eff_step_deg = min(float(params.transition_step_deg), HARD_MAX_SAMPLING_STEP_DEG)
    seg_plan = motion_backend.plan_segment(
        from_id,
        to_id,
        np.rad2deg(q_start_rad),
        np.rad2deg(q_end_rad),
        speed=capped_speed,
        max_single_step_deg=max_single_step_deg,
        sampling_step_deg=eff_step_deg,
    )

    min_site_clr = 1e9
    min_table_geom = 1e9
    min_self_geom = 1e9
    bad_reasons: List[str] = []
    checked = 0

    for k, q_mid in enumerate(seg_plan.sample_points_rad, start=1):
        ok, reasons, d_metrics = check_mujoco_state_safety(
            model,
            data,
            q_mid,
            safety_cfg,
            table_z_m,
            params,
            table_plane_normal=table_plane_normal,
            table_plane_point_m=table_plane_point_m,
        )
        checked = k
        min_site_clr = min(min_site_clr, d_metrics["min_site_plane_clearance_mm"])
        min_table_geom = min(min_table_geom, d_metrics["min_table_geom_dist_mm"])
        min_self_geom = min(min_self_geom, d_metrics["min_self_geom_dist_mm"])
        if not ok:
            bad_reasons.append(f"sample {k}/{len(seg_plan.sample_points_rad)}: {'; '.join(reasons[:2])}")
            break

    rec = seg_plan.to_spec_dict()
    rec.update(
        {
            "samples_checked": checked,
            "safe": len(bad_reasons) == 0,
            "min_clearance_mm": round(min_site_clr, 2) if min_site_clr < 1e8 else None,
            "min_table_geom_dist_mm": round(min_table_geom, 3) if min_table_geom < 1e8 else None,
            "min_self_geom_dist_mm": round(min_self_geom, 3) if min_self_geom < 1e8 else None,
            "rejection_reasons": bad_reasons,
        }
    )
    return rec


def run_mujoco_capture_dry_run(
    candidates: Sequence[CandidateViewpoint],
    camera_profile: CameraProfile,
    *,
    table_z_m: float,
    table_plane_normal: Sequence[float] = (0.0, 0.0, 1.0),
    table_plane_point_m: Optional[Sequence[float]] = None,
    safety_yaml_path: str | Path = SAFETY_YAML_PATH,
    allow_non_authoritative_for_test: bool = False,
    params: DryRunSafetyParams = DryRunSafetyParams(),
    motion_backend: Optional[BaseMotionBackend] = None,
) -> DryRunPlanResult:
    """
    执行完整 M2.1 MuJoCo 安全预演（权威限位 + 倾斜桌面 + 全模型几何距离 + FK 视场 + 上位机 S 曲线过渡）。
    """
    safety_cfg, safety_sha = load_authoritative_safety_limits(
        safety_yaml_path, allow_non_authoritative_for_test=allow_non_authoritative_for_test
    )
    mjcf_path = get_official_alicia_mjcf_path()
    mjcf_sha = hashlib.sha256(mjcf_path.read_bytes()).hexdigest()

    n_vec = np.asarray(table_plane_normal, dtype=np.float64).ravel()[:3]
    n_vec = n_vec / max(1e-12, float(np.linalg.norm(n_vec)))
    if n_vec[2] < 0.0:
        n_vec = -n_vec
    p0 = (
        np.asarray(table_plane_point_m, dtype=np.float64).ravel()[:3]
        if table_plane_point_m is not None
        else np.array([0.22, 0.0, float(table_z_m)], dtype=np.float64)
    )

    backend = motion_backend or StudioSCurveDryRunBackend()
    capped_speed_param = min(float(params.max_auto_speed_param), float(safety_cfg["real_robot_safety"]["max_speed"]))
    max_single_step_deg = float(safety_cfg["real_robot_safety"]["max_single_step_deg"])
    interp_spec = (
        backend.get_interpolation_metadata(capped_speed_param, max_single_step_deg, params.transition_step_deg)
        if isinstance(backend, StudioSCurveDryRunBackend)
        else {"backend_name": backend.BACKEND_NAME}
    )
    gripper_state = {"left_finger_m": GRIPPER_NEUTRAL_OPEN_M, "right_finger_m": GRIPPER_NEUTRAL_OPEN_M}

    model, data = build_m2_collision_model(
        table_z_m,
        camera_profile,
        table_plane_normal=n_vec,
        table_plane_point_m=p0,
    )

    soft_min_rad = np.deg2rad(np.asarray(safety_cfg["joints"]["soft_min_deg"], dtype=np.float64))
    soft_max_rad = np.deg2rad(np.asarray(safety_cfg["joints"]["soft_max_deg"], dtype=np.float64))
    park_deg = np.asarray(safety_cfg["real_robot_safety"]["safe_park_joints_deg"], dtype=np.float64)
    park_rad = np.deg2rad(park_deg)

    park_ok, park_reasons, _ = check_mujoco_state_safety(
        model,
        data,
        park_rad,
        safety_cfg,
        table_z_m,
        params,
        table_plane_normal=n_vec,
        table_plane_point_m=p0,
    )
    if not park_ok:
        return DryRunPlanResult(
            plan_executable=False,
            safety_limits_path=str(safety_yaml_path),
            safety_limits_sha256=safety_sha,
            mjcf_path=str(mjcf_path),
            mjcf_sha256=mjcf_sha,
            table_z_m=table_z_m,
            table_plane_normal=(float(n_vec[0]), float(n_vec[1]), float(n_vec[2])),
            table_plane_point_m=(float(p0[0]), float(p0[1]), float(p0[2])),
            gripper_state=gripper_state,
            interpolation_spec=interp_spec,
            failure_reason=f"安全停泊起点在当前桌面平面下不安全: {park_reasons}",
        )

    view_records: Dict[str, Dict[str, Any]] = {}
    accepted_q_map: Dict[str, np.ndarray] = {}
    last_good_deg: Optional[List[float]] = None

    # 1. 逐候选视角 5-DoF 相机光轴 IK + 全模型几何距离 + 实际 FK 视场边距/夹爪遮挡检查
    for vp in candidates:
        seeds = [last_good_deg] if last_good_deg is not None else [park_deg.tolist()]
        ik_ok, q_sol_rad, pos_err_mm, rot_err_deg = solve_camera_lookat_5dof_ik(
            model,
            data,
            vp.cam_pos_base_m,
            vp.T_base_cam_cv[:3, 2],
            soft_min_rad,
            soft_max_rad,
            seeds_deg=seeds,
            pos_tol_m=params.ik_pos_tol_m,
            aim_tol_deg=params.ik_rot_tol_deg,
        )

        rec = vp.to_metadata_dict()
        rec["T_base_cam_cv_desired"] = rec["T_base_cam_cv"]
        rec["ik_mode"] = "camera_lookat_5dof"
        rec["ik_converged"] = bool(ik_ok)
        rec["ik_pos_err_mm"] = pos_err_mm
        rec["ik_rot_err_deg"] = rot_err_deg
        rec["joints_deg"] = [round(float(x), 3) for x in np.rad2deg(q_sol_rad)]

        reasons: List[str] = []
        if not ik_ok:
            reasons.append(
                f"IK_UNREACHABLE: 相机位置残差 {pos_err_mm:.2f}mm (限 {params.ik_pos_tol_m*1000:.1f}mm), "
                f"光轴瞄准残差 {rot_err_deg:.2f}° (限 {params.ik_rot_tol_deg:.1f}°)"
            )

        state_ok, state_reasons, d_metrics = check_mujoco_state_safety(
            model,
            data,
            q_sol_rad,
            safety_cfg,
            table_z_m,
            params,
            table_plane_normal=n_vec,
            table_plane_point_m=p0,
        )
        reasons.extend(state_reasons)
        rec["min_clearance_mm"] = d_metrics["min_site_plane_clearance_mm"]
        rec["min_table_geom_dist_mm"] = d_metrics["min_table_geom_dist_mm"]
        rec["min_self_geom_dist_mm"] = d_metrics["min_self_geom_dist_mm"]

        # 在实际 MuJoCo FK 姿态下计算真实 T_base_cam_cv_fk 与视场覆盖/遮挡检查
        _set_arm_qpos_rad(model, data, q_sol_rad)
        T_fk_l6 = get_link6_pose(data)
        rec["T_base_link6_fk"] = [[round(float(v), 6) for v in row] for row in T_fk_l6]
        vis_ok = True
        if camera_profile.extrinsics is not None and camera_profile.extrinsics.mount_mode == "eye_in_hand":
            T_fk_cam_cv = T_fk_l6 @ camera_profile.extrinsics.T_parent_cam_cv
            rec["T_base_cam_cv_fk"] = [[round(float(v), 6) for v in row] for row in T_fk_cam_cv]
            if ik_ok:
                vis_metrics = evaluate_fk_target_visibility(
                    T_fk_cam_cv,
                    camera_profile,
                    vp.target_xyz_m,
                    data,
                    target_box_size_m=params.target_box_size_m,
                    min_border_margin_px=params.min_target_border_margin_px,
                    min_bbox_area_ratio=params.min_target_bbox_area_ratio,
                )
                rec["visibility_metrics"] = vis_metrics
                vis_ok = bool(vis_metrics["visible_ok"])
                if not vis_ok:
                    reasons.extend(vis_metrics["reasons"])

        if ik_ok and state_ok and vis_ok:
            rec["status"] = "accepted"
            rec["rejection_reasons"] = []
            accepted_q_map[vp.view_id] = q_sol_rad.copy()
            last_good_deg = rec["joints_deg"]
        else:
            rec["status"] = "rejected"
            rec["rejection_reasons"] = reasons
        view_records[vp.view_id] = rec

    # 2. 按最小关节行程排序，并用上位机同源 7 段 S 曲线逐段检查过渡与连续性
    remaining_ids = list(accepted_q_map.keys())
    ordered_ids: List[str] = []
    cur_q = park_rad.copy()
    while remaining_ids:
        best_id = min(remaining_ids, key=lambda vid: float(np.linalg.norm(accepted_q_map[vid] - cur_q)))
        ordered_ids.append(best_id)
        cur_q = accepted_q_map[best_id]
        remaining_ids.remove(best_id)

    final_transitions: List[Dict[str, Any]] = []
    while True:
        final_transitions = []
        if not ordered_ids:
            break

        culprit_vid: Optional[str] = None
        culprit_reason = ""
        waypoints: List[Tuple[str, np.ndarray]] = [("safe_park_start", park_rad)]
        waypoints.extend((vid, accepted_q_map[vid]) for vid in ordered_ids)
        waypoints.append(("safe_park_end", park_rad))

        for (id_a, q_a), (id_b, q_b) in zip(waypoints[:-1], waypoints[1:]):
            tr = _validate_transition_with_backend(
                model,
                data,
                backend,
                q_a,
                q_b,
                id_a,
                id_b,
                safety_cfg,
                table_z_m,
                params,
                capped_speed=capped_speed_param,
                table_plane_normal=n_vec,
                table_plane_point_m=p0,
            )
            final_transitions.append(tr)
            if not tr["safe"]:
                culprit_vid = id_b if id_b in accepted_q_map else id_a
                culprit_reason = f"TRANSITION_COLLISION ({id_a} -> {id_b}): {'; '.join(tr['rejection_reasons'])}"
                break

        if culprit_vid is None:
            break

        ordered_ids.remove(culprit_vid)
        view_records[culprit_vid]["status"] = "rejected"
        view_records[culprit_vid]["rejection_reasons"].append(culprit_reason)

    ordered_records = [view_records[vp.view_id] for vp in candidates]
    accepted_count = len(ordered_ids)
    rejected_count = len(ordered_records) - accepted_count
    reason_counts: Dict[str, int] = {}
    for rec in ordered_records:
        if rec["status"] == "rejected":
            for r in rec["rejection_reasons"]:
                code = r.split(":", 1)[0].split(" ", 1)[0].strip()
                reason_counts[code] = reason_counts.get(code, 0) + 1

    all_transitions_safe = bool(final_transitions) and all(t["safe"] for t in final_transitions)
    total_move_s = sum(float(t.get("duration_s", 0.0)) for t in final_transitions)
    est_duration_s = total_move_s + accepted_count * params.settle_time_per_view_s

    min_tour_table_dist = min(
        [t["min_table_geom_dist_mm"] for t in final_transitions if t.get("min_table_geom_dist_mm") is not None],
        default=None,
    )
    min_tour_self_dist = min(
        [t["min_self_geom_dist_mm"] for t in final_transitions if t.get("min_self_geom_dist_mm") is not None],
        default=None,
    )
    max_tour_sample_step = max(
        [t["max_actual_sample_step_deg"] for t in final_transitions if t.get("max_actual_sample_step_deg") is not None],
        default=None,
    )

    failure_reason = ""
    if accepted_count < params.min_accepted_views:
        failure_reason = f"通过安全预演的视角数不足 ({accepted_count} < {params.min_accepted_views})"
    elif not all_transitions_safe:
        failure_reason = "未能找到全段无碰撞的视角间过渡轨迹"

    plan_executable = (accepted_count >= params.min_accepted_views) and all_transitions_safe

    summary = {
        "total_candidates": len(ordered_records),
        "accepted_count": accepted_count,
        "rejected_count": rejected_count,
        "min_required_views": params.min_accepted_views,
        "rejection_reason_counts": reason_counts,
        "transitions_checked": len(final_transitions),
        "all_transitions_safe": all_transitions_safe,
        "table_contact_margin_mm": round(params.table_contact_margin_m * 1000.0, 3),
        "self_contact_margin_mm": round(params.self_contact_margin_m * 1000.0, 3),
        "min_table_geom_dist_mm": min_tour_table_dist,
        "min_self_geom_dist_mm": min_tour_self_dist,
        "max_actual_sample_step_deg": max_tour_sample_step,
        "capped_auto_speed_param": round(capped_speed_param, 2),
        "capped_auto_v_max_rad_s": interp_spec.get("v_max_rad_s"),
        "capped_auto_v_max_deg_s": interp_spec.get("v_max_deg_s"),
        "estimated_duration_s": round(est_duration_s, 2),
        "duration_model": "studio_7seg_scurve_planning_estimate",
        "accepted_tour_order": ordered_ids,
        "failure_reason": failure_reason,
    }

    return DryRunPlanResult(
        plan_executable=plan_executable,
        safety_limits_path=str(safety_yaml_path),
        safety_limits_sha256=safety_sha,
        mjcf_path=str(mjcf_path),
        mjcf_sha256=mjcf_sha,
        table_z_m=table_z_m,
        table_plane_normal=(float(n_vec[0]), float(n_vec[1]), float(n_vec[2])),
        table_plane_point_m=(float(p0[0]), float(p0[1]), float(p0[2])),
        gripper_state=gripper_state,
        interpolation_spec=interp_spec,
        viewpoints=ordered_records,
        accepted_order_ids=ordered_ids,
        transitions=final_transitions,
        planning_summary=summary,
        failure_reason=failure_reason,
    )
