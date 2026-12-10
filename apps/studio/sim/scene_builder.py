"""
scene_builder.py — V3 基于官方 Alicia_M_v1_2_follower.xml 构建高真实度物理抓取工作台

V3 核心物理升级（彻底解决无法稳定抓取物体的问题）：
    1. 解除官方 MJCF 中隐藏的 `actuatorfrcrange="-5 5"` 5N 力矩枷锁，使机械臂抗重力跟踪与夹爪夹持力真实生效！
    2. 遵循 MuJoCo 资产规范，分离 Link7 / Link8 视觉网格 (group=2, contype=0, density=0) 与碰撞几何 (group=3)：
       - 原始 STL 是凹面锥形爪，MuJoCo 自动凸包会产生斜楔面把方块挤飞；
       - 改为严格贴合双指内侧平面 (z_local=0) 的「平直高摩擦硅胶电子皮肤指垫碰撞盒」+「指身后段碰撞盒」，
         并叠加直观的青色电子皮肤视觉贴片，实现真实平面多点高摩擦抓取！
    3. 物理求解器开启椭圆摩擦锥 + `impratio=10` + `noslip_iterations=5`，稳定抓起并抬升红方块、蓝圆柱与绿长方体。
    4. 在 link6 上增加语义站点 `grasp_center` (pos=[0,0,0.122]) 及双指尖站点 `left_tip_site` / `right_tip_site`，
       让视觉点选、IK 对齐和防撞桌安全检测精确到毫米级！
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Tuple

import mujoco
import numpy as np
import synriard
import yaml


CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")

DEFAULT_OBJECTS = {
    "red_cube": [0.28, 0.00, 0.0205],
    "blue_cylinder": [0.26, 0.12, 0.0305],
    "green_block": [0.26, -0.12, 0.0230],
}

ARM_JOINT_SPECS = [
    # (joint_name, kp, kv, max_force_Nm) — 充足刚度+临界阻尼，消除重力下垂并让 MoveL 严格跟踪直线！
    ("joint1", 240.0, 24.0, 45.0),
    ("joint2", 420.0, 38.0, 70.0),
    ("joint3", 360.0, 34.0, 60.0),
    ("joint4", 180.0, 18.0, 32.0),
    ("joint5", 160.0, 16.0, 28.0),
    ("joint6", 120.0, 12.0, 20.0),
]


def load_sim2real_calibration() -> Dict:
    """加载 Sim-to-Real 工作台标定配置（缺失时返回默认标准参数）"""
    default_cfg = {
        "workbench": {
            "table_z_offset_m": 0.0,
            "table_size_xy": [1.10, 0.90],
            "table_center_xy": [0.22, 0.0],
        },
        "work_zone": {
            "x_min": 0.12,
            "x_max": 0.48,
            "y_min": -0.24,
            "y_max": 0.24,
            "grid_step_m": 0.05,
        },
        "calibration_anchors": {
            "P1_front_right": [0.15, -0.20, 0.0],
            "P2_far_right": [0.45, -0.20, 0.0],
            "P3_far_left": [0.45, 0.20, 0.0],
            "P4_front_left": [0.15, 0.20, 0.0],
        },
    }
    if CALIB_YAML_PATH.exists():
        try:
            loaded = yaml.safe_load(CALIB_YAML_PATH.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                default_cfg.update(loaded)
        except Exception as exc:
            print(f"[scene_builder] 读取标定配置失败，使用默认值: {exc}")
    return default_cfg


def get_official_mjcf_path() -> Path:
    return Path(synriard.__file__).parent / "mjcf" / "Alicia_M_v1_2" / "Alicia_M_v1_2_follower.xml"


def build_workbench_model() -> Tuple[mujoco.MjModel, mujoco.MjData]:
    """
    基于官方 Alicia_M_v1_2_follower.xml + Sim-to-Real YAML 组装高保真物理抓取工作台场景。
    """
    cfg = load_sim2real_calibration()
    tz = float(cfg["workbench"].get("table_z_offset_m", 0.0))
    wz = cfg["work_zone"]
    x_min, x_max = float(wz["x_min"]), float(wz["x_max"])
    y_min, y_max = float(wz["y_min"]), float(wz["y_max"])
    grid_step = float(wz.get("grid_step_m", 0.05))

    xml_path = get_official_mjcf_path()
    spec = mujoco.MjSpec.from_file(str(xml_path))

    # --- 1. 物理求解器：抗打滑椭圆摩擦锥 + 高 impratio + noslip 迭代 ---
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.noslip_iterations = 5
    spec.option.iterations = 60
    spec.option.gravity = [0.0, 0.0, -9.81]

    spec.visual.global_.offwidth = 640
    spec.visual.global_.offheight = 480

    # --- 2. 机械臂 6 关节 + 双指伺服执行器（解除官方 XML 5N 限制！） ---
    for jname, kp, kv, max_force in ARM_JOINT_SPECS:
        j = spec.joint(jname)
        j.damping[0] = 2.0
        j.armature = 0.04
        j.actfrclimited = mujoco.mjtLimited.mjLIMITED_FALSE
        j.actfrcrange = [-max_force, max_force]

        act = spec.add_actuator(name=f"act_{jname}")
        act.target = jname
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.dyntype = mujoco.mjtDyn.mjDYN_NONE
        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        act.gainprm[0] = kp
        act.biasprm[1] = -kp
        act.biasprm[2] = -kv
        act.ctrllimited = True
        act.ctrlrange = list(j.range)
        act.forcelimited = True
        act.forcerange = [-max_force, max_force]

    for fname in ("left_finger", "right_finger"):
        j = spec.joint(fname)
        j.damping[0] = 2.0
        j.armature = 0.015
        j.actfrclimited = mujoco.mjtLimited.mjLIMITED_FALSE
        j.actfrcrange = [-30.0, 30.0]

        act = spec.add_actuator(name=f"act_{fname}")
        act.target = fname
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.dyntype = mujoco.mjtDyn.mjDYN_NONE
        act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
        act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        act.gainprm[0] = 750.0
        act.biasprm[1] = -750.0
        act.biasprm[2] = -38.0
        act.ctrllimited = True
        act.ctrlrange = list(j.range)
        act.forcelimited = True
        act.forcerange = [-28.0, 28.0]

    # --- 3. 机身配色 + 规范化视觉/碰撞分组 + 高摩擦平指垫抓取碰撞体 ---
    for body_name, rgba in [
        ("base_link", [0.18, 0.20, 0.24, 1.0]),
        ("link1", [0.22, 0.25, 0.30, 1.0]),
        ("link2", [0.88, 0.90, 0.93, 1.0]),
        ("link3", [0.22, 0.25, 0.30, 1.0]),
        ("link4", [0.88, 0.90, 0.93, 1.0]),
        ("link5", [0.22, 0.25, 0.30, 1.0]),
        ("link6", [0.25, 0.28, 0.34, 1.0]),
        ("link7", [0.16, 0.18, 0.22, 1.0]),
        ("link8", [0.16, 0.18, 0.22, 1.0]),
    ]:
        b = spec.body(body_name)
        for idx, g in enumerate(b.geoms):
            if body_name in ("link7", "link8"):
                # 彻底关闭原始凹面 STL 的凸包碰撞（防止斜楔把物体挤飞），仅保留第 0 个作纯视觉网格 (group=2)
                g.contype = 0
                g.conaffinity = 0
                g.density = 0.0
                g.mass = 0.0
                if idx == 0:
                    g.group = 2
                    g.rgba = rgba
                else:
                    # 隐藏官方 XML 中重复的第二个 STL 网格，防止双层渲染叠加
                    g.group = 5
                    g.rgba = [0.2, 0.2, 0.2, 0.3]
            else:
                g.rgba = rgba
                if g.contype == 0 and g.conaffinity == 0:
                    g.group = 2
                    g.density = 0.0
                else:
                    # 连杆物理碰撞网格放到 group=3（默认隐藏，在 MuJoCo 按数字键 3 可透明检视）
                    g.group = 3
                    g.rgba = [0.20, 0.75, 0.35, 0.45]

    # 为左指 (link7: X∈[-0.06, 0], 内侧面 z=0) 与右指 (link8: X∈[0, +0.06], 内侧面 z=0) 添加精准平直高摩擦硅胶指垫！
    for bname, sign_x, side in [("link7", -1.0, "left"), ("link8", +1.0, "right")]:
        fb = spec.body(bname)
        # (a) 内侧硅胶压触指垫碰撞盒（group=3，高摩擦平面，严格贴合 z_local=0，长 38mm × 宽 22mm × 厚 7mm）
        fb.add_geom(
            name=f"{side}_finger_pad_col",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sign_x * 0.020, 0.0, -0.0035],
            size=[0.019, 0.011, 0.0035],
            group=3,
            contype=1,
            conaffinity=1,
            condim=4,
            friction=[1.8, 0.03, 0.005],
            solref=[0.004, 1.0],
            solimp=[0.95, 0.995, 0.001, 0.5, 2.0],
            mass=0.0,
            density=0.0,
            rgba=[0.90, 0.80, 0.15, 0.55],
        )
        # (b) 指身后段结构碰撞盒（退后至 z_local=-0.016，保证指背不会穿桌/穿物体，同时不干扰内侧平面抓握）
        fb.add_geom(
            name=f"{side}_finger_body_col",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sign_x * 0.044, 0.0, -0.0155],
            size=[0.015, 0.016, 0.012],
            group=3,
            contype=1,
            conaffinity=1,
            condim=3,
            friction=[0.8, 0.01, 0.002],
            solref=[0.005, 1.0],
            solimp=[0.92, 0.98, 0.001, 0.5, 2.0],
            mass=0.0,
            density=0.0,
            rgba=[0.95, 0.55, 0.15, 0.45],
        )
        # (c) 视觉电子皮肤防滑垫片（group=2，青蓝色薄片，肉眼直观看到压触感应面所在！）
        fb.add_geom(
            name=f"{side}_finger_pad_vis",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sign_x * 0.020, 0.0, -0.0012],
            size=[0.0185, 0.0102, 0.0012],
            group=2,
            contype=0,
            conaffinity=0,
            density=0.0,
            mass=0.0,
            rgba=[0.09, 0.58, 0.65, 1.0],
        )
        # (d) 指尖最前端监测站点（用于防撞桌 Z-floor 安全护栏实时检测）
        fb.add_site(
            name=f"{side}_tip_site",
            pos=[sign_x * 0.001, 0.0, -0.002],
            size=[0.003],
            group=4,
            rgba=[0.15, 0.80, 0.85, 0.40],
        )

    # 在 link6 上添加「双指夹持中心」语义站点 grasp_center (z_in_6 = 0.122m，正好位于两指硅胶垫几何中心！)
    link6_body = spec.body("link6")
    link6_body.add_site(
        name="grasp_center",
        pos=[0.0, 0.0, 0.122],
        size=[0.005],
        group=4,
        rgba=[0.95, 0.25, 0.25, 0.40],
    )

    # --- 4. 工作台 + 真实 5cm/10cm 厘米网格 + base_link 红X/绿Y/蓝Z 坐标轴 + P1~P4 标定锚点 ---
    floor_geom = spec.geom("floor")
    if floor_geom is not None:
        floor_geom.pos = [0.0, 0.0, tz - 0.75]
        floor_geom.rgba = [0.20, 0.23, 0.27, 1.0]

    t_cx, t_cy = cfg["workbench"]["table_center_xy"]
    t_sx, t_sy = cfg["workbench"]["table_size_xy"]
    table = spec.worldbody.add_body(name="workbench", pos=[0.0, 0.0, tz])
    table.add_geom(
        name="workbench_top",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[t_cx, t_cy, -0.02],
        size=[t_sx * 0.5, t_sy * 0.5, 0.02],
        rgba=[0.78, 0.74, 0.67, 1.0],
        condim=4,
        friction=[1.0, 0.015, 0.002],
        solref=[0.004, 1.0],
        solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
    )
    mat_cx = 0.5 * (x_min + x_max)
    mat_cy = 0.5 * (y_min + y_max)
    mat_hx = 0.5 * (x_max - x_min)
    mat_hy = 0.5 * (y_max - y_min)
    table.add_geom(
        name="work_mat",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[mat_cx, mat_cy, 0.0004],
        size=[mat_hx, mat_hy, 0.0004],
        rgba=[0.16, 0.21, 0.26, 1.0],
        contype=0,
        conaffinity=0,
    )

    xs = np.arange(np.ceil(x_min / grid_step) * grid_step, x_max + 1e-6, grid_step)
    ys = np.arange(np.ceil(y_min / grid_step) * grid_step, y_max + 1e-6, grid_step)
    for xv in xs:
        is_major = abs((xv * 100.0) % 10.0) < 0.5 or abs((xv * 100.0) % 10.0 - 10.0) < 0.5
        table.add_geom(
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[float(xv), mat_cy, 0.0009],
            size=[0.0012 if is_major else 0.0006, mat_hy, 0.0002],
            rgba=[0.52, 0.60, 0.68, 0.85] if is_major else [0.32, 0.39, 0.46, 0.65],
            contype=0,
            conaffinity=0,
        )
    for yv in ys:
        is_major = abs((yv * 100.0) % 10.0) < 0.5 or abs((yv * 100.0) % 10.0 - 10.0) < 0.5
        table.add_geom(
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[mat_cx, float(yv), 0.0009],
            size=[mat_hx, 0.0012 if is_major else 0.0006, 0.0002],
            rgba=[0.52, 0.60, 0.68, 0.85] if is_major else [0.32, 0.39, 0.46, 0.65],
            contype=0,
            conaffinity=0,
        )

    axis_len = 0.18
    table.add_geom(
        name="axis_x", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.0, 0.0, 0.003, axis_len, 0.0, 0.003], size=[0.003],
        rgba=[0.95, 0.25, 0.25, 0.95], contype=0, conaffinity=0,
    )
    table.add_geom(
        name="axis_y", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.0, 0.0, 0.003, 0.0, axis_len, 0.003], size=[0.003],
        rgba=[0.25, 0.92, 0.35, 0.95], contype=0, conaffinity=0,
    )
    table.add_geom(
        name="axis_z", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        fromto=[0.0, 0.0, 0.003, 0.0, 0.0, axis_len], size=[0.003],
        rgba=[0.28, 0.58, 0.98, 0.95], contype=0, conaffinity=0,
    )

    for aname, apos in cfg.get("calibration_anchors", {}).items():
        table.add_geom(
            name=f"anchor_{aname}",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[float(apos[0]), float(apos[1]), 0.0014],
            size=[0.008, 0.0008],
            rgba=[0.98, 0.78, 0.18, 0.95],
            contype=0,
            conaffinity=0,
        )

    for lx in (t_cx - t_sx * 0.44, t_cx + t_sx * 0.44):
        for ly in (t_cy - t_sy * 0.42, t_cy + t_sy * 0.42):
            table.add_geom(
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[lx, ly, -0.39],
                size=[0.025, 0.025, 0.35],
                rgba=[0.28, 0.30, 0.34, 1.0],
                contype=0,
                conaffinity=0,
            )

    spec.worldbody.add_light(
        name="key_light", pos=[0.8, -0.6, 1.5], dir=[-0.4, 0.3, -1.0],
        diffuse=[0.85, 0.85, 0.82], specular=[0.25, 0.25, 0.25], castshadow=True,
    )
    spec.worldbody.add_light(
        name="fill_light", pos=[-0.6, 0.8, 1.2], dir=[0.4, -0.4, -1.0],
        diffuse=[0.45, 0.48, 0.55], specular=[0.05, 0.05, 0.05], castshadow=False,
    )

    # --- 5. 工作台上的 3 个高摩擦可稳定抓取物理物体 ---
    obj_friction = [1.4, 0.03, 0.005]
    obj_solref = [0.005, 1.0]
    obj_solimp = [0.95, 0.995, 0.001, 0.5, 2.0]

    b_cube = spec.worldbody.add_body(
        name="red_cube", pos=[DEFAULT_OBJECTS["red_cube"][0], DEFAULT_OBJECTS["red_cube"][1], tz + 0.0205]
    )
    b_cube.add_freejoint(name="red_cube_free")
    b_cube.add_geom(
        name="red_cube_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.020, 0.020, 0.020],
        rgba=[0.88, 0.25, 0.23, 1.0], mass=0.055, condim=4,
        friction=obj_friction, solref=obj_solref, solimp=obj_solimp,
    )

    b_cyl = spec.worldbody.add_body(
        name="blue_cylinder", pos=[DEFAULT_OBJECTS["blue_cylinder"][0], DEFAULT_OBJECTS["blue_cylinder"][1], tz + 0.0305]
    )
    b_cyl.add_freejoint(name="blue_cylinder_free")
    b_cyl.add_geom(
        name="blue_cylinder_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.017, 0.030],
        rgba=[0.22, 0.54, 0.90, 1.0], mass=0.065, condim=4,
        friction=obj_friction, solref=obj_solref, solimp=obj_solimp,
    )

    b_blk = spec.worldbody.add_body(
        name="green_block", pos=[DEFAULT_OBJECTS["green_block"][0], DEFAULT_OBJECTS["green_block"][1], tz + 0.0230]
    )
    b_blk.add_freejoint(name="green_block_free")
    b_blk.add_geom(
        name="green_block_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.016, 0.016, 0.0225],
        rgba=[0.24, 0.76, 0.44, 1.0], mass=0.048, condim=4,
        friction=obj_friction, solref=obj_solref, solimp=obj_solimp,
    )

    # --- 6. 可拖拽绿色 IK 目标球 (`ik_target`，半径 21mm 更易点中，实时绿/黄/红变色反馈) + 点击画面预览标点 ---
    ik_body = spec.worldbody.add_body(name="ik_target", pos=[0.28, 0.0, tz + 0.22], mocap=True)
    ik_body.add_geom(
        name="ik_target_geom", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.021],
        rgba=[0.15, 0.96, 0.42, 0.60], contype=0, conaffinity=0,
    )

    pick_body = spec.worldbody.add_body(name="pick_marker", pos=[0.28, 0.0, tz - 0.50], mocap=True)
    pick_body.add_geom(
        name="pick_marker_geom", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.011],
        rgba=[0.0, 0.92, 1.0, 0.85], contype=0, conaffinity=0,
    )

    # 24 个青色半透明 3D 轨迹预览点（MoveL 直线 / Arch 门型 / MoveJ 同步轨迹实时可视化，默认藏于桌下）
    for ti in range(24):
        tb = spec.worldbody.add_body(name=f"traj_dot_{ti}", pos=[0.28, 0.0, tz - 1.0], mocap=True)
        tb.add_geom(
            name=f"traj_dot_{ti}_geom",
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.0045],
            rgba=[0.0, 0.92, 1.0, 0.78],
            contype=0,
            conaffinity=0,
        )

    # 16 个当前激活工作区 3D 高亮围栏点（切换多工作区时实时移动显示安全作业区）
    for wi in range(16):
        wb = spec.worldbody.add_body(name=f"ws_dot_{wi}", pos=[0.28, 0.0, tz - 1.2], mocap=True)
        wb.add_geom(
            name=f"ws_dot_{wi}_geom",
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=[0.0055 if wi % 4 == 0 else 0.0038],
            rgba=[0.98, 0.78, 0.15, 0.92] if wi % 4 == 0 else [0.18, 0.85, 0.98, 0.75],
            contype=0,
            conaffinity=0,
        )

    # --- 7. 双相机：腕部虚拟 D405 (`wrist_d405`) + 工作台全局俯视相机 (`table_overhead`) ---
    wc_cfg = cfg.get("wrist_camera", {})
    w_pos = [-0.055, 0.0, 0.075]
    w_xyaxes = [0.0, -1.0, 0.0, -0.96, 0.0, 0.28]
    try:
        raw_T = wc_cfg.get("T_link6_cam_cv")
        if raw_T is not None:
            T_cv = np.asarray(raw_T, dtype=np.float64)
            if T_cv.shape == (4, 4) and np.all(np.isfinite(T_cv)):
                w_pos = T_cv[:3, 3].tolist()
                # OpenCV (+X右, +Y下, +Z前) -> MuJoCo (+X右, +Y上, -Z前)
                x_ax = T_cv[:3, 0]
                y_ax = -T_cv[:3, 1]
                w_xyaxes = [float(x_ax[0]), float(x_ax[1]), float(x_ax[2]), float(y_ax[0]), float(y_ax[1]), float(y_ax[2])]
    except Exception:
        pass

    link6_body.add_geom(
        name="d405_housing", type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[w_pos[0], w_pos[1], w_pos[2] - 0.010], size=[0.012, 0.022, 0.012],
        rgba=[0.12, 0.14, 0.18, 1.0], group=2, contype=0, conaffinity=0, density=0.0, mass=0.0,
    )
    link6_body.add_camera(
        name="wrist_d405",
        pos=w_pos,
        xyaxes=w_xyaxes,
        fovy=58.0,
    )

    spec.worldbody.add_camera(
        name="table_overhead",
        pos=[0.50, mat_cy, tz + 0.65],
        xyaxes=[0.0, -1.0, 0.0, 0.9441, 0.0, -0.3296],
        fovy=48.0,
    )

    model = spec.compile()
    data = mujoco.MjData(model)

    # 舒适的俯视悬停姿态（腕部 D405 启动即正对桌面方块）
    init_q_deg = [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]
    for i, deg in enumerate(init_q_deg, 1):
        rad = float(np.deg2rad(deg))
        data.joint(f"joint{i}").qpos[0] = rad
        data.actuator(f"act_joint{i}").ctrl[0] = rad
    data.joint("left_finger").qpos[0] = 0.0
    data.joint("right_finger").qpos[0] = 0.0
    data.actuator("act_left_finger").ctrl[0] = 0.0
    data.actuator("act_right_finger").ctrl[0] = 0.0

    mujoco.mj_forward(model, data)
    mocap_id = model.body("ik_target").mocapid[0]
    data.mocap_pos[mocap_id] = data.site("grasp_center").xpos.copy()
    mujoco.mj_forward(model, data)

    return model, data
