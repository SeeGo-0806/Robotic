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
import synriard

from robot_core import alicia_scene
from robot_core.alicia_scene import DEFAULT_OBJECTS, ARM_JOINT_SPECS

CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")


def load_sim2real_calibration() -> Dict:
    return alicia_scene.load_sim2real_calibration(CALIB_YAML_PATH)


def get_official_mjcf_path() -> Path:
    return Path(synriard.__file__).parent / "mjcf" / "Alicia_M_v1_2" / "Alicia_M_v1_2_follower.xml"


def build_workbench_model() -> Tuple[mujoco.MjModel, mujoco.MjData]:
    """
    基于官方 Alicia_M_v1_2_follower.xml + Sim-to-Real YAML 组装高保真物理抓取工作台场景。
    """
    return alicia_scene.build_workbench_model(get_official_mjcf_path(), load_sim2real_calibration())
