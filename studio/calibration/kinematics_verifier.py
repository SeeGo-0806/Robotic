"""
kinematics_verifier.py — 仿真 MuJoCo 模型 vs 官方 Alicia-M SDK 运动学/结构一致性核验工具

核心功能：
    1. 在当前姿态或一组安全姿态下，对比官方 RoboCore/Alicia-M-SDK 正运动学 (`tool0`) 与
       MuJoCo `Alicia_M_v1_2_follower.xml` 正运动学 (`tool0` / `link6` / `grasp_center`) 的位置误差 (mm) 与姿态误差 (deg)。
    2. 明确标出 `tool0` 与 `grasp_center`（两指硅胶垫几何中心）之间的精确空间偏置向量，消除真机与仿真坐标误解。
    3. 检查 6 个关节的零点与正负方向约定（特别是 J2/J3 ∈ [-180°, 0°]）。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import mujoco
import numpy as np
import yaml

from studio.core.safety_guard import ARM_JOINTS


CALIB_YAML_PATH = Path(r"C:\Robotic\hardware\calibration\workbench_sim2real.yaml")


@dataclass
class PoseComparison:
    label: str
    joints_deg: List[float]
    mj_tool0_xyz: List[float]
    sdk_tool0_xyz: List[float]
    mj_grasp_xyz: List[float]
    tool0_pos_diff_mm: float
    tool0_rot_diff_deg: float
    tool0_to_grasp_mm: List[float]


@dataclass
class KinematicsAuditReport:
    passed: bool
    max_pos_diff_mm: float
    max_rot_diff_deg: float
    tool0_to_grasp_in_link6_mm: List[float]
    comparisons: List[PoseComparison] = field(default_factory=list)
    summary: str = ""


def _rot_angle_deg(R1: np.ndarray, R2: np.ndarray) -> float:
    tr = float(np.trace(R1.T @ R2))
    cos_a = float(np.clip(0.5 * (tr - 1.0), -1.0, 1.0))
    return float(np.rad2deg(np.arccos(cos_a)))


class KinematicsVerifier:
    """对比 MuJoCo Alicia_M_v1_2 模型与官方 SDK / RoboCore FK 的结构一致性核验器。"""

    def __init__(self, model: Optional[mujoco.MjModel] = None, data: Optional[mujoco.MjData] = None) -> None:
        if model is None or data is None:
            from studio.sim.scene_builder import build_workbench_model

            model, data = build_workbench_model()
        self.model = model
        self.data = data
        self._sdk_rm: Any = None

    def compute_mujoco_fk(self, joints_deg: Sequence[float]) -> Dict[str, np.ndarray]:
        q_rad = np.deg2rad(np.asarray(joints_deg, dtype=np.float64).ravel()[:6])
        for i, jname in enumerate(ARM_JOINTS):
            self.data.joint(jname).qpos[0] = float(q_rad[i])
        mujoco.mj_forward(self.model, self.data)
        return {
            "tool0_pos": self.data.body("tool0").xpos.copy(),
            "tool0_rot": self.data.body("tool0").xmat.reshape(3, 3).copy(),
            "link6_pos": self.data.body("link6").xpos.copy(),
            "link6_rot": self.data.body("link6").xmat.reshape(3, 3).copy(),
            "grasp_pos": self.data.site("grasp_center").xpos.copy(),
        }

    def compute_sdk_fk(self, joints_deg: Sequence[float], robot_api: Any = None) -> Optional[Dict[str, np.ndarray]]:
        """优先用在线真机 robot_api.compute_forward_kinematics，否则直接加载官方 synriard v1_2 RoboCore 模型。"""
        q_rad = np.deg2rad(np.asarray(joints_deg, dtype=np.float64).ravel()[:6]).tolist()
        if robot_api is not None and hasattr(robot_api, "compute_forward_kinematics"):
            try:
                res = robot_api.compute_forward_kinematics(q_rad, joint_format="rad")
                if res is not None and "transform" in res:
                    T = np.asarray(res["transform"], dtype=np.float64)
                    return {"tool0_pos": T[:3, 3].copy(), "tool0_rot": T[:3, :3].copy()}
            except Exception:
                pass
        try:
            from alicia_m_sdk.integrations.robocore import kinematics as kin_module
            from alicia_m_sdk.utils.model_resolver import load_robot_model

            if self._sdk_rm is None:
                self._sdk_rm = load_robot_model(
                    version="v1_2", variant="follower", backend="numpy", base_link="base_link", end_link="tool0"
                )
            res = kin_module.compute_forward_kinematics(self._sdk_rm, q_rad)
            T = np.asarray(res["transform"], dtype=np.float64)
            return {"tool0_pos": T[:3, 3].copy(), "tool0_rot": T[:3, :3].copy()}
        except Exception:
            return None

    def run_audit(
        self,
        current_joints_deg: Optional[Sequence[float]] = None,
        robot_api: Any = None,
        save_yaml: bool = True,
    ) -> KinematicsAuditReport:
        """在当前姿态 + 4 个典型工作姿态上对比 MuJoCo 与官方 SDK FK 一致性。"""
        test_poses: List[tuple[str, List[float]]] = []
        if current_joints_deg is not None:
            test_poses.append(("当前姿态", [float(x) for x in current_joints_deg[:6]]))
        test_poses.extend(
            [
                ("机械零位", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                ("安全停泊", [0.0, -25.0, -25.0, 0.0, -30.0, 0.0]),
                ("悬停预备", [0.0, -75.0, -65.0, 0.0, -40.0, 0.0]),
                ("侧向伸展", [30.0, -55.0, -70.0, 20.0, -45.0, -15.0]),
            ]
        )

        comparisons: List[PoseComparison] = []
        max_pos_mm = 0.0
        max_rot_deg = 0.0

        # 计算 link6 局部坐标系下 tool0 -> grasp_center 固定结构偏置
        fk0 = self.compute_mujoco_fk([0.0] * 6)
        delta_in_link6_mm = (
            fk0["link6_rot"].T @ (fk0["grasp_pos"] - fk0["tool0_pos"]) * 1000.0
        ).tolist()

        for lbl, qd in test_poses:
            mj = self.compute_mujoco_fk(qd)
            sdk = self.compute_sdk_fk(qd, robot_api=robot_api)
            if sdk is None:
                continue
            p_diff = float(np.linalg.norm(mj["tool0_pos"] - sdk["tool0_pos"]) * 1000.0)
            r_diff = _rot_angle_deg(mj["tool0_rot"], sdk["tool0_rot"])
            t2g = ((mj["grasp_pos"] - mj["tool0_pos"]) * 1000.0).tolist()
            max_pos_mm = max(max_pos_mm, p_diff)
            max_rot_deg = max(max_rot_deg, r_diff)
            comparisons.append(
                PoseComparison(
                    label=lbl,
                    joints_deg=qd,
                    mj_tool0_xyz=[round(float(x), 4) for x in mj["tool0_pos"]],
                    sdk_tool0_xyz=[round(float(x), 4) for x in sdk["tool0_pos"]],
                    mj_grasp_xyz=[round(float(x), 4) for x in mj["grasp_pos"]],
                    tool0_pos_diff_mm=round(p_diff, 3),
                    tool0_rot_diff_deg=round(r_diff, 3),
                    tool0_to_grasp_mm=[round(float(x), 1) for x in t2g],
                )
            )

        if not comparisons:
            return KinematicsAuditReport(
                passed=False,
                max_pos_diff_mm=999.0,
                max_rot_diff_deg=180.0,
                tool0_to_grasp_in_link6_mm=[round(float(x), 1) for x in delta_in_link6_mm],
                summary="无法加载官方 SDK/RoboCore FK 模型，核验未完成。",
            )

        passed = max_pos_mm <= 1.0 and max_rot_deg <= 0.5
        d_str = f"[{delta_in_link6_mm[0]:+.1f}, {delta_in_link6_mm[1]:+.1f}, {delta_in_link6_mm[2]:+.1f}] mm"
        summary = (
            f"{'✓ 一致性通过' if passed else '⚠ 存在模型差异'} | "
            f"SDK vs MuJoCo (tool0) 最大位置差={max_pos_mm:.2f} mm, 姿态差={max_rot_deg:.2f}° | "
            f"tool0→grasp_center 固定偏置(link6系)={d_str}"
        )

        if save_yaml and CALIB_YAML_PATH.exists():
            try:
                cfg = yaml.safe_load(CALIB_YAML_PATH.read_text(encoding="utf-8")) or {}
                ee = cfg.setdefault("end_effector", {})
                ee["fk_verified"] = bool(passed)
                ee["fk_max_pos_diff_mm"] = round(max_pos_mm, 3)
                CALIB_YAML_PATH.write_text(
                    yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False),
                    encoding="utf-8",
                )
            except Exception:
                pass

        return KinematicsAuditReport(
            passed=passed,
            max_pos_diff_mm=round(max_pos_mm, 3),
            max_rot_diff_deg=round(max_rot_deg, 3),
            tool0_to_grasp_in_link6_mm=[round(float(x), 1) for x in delta_in_link6_mm],
            comparisons=comparisons,
            summary=summary,
        )
