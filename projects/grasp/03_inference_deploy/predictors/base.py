"""
predictors.base — 独立可插拔 6-DoF 抓取姿态预测标准接口契约 (`BaseGraspPredictor` / `GraspPose6D`)

设计目标：
    1. **完整 6-DoF 统一表达**：所有预测器统一输出 `base_link` 下的 4×4 齐次矩阵 `T_base_grasp`
       （`grasp_center` 坐标系：+Z = 接近轴 Approach，+X = 双指闭合轴 Closing，+Y = Z × X）+ 开口宽度 + 评分；
    2. **同时兼容两阶段与端到端**：
       - 两阶段（默认）：吃进 `obs.detections`（来自 `BasePerceptionModel`）+ RGB-D -> 算出每个物体的抓取位姿；
       - 端到端（未来）：`requires_detections = False`，直接吃进 RGB-D 点云（如 GraspNet / AnyGrasp）输出 Top-K 6-DoF 候选；
    3. **开箱即用 + 零侵入扩展**：内置默认俯抓预测器 `mask_depth_topdown`，未来写新算法只需继承 `BaseGraspPredictor`
       并在配置里填入名称或 `module:ClassName` 即可热切换，控制台与运动执行层代码零改动！
"""

from __future__ import annotations

import copy
import importlib
import importlib.util
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Type

import numpy as np

from perception.base import DetectionResult


def make_grasp_pose_from_axes(
    position_m: Sequence[float],
    approach_axis: Sequence[float],
    closing_axis: Sequence[float],
) -> np.ndarray:
    """
    由抓取中心位置、接近方向 (+Z) 和闭合方向 (+X) 构造严格正交右手法则 (det=+1) 的 4x4 矩阵 `T_base_grasp`。

    适用于任何 6-DoF 预测器（例如由物体局部表面法向反方向作为 approach_axis，由最小宽度方向作为 closing_axis）：
        - 若 closing_axis 与 approach_axis 不完全垂直，自动施密特正交化投影到垂直平面。
    """
    z_vec = np.asarray(approach_axis, dtype=np.float64).ravel()[:3]
    z_norm = float(np.linalg.norm(z_vec))
    if z_norm < 1e-9:
        z_vec = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    else:
        z_vec = z_vec / z_norm

    x_raw = np.asarray(closing_axis, dtype=np.float64).ravel()[:3]
    # 去除沿 approach 方向的分量，保证 +X 严格正交于 +Z
    x_proj = x_raw - float(np.dot(x_raw, z_vec)) * z_vec
    x_norm = float(np.linalg.norm(x_proj))
    if x_norm < 1e-9:
        ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        if abs(float(np.dot(ref, z_vec))) > 0.9:
            ref = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        x_vec = np.cross(ref, z_vec)
        x_vec = x_vec / float(np.linalg.norm(x_vec))
    else:
        x_vec = x_proj / x_norm

    y_vec = np.cross(z_vec, x_vec)
    y_vec = y_vec / max(1e-12, float(np.linalg.norm(y_vec)))

    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = x_vec
    T[:3, 1] = y_vec
    T[:3, 2] = z_vec
    T[:3, 3] = np.asarray(position_m, dtype=np.float64).ravel()[:3]
    return T


@dataclass
class GraspObservation:
    """传递给抓取姿态预测器的标准化多模态场景观测包。"""

    rgb: np.ndarray                             # (H, W, 3) uint8 RGB
    depth_m: np.ndarray                         # (H, W) float32 对齐深度图 (meters)
    intrinsics: Dict[str, Any]                  # width, height, fx, fy, cx, cy
    T_base_link6: np.ndarray                    # (4, 4) 当前机械臂 link6 在 base_link 下位姿
    calib_ctx: Dict[str, Any]                   # T_link6_cam_cv, z_table_m, work_bounds, grasp_center_z_m
    geom_cfg: Dict[str, Any]                    # 部署几何参数配置
    detections: List[DetectionResult] = field(default_factory=list)
    target_class: Optional[str] = None


@dataclass
class GraspPose6D:
    """
    统一 6-DoF 抓取姿态标准数据契约。

    坐标系约定：
        - `T_base_grasp` 表示双指夹持中心 `grasp_center` 在 `base_link` 下的 4×4 齐次矩阵：
          * 列 0 (`+X`): 两指开合/闭合方向（Closing Axis）
          * 列 1 (`+Y`): 正交副轴 (`+Z × +X`)
          * 列 2 (`+Z`): 夹爪接近方向（Approach Axis，俯抓时为 `[0, 0, -1]`）
          * 列 3 (`p`) : 夹持中心位置 `(x, y, z)` (meters)
    """

    T_base_grasp: np.ndarray
    width_mm: float
    score: float = 1.0
    class_name: str = "object"
    confidence: float = 1.0
    pre_grasp_dist_m: float = 0.07
    z_top_m: float = 0.0
    length_mm: float = 0.0
    n_points: int = 0
    is_feasible: bool = True
    reject_reason: str = ""
    detection_index: Optional[int] = None
    extras: Dict[str, Any] = field(default_factory=dict)

    @property
    def position_m(self) -> np.ndarray:
        return np.asarray(self.T_base_grasp[:3, 3], dtype=np.float64)

    @property
    def x_m(self) -> float:
        return float(self.T_base_grasp[0, 3])

    @property
    def y_m(self) -> float:
        return float(self.T_base_grasp[1, 3])

    @property
    def z_grasp_m(self) -> float:
        return float(self.T_base_grasp[2, 3])

    @property
    def approach_axis(self) -> np.ndarray:
        return np.asarray(self.T_base_grasp[:3, 2], dtype=np.float64)

    @property
    def closing_axis(self) -> np.ndarray:
        return np.asarray(self.T_base_grasp[:3, 0], dtype=np.float64)

    @property
    def yaw_rad(self) -> float:
        """兼容俯抓水平角 yaw（rad）：闭合轴 +X 在基座 XY 平面上的朝向角。"""
        return float(np.arctan2(self.T_base_grasp[1, 0], self.T_base_grasp[0, 0]))

    def to_tool0_pose(
        self,
        link6_to_tool0_z_m: float = 0.150,
        link6_to_grasp_center_z_m: float = 0.122,
    ) -> np.ndarray:
        """
        将 `grasp_center` 的 6-DoF 姿态精确换算为 `tool0` 位姿（任意俯抓/斜抓/侧抓 3D 严格通用！）。
        因为 `tool0` 位于 `grasp_center` 沿末端本地 `+Z` 方向 `+0.028 m` 处。
        """
        dz = float(link6_to_tool0_z_m - link6_to_grasp_center_z_m)
        T_gc_to_tool0 = np.eye(4, dtype=np.float64)
        T_gc_to_tool0[2, 3] = dz
        return np.asarray(self.T_base_grasp, dtype=np.float64) @ T_gc_to_tool0

    def to_pre_grasp_tool0_pose(
        self,
        dist_m: Optional[float] = None,
        link6_to_tool0_z_m: float = 0.150,
        link6_to_grasp_center_z_m: float = 0.122,
    ) -> np.ndarray:
        """沿接近轴反方向 (`-Z_local`) 退避 `dist_m` 生成预抓取对准 `tool0` 位姿。"""
        d = float(self.pre_grasp_dist_m if dist_m is None else dist_m)
        T_retreat = np.eye(4, dtype=np.float64)
        T_retreat[2, 3] = -abs(d)
        T_pre_gc = np.asarray(self.T_base_grasp, dtype=np.float64) @ T_retreat
        dz = float(link6_to_tool0_z_m - link6_to_grasp_center_z_m)
        T_gc_to_tool0 = np.eye(4, dtype=np.float64)
        T_gc_to_tool0[2, 3] = dz
        return T_pre_gc @ T_gc_to_tool0

    def with_z_floor(self, z_floor_m: float) -> "GraspPose6D":
        """返回夹持中心 Z 不低于硬安全底线 `z_floor_m` 的拷贝（完整保留 6-DoF 姿态旋转矩阵）。"""
        cloned = copy.deepcopy(self)
        cloned.T_base_grasp = np.asarray(self.T_base_grasp, dtype=np.float64).copy()
        if cloned.T_base_grasp[2, 3] < float(z_floor_m):
            cloned.T_base_grasp[2, 3] = float(z_floor_m)
        return cloned


class BaseGraspPredictor(ABC):
    """
    独立可插拔抓取姿态预测器抽象基类。

    子类只需实现 `predict(obs: GraspObservation) -> List[GraspPose6D]`。
    """

    requires_detections: bool = True

    def __init__(self, name: str = "custom_predictor") -> None:
        self.name = str(name)

    @abstractmethod
    def predict(self, obs: GraspObservation) -> List[GraspPose6D]:
        """根据当前场景观测（RGB-D + 位姿 + 可选识别结果）预测 6-DoF 抓取候选列表。"""

    def metadata(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "predictor_class": self.__class__.__name__,
            "requires_detections": bool(self.requires_detections),
        }

    def close(self) -> None:
        """热切换或退出时的可选资源释放钩子。"""


class GraspPredictorRegistry:
    """抓取姿态预测器插件注册表（支持装饰器注册与外部 `module:Class` / `file.py:Class` 动态接入）。"""

    _predictors: Dict[str, Type[BaseGraspPredictor]] = {}

    @classmethod
    def register(cls, name: str) -> Callable[[Type[BaseGraspPredictor]], Type[BaseGraspPredictor]]:
        def _deco(sub: Type[BaseGraspPredictor]) -> Type[BaseGraspPredictor]:
            cls._predictors[name.strip().lower()] = sub
            return sub

        return _deco

    @classmethod
    def list_predictors(cls) -> List[str]:
        return sorted(cls._predictors.keys())

    @classmethod
    def _load_external_class(cls, spec: str) -> Type[BaseGraspPredictor]:
        if ":" not in spec:
            raise ValueError(f"外部预测器格式应为 'module.path:ClassName' 或 'path/to/file.py:ClassName'，收到: {spec}")
        mod_part, cls_name = spec.rsplit(":", 1)
        mod_part = mod_part.strip()
        cls_name = cls_name.strip()
        p = Path(mod_part)
        if p.suffix.lower() == ".py" and p.exists():
            mod_id = f"_ext_predictor_{p.stem}_{abs(hash(str(p.resolve())))}"
            spec_obj = importlib.util.spec_from_file_location(mod_id, str(p.resolve()))
            if spec_obj is None or spec_obj.loader is None:
                raise ImportError(f"无法加载外部预测器文件: {p}")
            mod = importlib.util.module_from_spec(spec_obj)
            spec_obj.loader.exec_module(mod)
        else:
            mod = importlib.import_module(mod_part)
        target_cls = getattr(mod, cls_name)
        if not (isinstance(target_cls, type) and issubclass(target_cls, BaseGraspPredictor)):
            raise TypeError(f"{spec} 必须继承自 BaseGraspPredictor")
        return target_cls

    @classmethod
    def create(cls, predictor_name: str, /, **kwargs: Any) -> BaseGraspPredictor:
        key = str(predictor_name).strip()
        low = key.lower()
        if low in cls._predictors:
            return cls._predictors[low](**kwargs)
        if ":" in key:
            ext_cls = cls._load_external_class(key)
            return ext_cls(**kwargs)
        raise KeyError(
            f"未注册抓取姿态预测器 '{predictor_name}'。"
            f"已内置: {cls.list_predictors()}；也可填外部 'module:ClassName' 或 'file.py:ClassName'。"
        )
