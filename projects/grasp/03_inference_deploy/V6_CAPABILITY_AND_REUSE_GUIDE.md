# Grasp V6 能力清单与跨项目复用指南（封板基线）

> **定位**：本文档是 `C:\Robotic\projects\grasp\03_inference_deploy\`（**V6 封板版本**）的权威能力目录与接口说明书。
> **核心原则**：后续新建 **6D 位姿估计 (`projects/pose_6d/`)**、**点云抓取** 或 **ACT / VLA 模仿学习** 项目时，**不要直接修改 V6 源码**，而是将 V6 与底层 `robot_core` 当作稳定依赖包直接调用或以插件方式挂载，在已有成果上持续迭代，绝不从 0 开始！

---

## 一、V6 + Layer-1 目前已经具备哪些真机验证过的能力？

| 层级 | 模块 / 文件 | 已验证能力与核心指标 | 是否可直接复用 |
| :--- | :--- | :--- | :--- |
| **Layer 1 硬件底座** | `packages/robot_core/`<br>(`RobotPlatform`) | 统一抽象 `Arm / Gripper / Camera / Tactile`；YAML 档案一键切换真机 (`alicia_m_d405_synria.yaml`) 或零硬件仿真 (`mock_robot_dev.yaml`)；100 Hz 7 段 S 曲线柔顺缓启 + 8 档 MIT 增益表 + SysID 动力学前馈；压触 V3 最小充分力控制（`EXP-007` 多物体实测通过，软物 140 mN 灵敏锁停、搬运同帧保力防滑） | ✅ 直接 `from robot_core import RobotPlatform` |
| **手眼与安全标定** | `hardware/calibration/workbench_sim2real.yaml`<br>`hardware/configs/safety_limits.yaml` | 腕部 D405 Eye-in-Hand 标定完成（`HORAUD`, `RMSE = 4.03 mm`）；固定 `base_link` 物理安全区 (`zone scan`)；精确结构偏置（`link6 -> tool0 = +0.150 m`, `link6 -> grasp_center = +0.122 m`）；碰撞与桌面硬底线 (`z >= 15 mm`) | ✅ 直接 `load_calibration_context()` / `SafetyGuard.load()` |
| **可插拔视觉识别** | `03_inference_deploy/perception/`<br>(`BasePerceptionModel`) | 统一输出 `DetectionResult`；内置 `yolo_seg_onnx` 已接入 RTX 3060 DirectML（**`17.9 ms`/帧**，运动期间保持实时识别不暂停）；支持 `models/*.onnx` 自动发现、`perception_profiles.yaml` 别名映射与外部 `file.py:Class` 动态加载 | ✅ 可热替换，亦可关闭（当预测器 `requires_detections=False`） |
| **独立 6-DoF 抓取预测** | `03_inference_deploy/predictors/`<br>(`BaseGraspPredictor`, `GraspPose6D`) | 统一 6-DoF SE(3) 位姿契约 `T_base_grasp`（`+Z` 接近轴、`+X` 闭合轴、`+Y = Z×X`）+ `make_grasp_pose_from_axes()` 自动正交化 + `to_tool0_pose()` / `to_pre_grasp_tool0_pose()` 任意 3D 姿态通用换算；支持单物体 Top-K 多候选排序；内置默认俯抓 `mask_depth_topdown` | ✅ 新 6D 位姿/抓取项目最核心的挂载点！ |
| **通用 6-DoF IK 与安全预检** | `scripts/hover_above_target.py`<br>(`solve_hover_ik`) | RoboCore C++ 后端 DLS 逆解 + 平行两指绕本地 `+Z` 轴 **180° 对称分支自动择优**（天然支持任意俯抓/斜抓/侧抓 6-DoF 矩阵）+ `SafetyGuard` FK 碰撞/限位全检 | ✅ 直接导入调用 |
| **任务证据与防抖安全门禁** | `scripts/v6_task_runner.py`<br>(`TactileHoldProof`, `TaskExecutionRecord`) | 独立压触通道 **5 帧中值防抖**夹稳实证（兼容软物 140 mN、免疫单帧惯性跳变）+ 抬升后 `post_lift_retention` 防空运复核 + 急停/超时锁止保护 + `back` / `back park` 人工核查一键张爪安全复位 | ✅ 直接导入复用 |
| **交互式控制台与实时画面** | `scripts/interactive_hover_console.py`<br>`07_交互指令视觉悬停_msdk.bat` | 纯净 4:3 高清摄像头画面 + 顶部极简状态条（含实时压触合力 `F:XXXmN`）；两段式 Look-Again 精修；`pick` 全 9 步闭环、`move space/park/o/a`、`sg 5~300` 慢速手控、`model use` / `predictor use` 运行时热切换 | ✅ 可直接挂载外部新预测器实机验证 |

---

## 二、后续新项目（如 6D 位姿估计 / 6-DoF 抓取）如何零侵入调用 V6？

假设你新建独立项目目录 `C:\Robotic\projects\pose_6d\`，**完全不需要修改 `projects/grasp/` 里的任何文件**，有 3 种开箱即用的复用模式：

### 模式 A：把新 6D 位姿算法直接作为插件挂进 V6 控制台跑真机验收（最快！）

适合：**不需要 YOLO**，直接用点云 / RGB-D / CAD 模板 / FoundationPose / 几何法算 6D 位姿并立刻用真机悬停或抓放验证！

1. 在你的新项目（如 `C:\Robotic\projects\pose_6d\my_pose_predictor.py`）中继承 `BaseGraspPredictor`：
   ```python
   import sys
   sys.path.insert(0, r"C:\Robotic\projects\grasp\03_inference_deploy")

   from predictors import BaseGraspPredictor, GraspObservation, GraspPose6D, make_grasp_pose_from_axes

   class My6DPosePredictor(BaseGraspPredictor):
       requires_detections = False  # 设为 False：彻底跳过 YOLO，直接吃 obs.rgb + obs.depth_m + obs.T_base_link6！

       def predict(self, obs: GraspObservation) -> list[GraspPose6D]:
           # 1. 用你的 6D 位姿/点云算法算出物体抓取中心 pos_m、接近方向 approach_vec、闭合方向 closing_vec
           T_base_grasp = make_grasp_pose_from_axes(pos_m, approach_vec, closing_vec)
           return [
               GraspPose6D(
                   T_base_grasp=T_base_grasp,
                   width_mm=40.0,
                   score=0.95,
                   class_name="target",
                   pre_grasp_dist_m=0.07,
                   z_top_m=float(pos_m[2] + 0.02),
                   is_feasible=True,
               )
           ]
   ```
2. 零改代码直接挂载到 V6 真机控制台：
   ```powershell
   # 启动时直接指定你的外部预测器：
   C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\projects\grasp\03_inference_deploy\scripts\interactive_hover_console.py --predictor C:/Robotic/projects/pose_6d/my_pose_predictor.py:My6DPosePredictor
   # 或在控制台运行中随时热切换：
   # predictor use C:/Robotic/projects/pose_6d/my_pose_predictor.py:My6DPosePredictor
   ```
   你将**免费获得**：D405 取流、4.03 mm 手眼坐标链、固定安全区投影、6-DoF 对称 IK + 安全护栏、Look-Again、压触 V3 夹稳实证 + 抬升留存复核、急停与 `back` 复位！

### 模式 B：在新项目独立脚本中按需 import V6 的核心组件（当库用）

如果你的新项目有自己的主循环、可视化或数据采集流程，直接把 V6 模块当成 Python 工具库引入：

```python
import sys
sys.path.insert(0, r"C:\Robotic\projects\grasp\03_inference_deploy")
sys.path.insert(0, r"C:\Robotic\projects\grasp\03_inference_deploy\scripts")

from robot_core import RobotPlatform                                 # Layer 1 整机驱动与压触 V3
from grasp_pose_estimator import load_calibration_context, tool0_to_link6  # 手眼标定与坐标偏置
from predictors import GraspPose6D, make_grasp_pose_from_axes        # 6-DoF 位姿数学契约
from hover_above_target import solve_hover_ik                        # 通用 6-DoF IK + SafetyGuard
from v6_task_runner import verify_tactile_hold_proof, evaluate_grasp_outcome  # 5 帧中值压触夹稳证明
```

### 模式 C：后续“视觉 + 6D 位姿”融合

等你把 6D 位姿和抓取预测全部吃透后，只需把 `requires_detections = True` 打开：
- 上游任意 `BasePerceptionModel`（YOLO-Seg / 开放词汇 VLM / 颜色或语义分割）提供 `obs.detections`（ROI 框或掩码）；
- 下游你的 `BaseGraspPredictor` 在该 ROI 内做 6D 位姿配准与 Top-K 抓取姿态生成；
- 中间通过标准 `DetectionResult -> GraspObservation -> List[GraspPose6D]` 契约无缝拼接。

---

## 三、哪些通用积木未来可进一步打包升级（Pack 演进路线）？

当前 V6 已保持最小稳定封板；若后续有 2 个以上新项目共同依赖以下模块，可随时将其平滑抽离提升至 `packages/robot_core/` 或独立的 `packages/grasp_kit/`：

1. **手眼与工作区坐标链工具**（`load_calibration_context` / `tool0_to_link6` / `project_base_zone_to_image`）
2. **6-DoF 通用抓取契约与对称 IK 求解器**（`GraspPose6D` / `make_grasp_pose_from_axes` / `solve_hover_ik`）
3. **任务级多帧防抖压触实证门禁**（`TactileHoldProof` / `verify_tactile_hold_proof`）

---

## 四、开启任何新项目前的标准讨论清单（防从 0 开始）

每当新建项目目录或开启新对话，先一起过一遍这 4 个问题再写第一行代码：
1. **硬件与底座复用**：是否直接复用 `robot_core.RobotPlatform` + `alicia_m_d405_synria.yaml`（开发期用 `mock_robot_dev.yaml`）？
2. **标定与安全复用**：是否直接复用 `workbench_sim2real.yaml`（4.03 mm 手眼）与 `safety_limits.yaml`？
3. **算法挂载点选择**：新算法是作为 `BasePerceptionModel` 插件、作为 `BaseGraspPredictor`（6-DoF，可设 `requires_detections=False`）插件，还是独立主循环调用 V6 组件？
4. **验证路径**：先用 `mock_robot_dev.yaml` 或离线录包验证数学与安全边界，再通过 V6 控制台或独立入口上真机实测。
