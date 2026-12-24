# Robotic 机械臂研发工作区（三层彻底解耦架构 · `v6.0-grasp-baseline`）

本仓库统一管理 **Alicia-M（操作臂）+ Alicia-D（示教臂）+ RealSense D405 + Synria 60 点双指电子皮肤** 及未来多机型/新算法的研发工作。

> **当前封板基线（2026-12-24 · `v6.0-grasp-baseline`）**：
> - **Layer 1 `robot_core`**（`packages/robot_core/`）：纯无 UI、可 `pip install -e .` 独立安装，集成 `Arm/Gripper/Camera/Tactile` 四大抽象接口、动作终态 `ActionResult`、退出清理策略、R06 桌高/工作区门禁、7 段 S 曲线与 **压触自适应力控 V3**（`EXP-007` 多物体真机实测通过，软物 140 mN 灵敏锁停、搬运同帧保力防滑）。
> - **Layer 2 `apps/studio/`**：PySide6 工程上位机 V5，负责可视化监控、手眼标定、34 参动力学 SysID、8 档 MIT 寻优与视觉采图插件。
> - **Layer 3 `projects/grasp/`（V6 已封板）**：RTX 3060 DirectML 实时识别（`17.9 ms`/帧，运动期间持续追踪）+ 可插拔 `BasePerceptionModel` 与 6-DoF `BaseGraspPredictor`（`GraspPose6D`）+ 独立压触 5 帧中值防抖夹稳门禁 + `back` 人工核查一键安全复位（`EXP-008` 真机闭环验收通过）。
> - **后续方向**：V6 保持封板不改源码，后续 **6D 位姿估计 / 点云抓取 / ACT / VLA** 等新项目在 `projects/` 下平行新建，直接将 `robot_core` 与 V6 作为稳定接口包调用与扩展。

> **必读文档导航（Antigravity + ChatGPT 协作统一入口）**：
> - **跨 AI 协作交接板**：[docs/HANDOFF.md](docs/HANDOFF.md)（含 ChatGPT 快速同步上下文模板）
> - **V6 封板能力与新项目零侵入复用指南**：[projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md](projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md)
> - **V6 插件接口与指令速查**：[projects/grasp/03_inference_deploy/INTERFACES.md](projects/grasp/03_inference_deploy/INTERFACES.md)
> - **Layer 1 底层跨机 SDK 手册**：[packages/robot_core/README.md](packages/robot_core/README.md)
> - **全仓防迷路总控地图（环境 / 目录 / 启动器）**：[docs/WORKSPACE_MAP.md](docs/WORKSPACE_MAP.md)
> - **远程 RTX 5070 训练桥接说明**：[remote_train/README.md](remote_train/README.md)
> - **历次真机与模型实验台账**：[docs/experiment_log.md](docs/experiment_log.md)

---

## 一、三层解耦架构总览（底座 → 上位机 → 业务项目）

```text
┌──────────────────────────────────────────────────────────────────────────┐
│ Layer 3 · projects/        只做上层业务扩展（视觉抓取 / 6D 位姿 / VLA）     │
│   ├── grasp/               【V6 封板】D405 视觉抓取 + 可插拔 6-DoF 预测框架 │
│   └── <future: pose_6d / vla / ...>  新项目直接复用 robot_core 与 V6 接口  │
├──────────────────────────────────────────────────────────────────────────┤
│ Layer 2 · apps/studio/     PySide6 工程上位机 V5（监控 / 标定 / 调参 / 采图）│
│   ├── launch_studio.py     单窗极简 UI，复用 robot_core 运动与力控底座      │
│   └── apps/experiments/    标准离线实验模板与只读 Replay CLI               │
├──────────────────────────────────────────────────────────────────────────┤
│ Layer 1 · packages/robot_core/  纯无 UI、可 pip 安装的跨平台跨机底层底座    │
│   ├── interfaces.py        Arm / Gripper / Camera / Tactile 四大抽象接口   │
│   ├── platform.py          RobotPlatform.from_profile(yaml) 一键换机/换系统 │
│   ├── motion.py            任意 DOF 7 段限加加速度 S 曲线柔顺缓启引擎       │
│   ├── force_control.py     50 Hz 压触自适应力控 V3（灵敏停压 + 搬运防滑）   │
│   └── adapters/            Alicia-M / D405 / Synria / Mock / 新机接入模板  │
└──────────────────────────────────────────────────────────────────────────┘
```

### 目录结构速览

```text
C:\Robotic\
├── launch_studio.py                         # 【快捷入口】一键启动实验室上位机 V5（内置 msdk 环境校验）
├── AGENTS.md                                # 【AI 常驻规则】任意对话/大模型自动读取的架构、隔离与复用规范
├── packages\
│   └── robot_core\                          # 【Layer 1 跨机底层底座】纯无 UI，支持 pip install -e .
│       ├── README.md                        # 开发者手册：5 行调用 + 状态字典契约 + 3 步接入新硬件
│       ├── configs\profiles\                # 整机 YAML 档案（alicia_m_d405_synria.yaml / mock_robot_dev.yaml）
│       ├── robot_core\                      # types / interfaces / motion / force_control / platform / adapters
│       └── tests\                           # 零硬件隔离、架构边界、动作语义、退出策略与换机测试
├── apps\
│   ├── studio\                              # 【Layer 2 实验室工程上位机 V5】 -> 环境: msdk
│   └── experiments\                         # 离线实验模板与 Replay CLI
├── projects\                                # 【Layer 3 上层业务项目】只调 robot_core / V6 接口
│   └── grasp\                               # 【V6 封板】01_data_collection / 02_model_training / 03_inference_deploy
├── hardware\                                # 【共享硬件与标定底座】
│   ├── configs\safety_limits.yaml           # 全仓唯一共用的安全限位与 8 档实测 MIT 增益表
│   ├── calibration\                         # 手眼外参 (RMSE 4.03mm) / 动力学 SysID / 压触 V3 标定档案
│   └── urdf\ & manuals\                     # URDF 与硬件手册
├── tutorials\                               # 原厂 SDK（vendor_sdk，独立 .git 主仓忽略）与实战课程 (my_courses)
├── remote_train\                            # 远程 Ubuntu RTX 5070 联机训练桥接（亦支持 GitHub 拉取同步）
├── shared\env_guard.py                      # 运行时环境防错拦截器 + 统一路径常量
├── workspaces\
│   ├── *.code-workspace                     # 分业务线专属 VS Code 工作区
│   └── launchers\                           # 精简后的 5 个核心一键启动器（00总菜单 / 01上位机 / 06标注 / 07 V6 / 08 5070）
├── runtime_logs\                            # 统一运行日志收口目录 [Git 忽略]
└── docs\                                    # 交接板 HANDOFF、工作区总控地图、实验台账与历史归档 (archive/)
```

---

## 二、快速上手与日常常用入口

### 1. 本机环境与远程训练分工（严格隔离）

| 所在机器 | 环境 / 工具 | 负责任务 |
| :--- | :--- | :--- |
| **本机开发 / 真机控臂** | **`msdk`**（Python 3.11 + `onnxruntime-directml`） | `robot_core`、上位机 V5、真机控制、D405 采图、压触控制、V6 实时部署 |
| **本机标注 / 轻量训练** | **`grasp_train`**（Python 3.11, CUDA） | X-AnyLabeling 标注、YOLO11-Seg 试训与 ONNX 导出 |
| **远程高算力训练** | **`zzz`** CLI 或直接从 GitHub 拉取本仓 | Ubuntu RTX 5070 12 GB 训练与权重回传 |

### 2. 常用一键启动器（`workspaces\launchers\`）

- `00_防错启动总菜单.bat`：6 项合一总菜单（上位机 / V6 控制台 / 标注 / 5070 控制台 / 环境体检 / 全套回归）
- `01_启动上位机_V4_msdk.bat`：实验室上位机 V5（`msdk`）
- `06_启动XAnyLabeling标注_grasp_train.bat`：图像标注工具（`grasp_train`）
- `07_交互指令视觉悬停_msdk.bat`：V6 视觉悬停与 6-DoF 抓取控制台（`msdk`，支持 `--select` / `--dry-run` / `--mock`）
- `08_打开5070训练控制台_zzz.bat`：远程 RTX 5070 联机控制台与体检（`zzz`）

### 3. 一键运行全套离线回归测试（零硬件依赖）

```powershell
# 1) Layer 1 底层底座与架构边界
python packages/robot_core/tests/test_robot_core.py
python packages/robot_core/tests/test_architecture_boundaries.py

# 2) Layer 2 上位机全模块回归 (13 项)
python apps/studio/tests/test_v4_modules.py

# 3) Layer 3 V6 模块化栈、夹稳门禁、准入、退出清理与离线定位
python projects/grasp/03_inference_deploy/scripts/test_modular_grasp_stack.py
python projects/grasp/03_inference_deploy/scripts/test_v6_failure_propagation.py
python projects/grasp/03_inference_deploy/scripts/test_task_admission.py
python projects/grasp/03_inference_deploy/scripts/test_v6_exit_cleanup.py
python projects/grasp/03_inference_deploy/scripts/test_offline_location.py
```

### 4. 开启新项目（如 6D 位姿估计与抓取）

1. 先阅读 [V6_CAPABILITY_AND_REUSE_GUIDE.md](projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md) 盘点已有底座与接口；
2. 在 `projects/` 下平行新建目录（例如 `projects/pose_6d/`），**不修改已封板的 `projects/grasp/` V6 源码**；
3. 若想跳过 YOLO 直接用 6D 位姿/点云算法上真机验收，继承 `BaseGraspPredictor` 并设 `requires_detections = False`，一行命令 `--predictor path/to/my_pred.py:MyPredictor` 即可热挂载到 V6 控制台复用心血打磨好的全部硬件与安全护栏！

---

## 三、Git 协作与大文件隔离规范

- **进 Git**：`packages/robot_core/`、`apps/`、`projects/*/{configs,scripts,perception,predictors,docs,*.md}`、`tutorials/my_courses/`、`remote_train/`（不含 `*.local.yaml`）、`hardware/`、`shared/`、`workspaces/`、`docs/`、`AGENTS.md`。
- **自动忽略（严禁强推）**：`tutorials/vendor_sdk/`、`runtime_logs/`、`raw/`、`processed/`、`checkpoints/`、`logs/`、`models/`、`remote_train/configs/*.local.yaml`、`*.pt`、`*.pth`、`*.onnx`、`*.mp4`、`*.hdf5` 等大文件与本机凭据。
- 详细 Git 速查见 [docs/git_workflow.md](docs/git_workflow.md)。
