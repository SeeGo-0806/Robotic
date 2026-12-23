# Robotic 机械臂研发工作区（三层彻底解耦架构）

本仓库统一管理 **Alicia-M（操作臂）+ Alicia-D（示教臂）+ RealSense D405 + Synria 60 点双指电子皮肤** 及未来多机型扩展的全流程研发，并已与远程 **Ubuntu 24.04 + RTX 5070 12 GB（节点 `ZZZ-RTX5070`）** 完成 **Gullix + SSH + `zzz-train`** 三层联机。

> **当前稳定基线（2026-12-23 · EXP-007）**：
> - **Layer 1 `robot_core`** 已彻底剥离对 Studio 的反向依赖（静态边界 0 例外、Windows 独立 wheel 验收通过），集成动作终态 `ActionResult`、退出清理策略、R06 桌高/工作区门禁与 7 段 S 曲线。
> - **压触自适应力控 V3 (`fingertip_grasp_stop_v3`)** 已完成 44 组离线回归与多物体真机实测（刚达可抓取状态即灵敏锁停、防过压），作为后续抓取与上层算法的统一底座。
> - **下一步**：推进 **V6 模块化视觉与 6-DoF 抓取控制台**（`projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py`）的真机悬停与闭环抓取验证。

> **团队协作必读导航**：
> - [当前交接板](docs/HANDOFF.md) · [分阶段架构路线图](docs/ROBOTIC_ROADMAP.md)
> - [Studio 新建离线实验与 CLI](apps/experiments/README.md) · 通用关节、六轴夹爪、只读 Replay
> - 底层跨机 SDK 与换机/换系统接入指南：[packages/robot_core/README.md](packages/robot_core/README.md)
> - 全仓防迷路总控地图（环境 / 目录 / 启动器）：[docs/WORKSPACE_MAP.md](docs/WORKSPACE_MAP.md)
> - 远程 RTX 5070 联机训练手册：[remote_train/README.md](remote_train/README.md)
> - 历次真机与模型实验台账：[docs/experiment_log.md](docs/experiment_log.md)

---

## 一、三层解耦架构总览（底座 → 上位机 → 业务项目）

```text
┌──────────────────────────────────────────────────────────────────────────┐
│ Layer 3 · projects/        只做上层业务扩展（抓取采数 / 训练 / 6D 标定 / VLA）│
│   ├── grasp/               D405 视觉目标抓取（采图 / YOLO11-Seg / ONNX 部署）│
│   ├── auto_real2sim/       自动标定 → 巡拍 → Real2Sim → 零Token自动标注     │
│   └── <future: pose_6d / vla / ...>  新项目直接 import robot_core 即可开发 │
├──────────────────────────────────────────────────────────────────────────┤
│ Layer 2 · apps/studio/     薄 PySide6 工程上位机 V5（可视化 / 标定 / 调参） │
│   └── launch_studio.py     4 页单窗极简 UI，复用 robot_core 力控与运动底座  │
├──────────────────────────────────────────────────────────────────────────┤
│ Layer 1 · packages/robot_core/  纯无 UI、可 pip 安装的跨平台跨机底层底座    │
│   ├── interfaces.py        Arm / Gripper / Camera / Tactile 四大抽象接口   │
│   ├── platform.py          RobotPlatform.from_profile(yaml) 一键换机/换系统 │
│   ├── motion.py            任意 DOF 7 段限加加速度 S 曲线柔顺缓启引擎       │
│   ├── force_control.py     50 Hz 最小充分力压触力控（柔触初力 + 滑移按需补力）│
│   └── adapters/            Alicia-M / D405 / Synria / Mock / 新机接入模板  │
└──────────────────────────────────────────────────────────────────────────┘
```

### 目录结构速览

```text
C:\Robotic\
├── launch_studio.py                         # 【快捷入口】一键启动实验室上位机 V5（内置 msdk 环境校验）
├── AGENTS.md                                # 【AI 常驻规则】任意新对话/大模型自动读取的架构与隔离规范
├── packages\
│   └── robot_core\                          # 【Layer 1 跨机底层底座】纯无 UI，支持 pip install -e .
│       ├── README.md                        # 开发者手册：5行调用 + 状态字典契约 + 3步接入新硬件
│       ├── configs\profiles\                # 整机 YAML 档案（alicia_m_d405_synria.yaml / mock_robot_dev.yaml）
│       ├── robot_core\                      # types / interfaces / motion / force_control / platform / adapters
│       └── tests\test_robot_core.py         # 零硬件隔离与 7-DOF 热插拔换机测试
├── apps\
│   └── studio\                              # 【Layer 2 实验室工程上位机 V5】 -> 环境: msdk
│       ├── core\                            # 安全护栏、轨迹规划（S 曲线复用 robot_core.motion）
│       ├── drivers\                         # 真机控制进程（含 FW108 M7 12u 迟滞门控）、D405、压触驱动
│       ├── sim\                             # MuJoCo 1:1 物理工作台（与真机共用同一力控与 S 曲线）
│       ├── calibration\                     # 手眼标定、34参动力学 SysID、8档贝叶斯 MIT 寻优、视觉插件引擎
│       ├── tactile\                         # 1:1 夹爪压触热力图（力控核心转发自 robot_core.force_control）
│       ├── ui_qt\                           # V5 单窗四页极简 PySide6 主界面
│       ├── robot_pack.py                    # 兼容旧版 AliciaControlPack 封装
│       └── tests\                           # 13 项全模块离线验收 + MoveL/Arch/安全测试
├── projects\                                # 【Layer 3 上层业务项目】只调 robot_core，专注算法与任务
│   ├── grasp\                               # 视觉目标抓取（01_data_collection / 02_model_training / 03_inference_deploy）
│   └── auto_real2sim\                       # 自动标定 → 巡拍 → Real2Sim 资产构建平台
├── hardware\                                # 【共享硬件与标定底座】
│   ├── configs\safety_limits.yaml           # 全仓唯一共用的安全限位与 8 档实测 MIT 增益表
│   ├── calibration\                         # 手眼外参 / 动力学 SysID / 多材质压触标定 (tactile_grasp_profile.yaml)
│   └── urdf\ & manuals\                     # URDF 与硬件手册
├── tutorials\                               # 原厂 SDK（vendor_sdk，独立 .git 主仓忽略）与实战课程 (my_courses)
├── remote_train\                            # 远程 Ubuntu RTX 5070 (ZZZ) 联机训练桥接（不复制 zzz-train 源码）
├── shared\env_guard.py                      # 运行时环境防错拦截器 + 统一路径常量
├── workspaces\                              # 分业务线专属 .code-workspace 与一键防错启动器 (.bat)
├── runtime_logs\                            # 统一运行日志收口目录 [Git 忽略]
└── docs\                                    # 工作区总控地图、实验记录表、SOP 与历史归档 (archive/)
```

---

## 二、团队成员快速上手（5 分钟跑通开发与测试）

### 1. 环境准备（严格隔离，避免依赖冲突）

| 所在机器 | 环境 / 工具 | 负责任务 |
| :--- | :--- | :--- |
| **本机开发 / 真机控臂** | **`msdk`**（Python 3.11） | `robot_core`、上位机 V5、真机控制、D405 采图、压触标定、ONNX 真机部署 |
| **本机标注 / 轻量训练** | **`grasp_train`**（Python 3.11, CUDA） | X-AnyLabeling 标注、YOLO11-Seg 试训与 ONNX 导出 |
| **远程高算力训练** | **`zzz`** 全局 CLI → `ZZZ-RTX5070` | 增量推送数据集、Ubuntu RTX 5070 训练与权重拉回 |

> 新成员拉取仓库后，只需在对应 Python 环境安装一次 Layer 1 核心包（Windows / Linux 通用）：
> ```bash
> pip install -e packages/robot_core --no-build-isolation --no-deps
> ```

### 2. 无硬件一键跑通全套离线测试（验证环境 100% 正常）

```powershell
# 1) Layer 1 跨机底座测试（零硬件依赖、零 UI 依赖）
python packages/robot_core/tests/test_robot_core.py

# 2) Layer 2 上位机与底层控制全套 13 项回归测试（含最小充分力压触、S曲线、SysID、GP-BO）
python apps/studio/tests/test_v4_modules.py
python apps/studio/tests/test_grasp_and_safety.py
```

### 3. 启动上位机 / 开展新项目开发

- **启动实验室上位机 V5**（支持 MuJoCo 1:1 仿真与真机无缝切换）：
  ```powershell
  python launch_studio.py
  ```
  或双击 `workspaces\launchers\00_防错启动总菜单.bat`。
- **新建上层业务项目（如 6D 位姿标定 / 抓取采数 / VLA 部署）**：
  1. 在 `projects/` 下新建独立业务目录（如 `projects/pose_6d/`），大文件目录沿用 `raw/`、`processed/`、`checkpoints/`、`models/`（自动受根 `.gitignore` 保护）；
  2. 在脚本入口加入 `from shared.env_guard import require_env; require_env("msdk")`；
  3. 直接通过 `from robot_core import RobotPlatform` 读取标准实时状态字典与下发运动/抓取指令，无需关心底层串口或电机协议；
  4. **换新机械臂 / 新相机 / 迁至 Linux**：按 [packages/robot_core/README.md](packages/robot_core/README.md) 写 1 个 Adapter + 1 份 YAML 档案即可，上层业务零改动。

---

## 三、Git 协作与大文件隔离规范

- **进 Git**：`packages/robot_core/`、`apps/studio/`、`projects/*/{configs,scripts,docs,README.md,PROJECT_LOG.md}`、`tutorials/my_courses/`、`remote_train/`（不含 `*.local.yaml`）、`hardware/`、`shared/`、`workspaces/`、`docs/`、`AGENTS.md`。
- **自动忽略（严禁强推）**：`tutorials/vendor_sdk/`、`runtime_logs/`、`raw/`、`processed/`、`checkpoints/`、`logs/`、`models/`、`workspace_runs/`、`remote_train/configs/*.local.yaml`、`*.pt`、`*.pth`、`*.onnx`、`*.mp4`、`*.hdf5` 等大文件与本机凭据。
- 详细 Git 协作速查见 [docs/git_workflow.md](docs/git_workflow.md)。
