# Robotic 工作区总控地图（4 条业务线 × 3 套本机环境 × 远程 RTX 5070）

[动力学档案与 FK](reviews/P2_02_04_DYNAMICS_FK.md) · `robot_core.alicia_dynamics` 管理显式路径和前馈计算，`robot_core.alicia_fk` 使用外部模型。

[P2-02 控制器离线验收](reviews/P2_02_04_CONTROLLER_INTEGRATION.md) · `robot_core.alicia_scene` 组装场景，`alicia_workspace` 与 `safety_config` 严格校验主仓安全与桌高输入，`alicia_controller` 接受显式依赖。`sweep_metrics` 只计算指标。Studio 保留旧导入和调参写回。 [R06 防护契约](reviews/R06_TABLE_GUARD.md)。

[052 R06-A](reviews/R06_A_TABLE_RECOVERY.md) · `robot_core.safety_guard` 集中读取双指和 link4–6，`trajectory_planner` 负责普通与显式脱离预检。Studio 直接关节目标同步拦截，测试入口为 `packages/robot_core/tests/test_table_recovery.py`。1.0.2 未含该改动。

[054 R06-A 补修](reviews/R06_A_SUPPLEMENT_054.md) · Studio 的 `sim/sim_workers.py` 与 `ui_qt/main_window.py` 复用同步关节规划，`apps/studio/tests/test_studio_motion_gate.py` 验证拒绝副作用和队列反馈。

[056 最终补修](reviews/R06_A_FINAL_056.md) · `SafetyGuard.start_error` 共用起点硬限和软限判定，核心及 Studio 严格检查三维坐标。独立复核用 1.0.2+review.56。

[057 R06-B1](reviews/R06_B_WORKSPACE_057.md) · Studio 仿真通过 `workspace_fault` 报告工作区切换后的暂停状态，回归入口 `apps/studio/tests/test_workspace_transition.py`。

[Ubuntu 24.04 同轮次安装准备](reviews/P2_01_UBUNTU_PREFLIGHT.md) · `packages/robot_core/tests/verify_ubuntu_wheel.py` 准备独立安装包并核验指定 wheel。生成物在 `runtime_logs/p201_046/`。

[P2-03 标准实验模板与一键 CLI](reviews/P2_03_EXPERIMENTS.md) · [apps/experiments/create.py](../apps/experiments/create.py) 从本地模板生成独立项目并首跑。后续使用项目内 run.py，报告保存在该项目的 `runtime_logs/runs/<run_id>/`。

[049 Studio 与 Replay 验收](reviews/P2_03_STUDIO_REPLAY.md) · `apps/studio/ui_qt/experiment_panel.py` 提供主页入口。`apps/experiments/templates/replay_worker.py` 在隔离进程读取记录副本。`projects/grasp/03_inference_deploy/scripts/replay_snapshot.py` 共享不可变快照转换。

[控制器指令队列](reviews/P2_02_04_QUEUE_SLICE.md) · `robot_core.command_queue` 为唯一实现。`studio.drivers.command_queue` 保留兼容导入。

[取消和停泊修复及复测命令](reviews/P2_02_04_CANCEL_PARK_FIX.md) · `controller_baseline.py --group edges` 运行 `controller_fault_cases.py`。控制器仍由 Studio 提供，本次没有迁移。

[控制器离线基线与命令](reviews/P2_02_04_CONTROLLER_BASELINE.md) · `packages/robot_core/tests/controller_baseline.py` 只在隔离进程运行。队列仅作内存预演，生产控制器仍在 `apps/studio/drivers/real_robot_worker.py`。

[Synria 触觉采集与映射](reviews/P2_02_03_SYNRIA_ACCEPTANCE.md) · `packages/robot_core/robot_core/synria_tactile.py` 和 `synria_mapping.py` 负责按指有效性和名义点位。`apps/studio/drivers/tactile_driver.py` 保留旧导入，Studio 负责呈现。

[D405 采集与帧转换](reviews/P2_02_03_D405_ACCEPTANCE.md) · `packages/robot_core/robot_core/realsense_d405.py` 负责取流和几何。`apps/studio/drivers/realsense_d405.py` 保留历史导入和 OpenCV 伪彩图。

[P1-03 冻结回放](reviews/P1_03_REPLAY_BASELINE.md) · [M2 数值迁移](reviews/P2_02_01_M2_ACCEPTANCE.md)。回放与预演证据分别位于 `runtime_logs/replay` 和 `runtime_logs/m2_motion`。

[P2-02 第 2 项](reviews/P2_02_02_PLANNING_ACCEPTANCE.md) · `robot_core/safety_guard.py` 和 `robot_core/trajectory_planner.py` 负责 Alicia-M 判定与规划。`apps/studio/core/` 保留配置读写和兼容导入。

P1 · [底座时间字段](../packages/robot_core/README.md) → [grasp 离线定位与记录](../projects/grasp/03_inference_deploy/INTERFACES.md) → [034–036 复测与坐标表](reviews/P1_OFFLINE_034.md)。本地证据在 `runtime_logs/p101_034/`，合成运行在 `runtime_logs/runs/`，均不入库。

P2-01 · [robot_core 安装、Mock 与外部档案](../packages/robot_core/README.md) · [Windows wheel 验收及 Linux 待验项](reviews/P2_01_ACCEPTANCE.md)。开发环境继续用原 .pth，真实设备依赖尚未迁移。 [051 Windows 安装包与版本边界](reviews/R06_WHEEL_WINDOWS.md)。

V6 命令扩展与失败传播见 [接口约定](../projects/grasp/03_inference_deploy/INTERFACES.md) 和 [P0-03D 离线回归入口](reviews/P0_03D_ACCEPTANCE.md)。

P0-02 · [新项目设备需求示例](../packages/robot_core/README.md)。主仓 msdk 运行 `python -B packages/robot_core/tests/test_device_requirements.py` 和 `python -B projects/grasp/03_inference_deploy/scripts/test_task_admission.py`。两者都不连接硬件。

夹爪接口变更在主仓用 msdk 运行 `python -B packages/robot_core/tests/test_alicia_gripper_semantics.py -v`，与原核心回归分开验收。

跨工具协作先看 [当前交接](HANDOFF.md) 与 [架构路线图](ROBOTIC_ROADMAP.md)。核心包改动另跑 [静态依赖检查](../packages/robot_core/tests/test_architecture_boundaries.py)。

> **一页看懂：以后无论新开哪个窗口、用哪个大模型，先看这张表，绝不跑错环境、绝不找错目录！**

---

## 1. 四条业务线 × 环境 × 专属窗口对照表

| 业务线 | 核心目录 | 本机运行环境 | 远程 Ubuntu RTX 5070 环境 | 推荐打开的专属工作区 | 一键启动器 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Layer 1 跨机底层底座 (`robot_core`)** | `packages/robot_core/`<br>([开发者手册](file:///C:/Robotic/packages/robot_core/README.md)) | **`msdk`**（纯无 UI，亦可 `pip install -e .` 跨任意 Python/Linux 环境） | 可直接安装到 Ubuntu 部署节点 | [00_robotic_all.code-workspace](file:///C:/Robotic/workspaces/00_robotic_all.code-workspace) | `python packages/robot_core/tests/test_robot_core.py` |
| **Layer 2 ① 实验室上位机 V5** | `apps/studio/`<br>`launch_studio.py` | **`msdk`** (Py 3.11) | — | [01_studio.code-workspace](file:///C:/Robotic/workspaces/01_studio.code-workspace) | [01_启动上位机_V4_msdk.bat](file:///C:/Robotic/workspaces/launchers/01_%E5%90%AF%E5%8A%A8%E4%B8%8A%E4%BD%8D%E6%9C%BA_V4_msdk.bat) |
| **②-A 目标抓取（采图 / 部署）** | `projects/grasp/01_data_collection/`<br>`projects/grasp/03_inference_deploy/`（V6 接入 `robot_core`，含 `perception/` + 6-DoF `predictors/`，见 [INTERFACES.md](file:///C:/Robotic/projects/grasp/03_inference_deploy/INTERFACES.md)） | **`msdk`** (Py 3.11) | — | [02_grasp.code-workspace](file:///C:/Robotic/workspaces/02_grasp.code-workspace) | [02_D405采图_msdk.bat](file:///C:/Robotic/workspaces/launchers/02_D405%E9%87%87%E5%9B%BE_msdk.bat)<br>[04 抓取离线回放（旧文件名含真机，061 已禁用联机）](file:///C:/Robotic/workspaces/launchers/04_%E7%9C%9F%E6%9C%BA%E7%9B%AE%E6%A0%87%E6%8A%93%E5%8F%96%E9%A2%84%E8%A7%88_msdk.bat)<br>[07_交互指令视觉悬停_msdk.bat](file:///C:/Robotic/workspaces/launchers/07_%E4%BA%A4%E4%BA%92%E6%8C%87%E4%BB%A4%E8%A7%86%E8%A7%89%E6%82%AC%E5%81%9C_msdk.bat) |
| **②-A 目标抓取（标注 / 训练）** | `projects/grasp/02_model_training/` | **`grasp_train`** (Py 3.11, CUDA) | **`conda:train5070_yolo`** (CUDA 12.8) | [02_grasp.code-workspace](file:///C:/Robotic/workspaces/02_grasp.code-workspace) | [03_本机YOLO训练帮助_grasp_train.bat](file:///C:/Robotic/workspaces/launchers/03_%E6%9C%AC%E6%9C%BAYOLO%E8%AE%AD%E7%BB%83%E5%B8%AE%E5%8A%A9_grasp_train.bat)<br>[06_启动XAnyLabeling标注_grasp_train.bat](file:///C:/Robotic/workspaces/launchers/06_%E5%90%AF%E5%8A%A8XAnyLabeling%E6%A0%87%E6%B3%A8_grasp_train.bat) |
| **②-B 自动化平台 (`auto_real2sim`)** | `projects/auto_real2sim/`（多相机标定/安全巡拍/Blender→MuJoCo/零Token自动标注） | 采图/标定/仿真 **`msdk`**；自动标注 **`grasp_train`**；建模 **Blender CLI** | 按需通过 **`zzz`** 提交 5070 3D 重建与批量标注 | 独立新对话推进（详见 [ARCHITECTURE_AND_ROADMAP.md](file:///C:/Robotic/projects/auto_real2sim/docs/ARCHITECTURE_AND_ROADMAP.md)） | [NEW_CHAT_KICKOFF_PROMPTS.md](file:///C:/Robotic/projects/auto_real2sim/docs/NEW_CHAT_KICKOFF_PROMPTS.md) |
| **③ 原厂 SDK & 自建教程** | `tutorials/vendor_sdk/`<br>`tutorials/my_courses/` | **`msdk`** (Py 3.11) | — | [03_tutorials.code-workspace](file:///C:/Robotic/workspaces/03_tutorials.code-workspace) | 终端 `conda activate msdk` |
| **④ 远程 RTX 5070 联机训练** | `remote_train/`<br>独立平台：`C:\AGY\zzz-train\` | **`zzz`** (全局 CLI)<br>SSH 别名 `zzz-5070ti` | `ZZZ-RTX5070` (`127.0.0.1:8765`, `/data/zzz-train-storage`)<br>环境：`train5070_yolo`、`carm-lerobot`、`pytorch-learn`、`roborender310` | [04_remote_train.code-workspace](file:///C:/Robotic/workspaces/04_remote_train.code-workspace) | [05_远程5070Ti联机体检_zzz.bat](file:///C:/Robotic/workspaces/launchers/05_%E8%BF%9C%E7%A8%8B5070Ti%E8%81%94%E6%9C%BA%E4%BD%93%E6%A3%80_zzz.bat)<br>[08_打开5070训练控制台_zzz.bat](file:///C:/Robotic/workspaces/launchers/08_%E6%89%93%E5%BC%805070%E8%AE%AD%E7%BB%83%E6%8E%A7%E5%88%B6%E5%8F%B0_zzz.bat) |
| **全景总控视图** | `C:\Robotic\` 全部目录 | 按子目录自动切换 | 按需通过 `run_remote_task.ps1` 提交 | [00_robotic_all.code-workspace](file:///C:/Robotic/workspaces/00_robotic_all.code-workspace) | [00_防错启动总菜单.bat](file:///C:/Robotic/workspaces/launchers/00_%E9%98%B2%E9%94%99%E5%90%AF%E5%8A%A8%E6%80%BB%E8%8F%9C%E5%8D%95.bat) |

---

## 2. 四重防错机制是如何保护你的？

1. **窗口级隔离（`.code-workspace` + 目录级 `.vscode/settings.json`）**：
   - 平时开发哪块就打开对应的 `.code-workspace`（标题栏直接显示环境标签）。
   - `projects/grasp/02_model_training/.vscode/settings.json` 单独锁定 `grasp_train`，避免切错解释器。
2. **代码级运行时拦截（[shared/env_guard.py](file:///C:/Robotic/shared/env_guard.py)）**：
   - 上位机、采图、真机抓取部署与标定脚本强制校验 `msdk`；
   - `train_yolo11_seg.py` 本机强制校验 `grasp_train`，并在提交到远程 Ubuntu 5070（检测到 `ZZZ_JOB_ID` 或 Linux）时自动放行。
3. **启动器与日志收口（[workspaces/launchers/](file:///C:/Robotic/workspaces/launchers/) & `runtime_logs/`）**：
   - 通过一键 `.bat` 或 `run_task.ps1` 启动时，自动锁定正确解释器并把工作目录切至 `C:\Robotic\runtime_logs\`，杜绝杂散 SDK 日志污染源码目录。
4. **AI 对话级常驻规则（[AGENTS.md](file:///C:/Robotic/AGENTS.md)）**：
   - 无论在哪个新对话、使用哪个大模型，只要打开 `C:\Robotic` 就会自动读取 `AGENTS.md`，明确目录分工、环境隔离与远程 RTX 5070 (`ZZZ-RTX5070`) 的统一提交入口（`run_remote_task.ps1` / `zzz_grasp_workflow.ps1`）。

---

## 3. 共享底座与归档说明

- `hardware/configs/safety_limits.yaml`：上位机与所有真机部署脚本**唯一共用**的安全限位与 8 档 MIT 增益表。
- `hardware/calibration/`：手眼外参 `workbench_sim2real.yaml`、动力学辨识 `dynamics_sysid.yaml`、多材质压触力控标定 `tactile_grasp_profile.yaml`、原始手眼样本 `hand_eye_samples.json` 与标定板 PDF/PNG。
- `packages/robot_core/`：Layer 1 无 UI 跨机底层核心包（`Arm/Gripper/Camera/Tactile` 四大抽象接口 + YAML 整机档案 + 7 段 S 曲线 + 最小充分力压触力控）。
- `shared/env_guard.py`：全仓统一路径常量与环境拦截器。
- `runtime_logs/`：运行日志与通用远程拉回结果默认收口目录（已加入 `.gitignore`）。
- `docs/archive/`：已完成的历史阶段交接文档归档（避免散落在活跃目录）。

---

## 4. 旧路径 → 新路径速查表（历史文档兼容参考）

| 旧路径（重组前） | 新路径（重组后） |
| :--- | :--- |
| `C:\Robotic\studio\` | `C:\Robotic\apps\studio\`（`import studio` 保持不变） |
| `C:\Robotic\01_data_collection\` | `C:\Robotic\projects\grasp\01_data_collection\` |
| `C:\Robotic\02_model_training\` | `C:\Robotic\projects\grasp\02_model_training\` |
| `C:\Robotic\03_inference_deploy\configs\safety_limits.yaml` | `C:\Robotic\hardware\configs\safety_limits.yaml` |
| `C:\Robotic\03_inference_deploy\` | `C:\Robotic\projects\grasp\03_inference_deploy\` |
| `C:\Robotic\sdk\` | `C:\Robotic\tutorials\vendor_sdk\` |
| `C:\Robotic\my_examples\` | `C:\Robotic\tutorials\my_courses\` |
| `C:\Robotic\docs\session_handoff_20261208.md` | `C:\Robotic\docs\archive\session_handoff_20261208.md` |
| `C:\Robotic\docs\handoff_auto_labeling_chatgpt.md` | `C:\Robotic\docs\archive\handoff_auto_labeling_chatgpt.md` |
| `C:\Robotic\remote_train\ubuntu\HANDOFF_FOR_UBUNTU_AGENT.md` | `C:\Robotic\docs\archive\handoff_ubuntu_5070_20261216.md` |
| `C:\AGY\Robotic\`（历史误建） | 已废弃清空，所有机械臂工作统一在 `C:\Robotic\` |

---

## 5. 未来新增算法 / 6D 标定 / 换机项目怎么接？

例如后续开展 **6D 位姿标定 (`projects/pose_6d/`)**、**抓取数据采集** 或 **LeRobot / ACT / VLA 模仿学习 (`projects/imitation_vla/`)** 时：
1. **上层只调 `robot_core`**：在 `projects/` 下平行新建独立项目目录，内部直接 `from robot_core import RobotPlatform` 读取 `get_state_dict(include_images=True)` 与调用运动/压触抓取接口，自由决定本项目的录包格式（HDF5 / LeRobot / BOP-6D）；
2. **大文件自动受保护**：项目内沿用 `raw/`、`processed/`、`checkpoints/`、`models/` 目录名，自动被根 `.gitignore` 忽略；
3. **换新机械臂 / 新相机 / 迁至 Linux**：按 [packages/robot_core/README.md](file:///C:/Robotic/packages/robot_core/README.md) 写 1 个新 Adapter 并新增 1 份 YAML 档案，上层全部项目零修改直接跑通；
4. **远程高算力训练**：Ubuntu RTX 5070 上可直接选用 `conda:carm-lerobot` / `conda:train5070_yolo`，通过 `remote_train/scripts/run_remote_task.ps1` 提交，绝不把新算法重型依赖混装进本机 `msdk`！

- shared/check_before_lab.py 仅 Windows 离线比对 064 文件清单。[现场记录卡](reviews/R06_065_LAB_PLAN.md)及[限制](reviews/R06_065_CODEX.md)。

- robot_core/force_control.py 的正时间戳去重和保护优先级见[068 离线复核](reviews/R06_067_CODEX.md)。
