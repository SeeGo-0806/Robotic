# Robotic 工作区总控地图（4 条业务线 × 3 套本机环境 × 远程 5070 Ti）

> **一页看懂：以后无论新开哪个窗口，先看这张表，绝不跑错环境、绝不找错目录！**

---

## 1. 四条业务线 × 环境 × 专属窗口对照表

| 业务线 | 核心目录 | 本机运行环境 | 远程 5070 Ti 环境 | 推荐打开的专属工作区 | 一键启动器 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **① 实验室上位机 V4** | `apps/studio/`<br>`launch_studio.py` | **`msdk`** (Py 3.11) | — | [01_studio.code-workspace](file:///C:/Robotic/workspaces/01_studio.code-workspace) | [01_启动上位机_V4_msdk.bat](file:///C:/Robotic/workspaces/launchers/01_启动上位机_V4_msdk.bat) |
| **② 目标抓取（采图 / 部署）** | `projects/grasp/01_data_collection/`<br>`projects/grasp/03_inference_deploy/` | **`msdk`** (Py 3.11) | — | [02_grasp.code-workspace](file:///C:/Robotic/workspaces/02_grasp.code-workspace) | [02_D405采图_msdk.bat](file:///C:/Robotic/workspaces/launchers/02_D405采图_msdk.bat)<br>[04_真机目标抓取预览_msdk.bat](file:///C:/Robotic/workspaces/launchers/04_真机目标抓取预览_msdk.bat) |
| **② 目标抓取（标注 / 训练）** | `projects/grasp/02_model_training/` | **`grasp_train`** (Py 3.11, CUDA) | **`conda:train5070_yolo`** (Ubuntu 24.04) | [02_grasp.code-workspace](file:///C:/Robotic/workspaces/02_grasp.code-workspace) | [03_本机YOLO训练帮助_grasp_train.bat](file:///C:/Robotic/workspaces/launchers/03_本机YOLO训练帮助_grasp_train.bat)<br>[06_启动XAnyLabeling标注_grasp_train.bat](file:///C:/Robotic/workspaces/launchers/06_启动XAnyLabeling标注_grasp_train.bat) |
| **②-B 自动化平台 (`auto_real2sim`)** | `projects/auto_real2sim/`（多相机标定/安全巡拍/Blender→MuJoCo/零Token自动标注） | 采图/标定/仿真 **`msdk`**；自动标注 **`grasp_train`**；建模 **Blender CLI** | 按需通过 **`zzz`** 提交 5070 Ti 3D 重建与批量标注 | 独立新对话推进（详见 [ARCHITECTURE_AND_ROADMAP.md](file:///C:/Robotic/projects/auto_real2sim/docs/ARCHITECTURE_AND_ROADMAP.md)） | [NEW_CHAT_KICKOFF_PROMPTS.md](file:///C:/Robotic/projects/auto_real2sim/docs/NEW_CHAT_KICKOFF_PROMPTS.md) |
| **③ 原厂 SDK & 自建教程** | `tutorials/vendor_sdk/`<br>`tutorials/my_courses/` | **`msdk`** (Py 3.11) | — | [03_tutorials.code-workspace](file:///C:/Robotic/workspaces/03_tutorials.code-workspace) | 终端 `conda activate msdk` |
| **④ 远程 5070 Ti 联机训练** | `remote_train/`<br>独立平台：`C:\AGY\zzz-train\` | **`zzz`** (全局 CLI) | ZZZ 服务端 (`8765`) + `train5070_*` | [04_remote_train.code-workspace](file:///C:/Robotic/workspaces/04_remote_train.code-workspace) | [05_远程5070Ti联机体检_zzz.bat](file:///C:/Robotic/workspaces/launchers/05_远程5070Ti联机体检_zzz.bat) |
| **全景总控视图** | `C:\Robotic\` 全部目录 | 按子目录自动切换 | 按需提交 | [00_robotic_all.code-workspace](file:///C:/Robotic/workspaces/00_robotic_all.code-workspace) | [00_防错启动总菜单.bat](file:///C:/Robotic/workspaces/launchers/00_防错启动总菜单.bat) |

---

## 2. 四重防错机制是如何保护你的？

1. **窗口级隔离（`.code-workspace` + 目录级 `.vscode/settings.json`）**：
   - 平时开发哪块就双击/打开对应的 `.code-workspace`（标题栏直接显示 `[01 上位机 | 环境: msdk]` 等醒目标签）。
   - `projects/grasp/02_model_training/.vscode/settings.json` 单独锁定 `grasp_train`，即使在总控多根工作区里点开训练脚本也不会切错解释器。
2. **代码级运行时拦截（[shared/env_guard.py](file:///C:/Robotic/shared/env_guard.py)）**：
   - `launch_studio.py`、`capture_d405_dataset.py`、`run_grasp_pipeline.py`、`run_mit_sysid_and_tune.py`、`verify_scurve_soft_start.py` 强制校验 `msdk`；
   - `train_yolo11_seg.py` 本机强制校验 `grasp_train`，并在提交到远程 Ubuntu 5070 Ti（检测到 `ZZZ_JOB_ID` 或 Linux）时自动放行；
   - 一旦用错环境，程序在执行前直接拦截并打印精确的切换命令。
3. **启动器与日志收口（[workspaces/launchers/](file:///C:/Robotic/workspaces/launchers/) & `runtime_logs/`）**：
   - 通过一键 `.bat` 或 `run_task.ps1` 启动时，自动锁定正确解释器并把工作目录切至 `C:\Robotic\runtime_logs\`，彻底根治到处生成 `logs/alicia_m_sdk_*.log` 的杂乱问题。
4. **AI 对话级防错（[AGENTS.md](file:///C:/Robotic/AGENTS.md)）**：
   - 以后无论在哪个子目录新开 Antigravity 对话窗口，AI 都会自动读取项目根 `AGENTS.md`，明确每条业务线的目录归属与 Python 环境，不会再写错路径或误往 `msdk` 塞训练依赖。

---

## 3. 共享底座目录说明

- `hardware/configs/safety_limits.yaml`：上位机与所有真机部署脚本**唯一共用**的安全限位与 8 档 MIT 增益表。
- `hardware/calibration/`：手眼外参 `workbench_sim2real.yaml`、动力学辨识 `dynamics_sysid.yaml`、原始手眼样本 `hand_eye_samples.json` 与标定板 PDF/PNG。
- `shared/env_guard.py`：全仓统一路径常量与环境拦截器。
- `runtime_logs/`：SDK 与脚本运行日志统一收口目录（已加入 `.gitignore`）。

---

## 4. 旧路径 → 新路径速查表（历史文档兼容参考）

| 旧路径（重组前） | 新路径（重组后） |
| :--- | :--- |
| `C:\Robotic\studio\` | `C:\Robotic\apps\studio\`（`import studio` 保持不变！） |
| `C:\Robotic\01_data_collection\` | `C:\Robotic\projects\grasp\01_data_collection\` |
| `C:\Robotic\02_model_training\` | `C:\Robotic\projects\grasp\02_model_training\` |
| `C:\Robotic\03_inference_deploy\configs\safety_limits.yaml` | `C:\Robotic\hardware\configs\safety_limits.yaml` |
| `C:\Robotic\03_inference_deploy\` | `C:\Robotic\projects\grasp\03_inference_deploy\` |
| `C:\Robotic\sdk\` | `C:\Robotic\tutorials\vendor_sdk\` |
| `C:\Robotic\my_examples\` | `C:\Robotic\tutorials\my_courses\` |
| `C:\Robotic\docs\session_handoff_20261208.md` | `C:\Robotic\docs\archive\session_handoff_20261208.md` |
| `C:\AGY\Robotic\`（历史误建） | 已废弃清空，所有机械臂工作统一在 `C:\Robotic\` |

---

## 5. 未来新增第 2 个算法项目怎么放？

例如后续要开展 **LeRobot / ACT / Diffusion Policy 模仿学习** 时：
1. 在 `projects/` 下平行新建 `projects/imitation_vla/`（内部沿用 `01_data_collection/`, `02_model_training/`, `03_inference_deploy/`，自动受根 `.gitignore` 保护大文件）；
2. 在远程 Ubuntu 5070 Ti 上单独建 `train5070_lerobot` 环境，并在 `remote_train/jobs/` 下加一份提交模板；
3. 绝不把新算法依赖混装进 `msdk` 或 `grasp_train`！
