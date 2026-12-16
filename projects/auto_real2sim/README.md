# `auto_real2sim` — 多相机自动标定 → 安全自动巡拍 → 实体 3D 建模仿真 → 自动数据集工厂

> **项目定位**：`C:\Robotic\projects\` 下的独立自动化平台项目（与 `projects/grasp/` 完全解耦、互不干扰），目标是把「新相机接入标定 → 机械臂安全范围自动巡拍 → 真实桌面/物体自动建模为 MuJoCo 物理仿真 → 自动实例分割标注输出样本集」打通为一条**低 Token、高确定性、可复用**的 Python 插件化流水线。

## 核心架构理念（省 Token + 零人工点软件）

- **95% 重算力全跑本地 / 远程 5070 Ti（0 Token 成本）**：多相机采集与标定（OpenCV）、安全轨迹规划（RoboCore + MuJoCo 预演）、3D 重建与无头 Blender（`blender --background --python ...`）、批量自动标注（`Florence-2 + SAM2` / `Grounded-SAM2`）全部由 Python 管线自动衔接。
- **大模型（Antigravity + ChatGPT Plus）只当「架构师 & 轻量质检大脑」**：只在代码开发、新硬件适配、以及每个阶段结束后看 **1 张汇总质检拼图 (`qa_montage.png`)** 做语义把关，几乎不烧 Token！

## 目录结构与运行环境分工

| 目录 | 阶段职责 | 锁定环境 | Git 策略 |
| :--- | :--- | :--- | :--- |
| `docs/` | 架构设计书、里程碑路线图、新窗口 & ChatGPT 启动提示词 | — | Git 跟踪 |
| `01_camera_calibration/` | 统一多相机抽象接口 (`BaseCameraAdapter`)、硬件连接体检、眼在手上/手外标定 | **`msdk`** | Git 跟踪 |
| `02_safe_auto_capture/` | 安全范围自动探测、MuJoCo 碰撞预演、两用途自动巡拍脚本（识别采图 + 3D 环拍） | **`msdk`** | Git 跟踪 |
| `03_real2sim_modeling/` | D405 桌面程序化场景 + 5070 Ti 3D 重建 + 无头 Blender 尺度归一化/凸包导出 MuJoCo MJCF | **`msdk`** + **`zzz` (5070 Ti)** + **Blender CLI** | Git 跟踪 |
| `04_auto_dataset_factory/` | 本地零 Token 自动实例分割标注、1 图质检拼图生成、零泄露 Train/Val/Test 导出 | **`grasp_train`** / **`zzz` (5070 Ti)** | Git 跟踪 |
| `workspace_runs/` | 每次实际运行产生的原图、深度、3D 网格、MJCF 与标注成品（按 `YYYYMMDD_run/` 归档） | — | **Git 忽略** |

## 快速入口文档

- 📘 **完整架构蓝图与 4 阶段里程碑**：[ARCHITECTURE_AND_ROADMAP.md](docs/ARCHITECTURE_AND_ROADMAP.md)
- 🚀 **新开 Antigravity 窗口 & ChatGPT Plus 协作启动提示词**：[NEW_CHAT_KICKOFF_PROMPTS.md](docs/NEW_CHAT_KICKOFF_PROMPTS.md)
