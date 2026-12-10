# Robotic Workspace AI Rules (`C:\Robotic`)

本文件是 `C:\Robotic` 仓库的项目级常驻规则。任何在此目录或其子工作区中打开的 AI 对话，都必须严格遵守以下目录分工、环境隔离与安全规范。

## 1. 唯一机械臂主仓与 4 条业务线

- **唯一主仓**：`C:\Robotic\`（Git 远端 `SeeGo-0806/Robotic`）。禁止在 `C:\AGY\Robotic\` 或其他位置再建机械臂副本。
- **独立通用远程平台**：`C:\AGY\zzz-train\`（保持独立，只通过 `C:\Robotic\remote_train\` 桥接，不要把 `zzz-train` 源码复制进 `C:\Robotic\`）。

| 业务线 | 目录 | 允许使用的本机环境 |
| :--- | :--- | :--- |
| ① 实验室上位机 V4 | `apps/studio/`、`launch_studio.py` | **`msdk`** (`C:\AGY\Miniconda3\envs\msdk\python.exe`) |
| ② 目标抓取 — 采图与真机部署 | `projects/grasp/01_data_collection/`、`projects/grasp/03_inference_deploy/` | **`msdk`** |
| ② 目标抓取 — 标注与模型训练 | `projects/grasp/02_model_training/` | **`grasp_train`** (`C:\AGY\Miniconda3\envs\grasp_train\python.exe`)；远程 Ubuntu 5070 Ti 用 `conda:train5070_yolo` |
| ③ 原厂 SDK 与自建课程 | `tutorials/vendor_sdk/`、`tutorials/my_courses/` | **`msdk`** |
| ④ 远程 5070 Ti 联机训练桥接 | `remote_train/` | 全局 **`zzz`** CLI（无需激活 Conda） |
| 共享硬件与安全底座 | `hardware/configs/safety_limits.yaml`、`hardware/calibration/` | 只读/受控写入，供所有业务线共用 |

## 2. 环境隔离铁律（严禁串环境！）

1. **禁止向 `msdk` 安装重型训练框架**（如 `ultralytics`、`lerobot`、`diffusers`、`x-anylabeling`），保持真机控制/上位机/D405/ONNX 推理环境干净稳定。
2. **禁止在 `grasp_train` 中直接控制真机串口或启动上位机**。
3. **新增入口脚本必须接入 `shared/env_guard.py`** 的 `require_env(...)`，防止人工或 AI 误用错误解释器运行。
4. 运行会导入 `alicia_m_sdk` 的脚本时，将当前工作目录设为 `C:\Robotic\runtime_logs\`（或使用 `prepare_runtime_logs_dir()`），防止在源码目录散落 `logs/`。
5. `msdk` 与 `grasp_train` 均已通过 `robotic_workspace.pth` 注册 `C:\Robotic`（`msdk` 同时注册 `C:\Robotic\apps`），因此 `import shared` 与 `import studio` 可直接导入。

## 3. 路径、大文件与 Windows 脚本规范

- 所有代码与配置文件必须使用纯英文无空格路径；共享安全配置唯一路径为 `C:\Robotic\hardware\configs\safety_limits.yaml`。
- 数据集（`raw/`、`processed/`）、权重（`checkpoints/`、`models/`、`*.pt`、`*.onnx`）、运行日志（`runtime_logs/`）、原厂 SDK（`tutorials/vendor_sdk/`）和本机远程密钥（`remote_train/configs/*.local.yaml`）**严禁提交进 Git**。
- 新建或修改 `.bat` 批处理脚本必须使用 **GBK (CP936) 编码 + CRLF (`\r\n`)**。
- 每次完成数据采集、训练或部署迭代，同步更新 `C:\Robotic\docs\experiment_log.md`。
