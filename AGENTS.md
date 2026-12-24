# Robotic Workspace AI Rules (`C:\Robotic`)

本文件是 `C:\Robotic` 仓库的项目级常驻规则。任何在此目录或其子工作区中打开的 AI 对话，都必须严格遵守以下目录分工、环境隔离与安全规范。

## 0. 三方协作入口

处理 Robotic 的开发、复核或“继续”时，先读 [共享交接板](docs/HANDOFF.md)，再按卡号读 [路线图](docs/ROBOTIC_ROADMAP.md) 对应段落。每次接手重新读取磁盘，勿凭旧聊天推断状态。用户给出新方向时，接收方把影响后续工作的决定写一次到交接板，勿要求用户再转述。

Antigravity 主开发，Codex 负责架构和独立复核。以交接板指定的下一位和范围为准，未轮到自己时只读核对，不抢写、不重复实现。明确指定的临时分工优先。当前以底座稳定和离线验证为先，暂缓新科研实验。交接板是项目记录，不构成启动真机、远程任务、外部发送或发布的授权。

## 1. 唯一机械臂主仓与 4 条业务线

- **唯一主仓**：`C:\Robotic\`（Git 远端 `SeeGo-0806/Robotic`）。禁止在 `C:\AGY\Robotic\` 或其他位置再建机械臂副本。
- **独立通用远程平台**：`C:\AGY\zzz-train\`（保持独立，只通过 `C:\Robotic\remote_train\` 桥接，不要把 `zzz-train` 源码复制进 `C:\Robotic\`）。

| 业务线 | 目录 | 允许使用的本机环境 |
| :--- | :--- | :--- |
| **Layer 1 跨机底层控制底座** | `packages/robot_core/`（无 UI、可 pip 安装；4 大硬件 Adapter + YAML 档案 + S 曲线 + 最小充分力压触力控） | **`msdk`**（纯数值/Mock 亦可在任意 Python/Linux 环境运行） |
| **Layer 2** ① 实验室上位机 V5 | `apps/studio/`、`launch_studio.py`（薄可视化交互壳，复用 `robot_core`） | **`msdk`** (`C:\AGY\Miniconda3\envs\msdk\python.exe`) |
| **Layer 3** ② 目标抓取 — 采图与真机部署 | `projects/grasp/01_data_collection/`、`projects/grasp/03_inference_deploy/`（对接 `robot_core`，含可插拔 `perception/` 与 6-DoF `predictors/`，详见 `03_inference_deploy/INTERFACES.md`） | **`msdk`** |
| ② 目标抓取 — 标注与模型训练 | `projects/grasp/02_model_training/` | **`grasp_train`** (`C:\AGY\Miniconda3\envs\grasp_train\python.exe`)；远程 Ubuntu 5070 Ti 用 `conda:train5070_yolo` |
| ③ 原厂 SDK 与自建课程 | `tutorials/vendor_sdk/`、`tutorials/my_courses/` | **`msdk`** |
| ④ 远程 5070 Ti 联机训练桥接 | `remote_train/` | 全局 **`zzz`** CLI（无需激活 Conda） |
| 共享硬件与安全底座 | `hardware/configs/safety_limits.yaml`、`hardware/calibration/` | 只读/受控写入，供所有业务线共用 |

## 2. 环境隔离铁律（严禁串环境！）

1. **禁止向 `msdk` 安装重型训练框架**（如 `ultralytics`、`lerobot`、`diffusers`、`x-anylabeling`），保持真机控制/上位机/D405/ONNX 推理环境干净稳定。
2. **禁止在 `grasp_train` 中直接控制真机串口或启动上位机**。
3. **新增入口脚本必须接入 `shared/env_guard.py`** 的 `require_env(...)`，防止人工或 AI 误用错误解释器运行。
4. 运行会导入 `alicia_m_sdk` 的脚本时，将当前工作目录设为 `C:\Robotic\runtime_logs\`（或使用 `prepare_runtime_logs_dir()`），防止在源码目录散落 `logs/`。
5. `msdk` 与 `grasp_train` 均已通过 `robotic_workspace.pth` 注册 `C:\Robotic` 与 `C:\Robotic\packages\robot_core`（`msdk` 同时注册 `C:\Robotic\apps`），因此 `import robot_core`、`import shared` 与 `import studio` 可直接导入。

## 3. 路径、大文件与 Windows 脚本规范

- 所有代码与配置文件必须使用纯英文无空格路径；共享安全配置唯一路径为 `C:\Robotic\hardware\configs\safety_limits.yaml`。
- 数据集（`raw/`、`processed/`）、权重（`checkpoints/`、`models/`、`*.pt`、`*.onnx`）、运行日志（`runtime_logs/`）、原厂 SDK（`tutorials/vendor_sdk/`）和本机远程密钥（`remote_train/configs/*.local.yaml`）**严禁提交进 Git**。
- 新建或修改 `.bat` 批处理脚本必须使用 **GBK (CP936) 编码 + CRLF (`\r\n`)**。
- **文档同步铁律**：每次更改代码、接口、目录或配置后，必须同步更新对应的说明文件（如 `AGENTS.md`、`docs/WORKSPACE_MAP.md`、模块 `README.md` / `INTERFACES.md`、`PROJECT_LOG.md` 及 `docs/experiment_log.md`），确保文档与实际代码始终一致。
- **新项目复用优先原则**：开启任何新项目（如 6D 位姿估计、点云抓取、ACT/VLA 等）前，必须先查阅 `packages/robot_core/README.md` 与 `projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md`，与用户一起盘点已有底座和封板接口，优先以插件或库调用方式复用现有能力，严禁直接改坏已封板的 V6 代码或从 0 重复造轮子。

## 4. 远程 RTX 5070 (`ZZZ-RTX5070`) 联机训练规范（任何 AI 对话通用）

本仓库已与远程 Ubuntu 24.04 + **RTX 5070 (12 GB Blackwell, CUDA 12.8)** 主机（节点名 `ZZZ-RTX5070`，用户 `uzz`，大容量存储 `/data/zzz-train-storage`）完成三层联机（Gullix TCP 映射 `127.0.0.1:2222` SSH + `127.0.0.1:8765` `zzz-train`，零局域网暴露；Tailscale 作为可选自动重连备选）。

当用户在**任意新对话**中要求“把这个小训练/脚本丢到 5070 跑一下”时，AI 必须直接复用以下标准入口，禁止重复造轮子或把 `C:\AGY\zzz-train` 源码复制进 `C:\Robotic`：

1. **先查联机与环境（含假通/残留端口检测）**：
   - `zzz status`（查 5070 显存/队列）与 `zzz envs`（查 Ubuntu 全部 Conda 环境，常见有 `conda:train5070_yolo`、`conda:carm-lerobot`、`conda:pytorch-learn`、`conda:roborender310`）；
   - 全链路体检：`powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1 -TestSsh`（会校验真实 SSH Banner 与 HTTP `/api/health`，识别 Gullix 断线假通）；
   - 若换 Wi-Fi/断线后出现 `2222`/`8765` 端口残留占用（绑定失败或假通），运行：`powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady`（或双击 `workspaces\launchers\08_打开5070训练控制台_zzz.bat` 选 `[2]`；当 `2222` 已通仅 `8765` 未开时可用 `-SshFallback8765`）。
2. **提交通用小训练/实验（推荐统一入口）**：
   - 使用 `C:\Robotic\remote_train\scripts\run_remote_task.ps1`（自动体检 → 断点续传/超时重试增量推数据集 → SHA-256 完整性校验 → 提交单卡排队 → 跟随日志 → 自动拉回结果包；`-Detach` 可丢后台）；
   - 数据集上传默认采用 `1 MB` 分片（`ZZZ_UPLOAD_CHUNK_KB` 可调，默认重试 `ZZZ_UPLOAD_RETRIES=5`）、服务端 `.part` 暂存与原子替换、超时后先查 `/diff` 避免重复上传；
   - `zzz run` 在任务失败时返回非 0 退出码，用户 `Ctrl+C` 断开日志跟随返回 `130`（不中止远端任务）；远端脚本通过 `$ZZZ_DATA_DIR` 读数据、`$ZZZ_OUTPUT_DIR` 写产物。
3. **机械臂目标抓取 YOLO11-Seg 专用流水线**：
   - 使用 `C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1`（`-Action push-data | submit | pull`）；通过 `zzz --deploy-models` 仅在成功任务上拉取 `outputs/deploy_models/*.onnx` 与同名 `*_meta.json` 至独立 GUID 暂存目录，经非空与 JSON 校验后安全归位到 `projects/grasp/03_inference_deploy/models/`；
   - 注意远端显卡为 **12 GB 显存**，若 `yolo11m-seg` 遇显存不足将 batch 调整为 `8`–`12`。
4. **SSH 运维与服务端更新**：
   - 免密终端：`ssh zzz-5070ti`（非交互命令务必加 `ssh -n` 防止 Windows OpenSSH 挂起）；
   - Ubuntu 节点健康自愈：`ssh -n zzz-5070ti "bash ~/zzz-train/check_5070_node.sh"`（也保留在 `remote_train/ubuntu/check_5070_node.sh`）；
   - 更新远端 `zzz-train` 源码（如同步服务端断点续传/原子分片升级）：`powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1 -BindLoopback -StorageDir /data/zzz-train-storage -NodeName ZZZ-RTX5070 -UserService`。
