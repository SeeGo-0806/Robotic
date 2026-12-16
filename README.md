# Robotic 机械臂项目工作区（4 条业务线模块化架构）

本仓库统一管理 **Alicia-D（示教臂）+ Alicia-M（操作臂）+ RealSense D405 + 60 点电子皮肤** 的全流程研发，并已与远程 **Ubuntu 24.04 + RTX 5070 12 GB（节点 `ZZZ-RTX5070`）** 完成 **Gullix + SSH + `zzz-train`** 三层跨网联机。

> **防迷路总控地图**：首次打开或切换任务前，建议直接查看 [docs/WORKSPACE_MAP.md](docs/WORKSPACE_MAP.md)；远程 5070 训练全流程见 [remote_train/README.md](remote_train/README.md)。

---

## 一、4 条业务线目录结构

```text
C:\Robotic\
├── launch_studio.py                         # 【根目录快捷入口】一键启动上位机 V4（内置 msdk 环境校验）
├── AGENTS.md                                # 【AI 常驻规则】任意新对话/任意大模型自动读取的环境隔离与 5070 远程训练规范
├── apps\
│   └── studio\                              # 【业务线 ①：实验室工程上位机 V4】 -> 环境: msdk
│       ├── launch_studio.py                 # 上位机模块内启动入口
│       ├── core\                            # 安全护栏、7段S曲线柔顺缓启、轨迹规划
│       ├── drivers\                         # 真机控制进程、D405相机、60点电子皮肤驱动
│       ├── sim\                             # MuJoCo 1:1 仿真工作台与物理进程
│       ├── calibration\                     # 手眼标定、动力学SysID、8档贝叶斯MIT寻优、课程插件引擎
│       ├── tactile\                         # 双指压触热力图
│       ├── ui_qt\                           # V4 PySide6 现代化主界面
│       ├── ui\                              # V3.2 Tkinter 旧版兜底 (--legacy-tk)
│       └── tests\                           # 全模块离线自动化验收测试
├── projects\
│   ├── grasp\                               # 【业务线 ②-A：D405 视觉目标抓取】
│   │   ├── PROJECT_LOG.md                   # 抓取项目进度与实验日志
│   │   ├── 01_data_collection\              # Stage 1~3 采图与零泄露划分       -> 环境: msdk
│   │   ├── 02_model_training\               # Stage 4 YOLO11-Seg 训练与导出    -> 环境: grasp_train 或 远程5070
│   │   └── 03_inference_deploy\             # Stage 5 ONNX 真机抓取与交互悬停  -> 环境: msdk
│   └── auto_real2sim\                       # 【业务线 ②-B：自动标定 → 巡拍 → Real2Sim → 零Token自动标注】
│       ├── README.md                        # 平台定位与 4 阶段入口
│       ├── 01_camera_calibration\           # 多相机适配器、连接体检、手眼标定 -> 环境: msdk
│       ├── 02_safe_auto_capture\            # 安全范围探测、MuJoCo预演、自动巡拍 -> 环境: msdk
│       ├── 03_real2sim_modeling\            # 3D 重建 + 无头 Blender → MuJoCo  -> msdk + zzz + Blender
│       └── 04_auto_dataset_factory\         # 自动实例分割标注与质检拼图       -> grasp_train / zzz
├── tutorials\                               # 【业务线 ③：原厂 SDK 与自建课程】 -> 环境: msdk
│   ├── vendor_sdk\                          # 原厂双臂 SDK + 官方示例与文档 [独立 .git，主仓忽略]
│   └── my_courses\                          # 个人实战课程脚本 (01 / 02a~c / 03a~b) 与笔记
├── remote_train\                            # 【业务线 ④：远程 RTX 5070 (ZZZ) 联机训练桥接】 -> 工具: 全局 zzz CLI
│   ├── README.md                            # Gullix + SSH + ZZZ 三层联机、上传容错与断线恢复完整手册
│   ├── configs\                             # 连接配置模板 (*.local.yaml 自动忽略，不入库)
│   ├── jobs\                                # 远程任务参数模板 (YOLO11-Seg 等)
│   ├── scripts\                             # run_remote_task / zzz_grasp_workflow / recover_gullix_bridge / open_5070_console / sync_check / deploy_zzz_via_ssh / setup_ssh_client
│   └── ubuntu\                              # Ubuntu 5070 端幂等初始化 (bootstrap_5070ti.sh) 与健康自愈 (check_5070_node.sh)
├── hardware\                                # 【共享硬件底座】
│   ├── configs\safety_limits.yaml           # 上位机与所有部署脚本唯一共用的安全限位与 MIT 增益表
│   ├── calibration\                         # 手眼外参、动力学SysID档案、原始样本、A4标定板
│   └── urdf\ & manuals\                     # URDF 与硬件手册
├── shared\
│   └── env_guard.py                         # 运行时环境自检拦截器 + 统一路径常量
├── workspaces\                              # 【防错工作区与双击启动器】
│   ├── 00~04_*.code-workspace               # 分业务线专属窗口（自动锁定对应 Python 解释器）
│   └── launchers\                           # 00~08 一键防错 .bat (GBK+CRLF) 与 run_task.ps1
├── runtime_logs\                            # 统一运行日志收口目录 [Git 忽略]
└── docs\                                    # 工程文档、SOP、实验记录表与历史归档 (archive/)
```

---

## 二、本机 3 套环境 + 远程 RTX 5070 快速核对

| 所在机器 | 环境 / 工具 | 解释器 / 地址 | 负责任务 |
| :--- | :--- | :--- | :--- |
| **Windows 笔记本** | **`msdk`** | `C:\AGY\Miniconda3\envs\msdk\python.exe` | 上位机 V4、双臂真机控制、原厂 SDK/课程、D405 采图、ONNX 真机抓取部署 |
| **Windows 笔记本** | **`grasp_train`** | `C:\AGY\Miniconda3\envs\grasp_train\python.exe` | 本机 X-AnyLabeling 标注、RTX 3060 轻量试训与 ONNX 导出 |
| **Windows 笔记本** | **`zzz`** (全局 CLI) | `http://127.0.0.1:8765` (经 Gullix 映射) | 向远程 Ubuntu RTX 5070 增量推数据、提交训练、看日志曲线、拉回权重 |
| **Ubuntu 5070 (`uzz`)** | **`conda:train5070_yolo`** 等 | `/data/conda_envs/*`（322 GB `/data` 存储） | YOLO11-Seg (`train5070_yolo`)、模仿学习 (`carm-lerobot`)、PyTorch 实验 (`pytorch-learn`) |

> **独立通用平台说明**：`C:\AGY\zzz-train\` 保持独立工程，不复制进 `C:\Robotic\`；仅通过 `remote_train/` 桥接与 `deploy_zzz_via_ssh.ps1` 同步更新。

---

## 三、最省心的日常用法

- **图形化/零记忆启动**：直接双击 `workspaces\launchers\00_防错启动总菜单.bat`，或按需双击单项启动器：
  - `01_启动上位机_V4_msdk.bat` / `02_D405采图_msdk.bat` / `04_真机目标抓取预览_msdk.bat`
  - `06_启动XAnyLabeling标注_grasp_train.bat` / `07_交互指令视觉悬停_msdk.bat`
  - `05_远程5070Ti联机体检_zzz.bat` / **`08_打开5070训练控制台_zzz.bat`**（换 Wi-Fi 断线或 Gullix 端口残留占用时支持一键诊断恢复）
- **Gullix 断线端口残留占用（假通）快速恢复**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady
  ```
- **通用一键把任意小训练丢给远程 5070**（默认 `1 MB` 分片断点续传 + 超时重试 + SHA-256 完整性校验）：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\run_remote_task.ps1 `
      -Name "my_exp" -CodeDir "C:\Robotic\..." -Env "conda:train5070_yolo" `
      -Cmd "python train.py --out `$ZZZ_OUTPUT_DIR"
  ```
  *(也可直接在任意新对话里对 AI 说“把这个脚本丢到 5070 跑一下”，AI 会自动读取 [AGENTS.md](AGENTS.md) 调用该入口。)*
- **本机环境体检与全套离线验收测试**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\workspaces\launchers\run_task.ps1 env-check
  powershell -ExecutionPolicy Bypass -File C:\Robotic\workspaces\launchers\run_task.ps1 test-all
  ```

---

## 四、Git 备份原则

- **自动进 Git**：`apps/studio/`、`projects/*/{configs,scripts,docs,README.md,PROJECT_LOG.md}`、`tutorials/my_courses/`、`remote_train/`（不含 `*.local.yaml`）、`hardware/`、`shared/`、`workspaces/`、`docs/`、`AGENTS.md`。
- **自动忽略（不进 Git）**：`tutorials/vendor_sdk/`、`runtime_logs/`、`raw/`、`processed/`、`checkpoints/`、`logs/`、`models/`、`workspace_runs/`、`remote_train/configs/*.local.yaml`、`*.pt`、`*.onnx`、`*.npy` 等大文件与私密凭据。
- 详细 Git 操作见 [docs/git_workflow.md](docs/git_workflow.md)。
