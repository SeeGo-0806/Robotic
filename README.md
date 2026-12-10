# Robotic 机械臂项目工作区（4 条业务线模块化架构）

本仓库统一管理 **Alicia-D（示教臂）+ Alicia-M（操作臂）+ RealSense D405 + 60 点电子皮肤** 的全流程研发，并衔接另一台 **Ubuntu 24.04 + RTX 5070 Ti（ZZZ）** 远程训练主机。

> **防迷路总控地图**：首次打开或切换任务前，建议直接查看 [docs/WORKSPACE_MAP.md](docs/WORKSPACE_MAP.md)。

---

## 一、4 条业务线目录结构

```text
C:\Robotic\
├── launch_studio.py                         # 【根目录快捷入口】一键启动上位机 V4（内置 msdk 环境校验）
├── AGENTS.md                                # 【AI 防错规则】多窗口开发自动加载的环境与目录约束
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
│   └── grasp\                               # 【业务线 ②：D405 视觉目标抓取】 (未来可并行新增 projects/imitation_vla/)
│       ├── 01_data_collection\              # Stage 1~3 采图与零泄露划分     -> 环境: msdk
│       ├── 02_model_training\               # Stage 4 YOLO11-Seg 训练与导出  -> 环境: grasp_train 或 远程5070Ti
│       └── 03_inference_deploy\             # Stage 5 ONNX 两段式真机抓取    -> 环境: msdk
├── tutorials\                               # 【业务线 ③：原厂 SDK 与自建课程】 -> 环境: msdk
│   ├── vendor_sdk\                          # 原厂双臂 SDK + 官方全部示例与文档 [各自独立 .git，主仓忽略]
│   │   ├── Alicia-M-SDK\
│   │   └── Alicia-D-SDK\
│   └── my_courses\                          # 个人实战课程脚本 (01 / 02a / 02b / 02c) 与笔记
├── remote_train\                            # 【业务线 ④：远程 RTX 5070 Ti 联机桥接】 -> 工具: 全局 zzz CLI
│   ├── README.md                            # 本机 zzz CLI + Ubuntu 5070 Ti 多环境对齐指南
│   ├── configs\                             # Tailscale/Token 模板 (local 私密配置自动忽略)
│   ├── jobs\                                # 远程任务提交模板 (YOLO11-Seg 等)
│   └── scripts\                             # 联机体检、一键推数据/提训练/拉回权重归位脚本
├── hardware\                                # 【共享硬件底座】
│   ├── configs\safety_limits.yaml           # 上位机与所有部署脚本唯一共用的安全限位与 MIT 增益表
│   ├── calibration\                         # 手眼外参、动力学SysID档案、原始样本、A4标定板
│   ├── urdf\ & manuals\                     # URDF 与硬件手册
├── shared\
│   └── env_guard.py                         # 运行时环境自检拦截器 + 统一路径常量
├── workspaces\                              # 【防错工作区与双击启动器】
│   ├── 00_robotic_all.code-workspace        # 全景总控多根工作区
│   ├── 01_studio.code-workspace             # 上位机专属窗口 [msdk]
│   ├── 02_grasp.code-workspace              # 目标抓取专属窗口 [采图/部署=msdk, 训练=grasp_train]
│   ├── 03_tutorials.code-workspace          # 原厂与自建教程窗口 [msdk]
│   ├── 04_remote_train.code-workspace       # 远程 5070 Ti 联机窗口 [zzz + C:\AGY\zzz-train]
│   └── launchers\                           # 一键防错 .bat (GBK+CRLF) 与 run_task.ps1
├── runtime_logs\                            # 统一运行日志收口目录 [Git 忽略]
└── docs\                                    # 工程文档、SOP、实验记录表与历史归档
```

---

## 二、3 套本机环境快速核对（防用错环境）

| 环境 | 解释器 / 命令 | 负责任务 |
| :--- | :--- | :--- |
| **`msdk`** | `C:\AGY\Miniconda3\envs\msdk\python.exe` | 上位机 V4、双臂真机控制、原厂 SDK 与自建课程、D405 采图、ONNX 真机抓取部署 |
| **`grasp_train`** | `C:\AGY\Miniconda3\envs\grasp_train\python.exe` | 本机 RTX 3060 轻量试训 YOLO11-Seg、导出 ONNX、本机数据标注 |
| **`zzz`** | 全局命令 `zzz`（`uv tool` 独立隔离） | 向远程 Ubuntu 24.04 + RTX 5070 Ti 推送数据集、提交训练、拉回模型权重 |

---

## 三、最省心的日常用法

- **图形化/零记忆启动**：直接双击 `C:\Robotic\workspaces\launchers\00_防错启动总菜单.bat`（或对应的单项 `.bat`）。
- **分任务打开编辑器窗口**：在编辑器中打开 `C:\Robotic\workspaces\` 下对应业务线的 `.code-workspace`，每个窗口标题栏与解释器自动绑定正确环境。
- **一键体检 3 套环境**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\workspaces\launchers\run_task.ps1 env-check
  ```
- **运行全套离线验收测试**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\workspaces\launchers\run_task.ps1 test-all
  ```

---

## 四、Git 备份原则

- **自动进 Git**：`apps/studio/`、`projects/*/01~03/{configs,scripts}/`、`tutorials/my_courses/`、`remote_train/`（不含 `*.local.yaml`）、`hardware/`、`shared/`、`workspaces/`、`docs/`、`AGENTS.md`。
- **自动忽略（不进 Git）**：`tutorials/vendor_sdk/`、`runtime_logs/`、`raw/`、`processed/`、`checkpoints/`、`logs/`、`models/`、`*.pt`、`*.onnx`、`*.npy` 等大体积数据与权重。
- 详细 Git 操作见 [docs/git_workflow.md](docs/git_workflow.md)。
