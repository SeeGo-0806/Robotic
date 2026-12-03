# Robotic 机械臂项目工作区

本目录用于统一管理机械臂项目的 **数据采集 → 模型训练 → 推理部署** 全流程文件，适配 **Synria Desk 上位机** 与 **GitHub 版本备份**。

## 目录结构

```text
C:\Robotic\
├── 01_data_collection/          # 【模块一：数据采集】
│   ├── configs/                 # 采集配置（相机分辨率、帧率、机械臂端口等） [Git 跟踪]
│   ├── scripts/                 # 数据采集、质检、格式转换脚本                 [Git 跟踪]
│   ├── raw/                     # 原始采集数据（按 日期_任务名 存放）          [Git 忽略]
│   └── processed/               # 清洗/预处理后的训练集                        [Git 忽略]
├── 02_model_training/           # 【模块二：模型训练】
│   ├── configs/                 # 模型与训练超参数配置（YAML / JSON）          [Git 跟踪]
│   ├── scripts/                 # 训练启动、断点续训、离线评估脚本             [Git 跟踪]
│   ├── checkpoints/             # 训练产出的权重文件（按 任务_日期_版本 存放） [Git 忽略]
│   └── logs/                    # 训练日志与可视化缓存                         [Git 忽略]
├── 03_inference_deploy/         # 【模块三：推理部署】
│   ├── configs/                 # 部署参数、关节限位与安全阈值                 [Git 跟踪]
│   ├── scripts/                 # 真机推理、控制与回放脚本                     [Git 跟踪]
│   └── models/                  # 精选待部署的最终权重                         [Git 忽略]
├── hardware/                    # 硬件相关资料                                 [Git 跟踪]
│   ├── calibration/             # RealSense 相机内参/外参、手眼标定结果
│   ├── urdf/                    # 机械臂 URDF / 运动学配置
│   └── manuals/                 # 硬件手册、接线图、串口说明
└── docs/                        # 文档与实验追踪                               [Git 跟踪]
    ├── windows_lab_setup_sop.md # 实验室 Windows 环境安装与脱离上位机操作 SOP
    ├── experiment_log.md        # 采集-训练-部署对应关系实验记录表
    ├── git_workflow.md          # GitHub 关联与日常更新/备份命令速查
    └── quickstart_dual_arm.md   # 双臂 (Alicia-D + Alicia-M) 与 D405 官方示例速查
```

## 命名规范建议（避免后期变乱）

1. **所有新建文件夹和文件名尽量用英文 + 下划线**，避免中文和空格（例如 `pick_cube`，不要用 `抓取方块 (1)`）。
2. **数据采集目录**（放在 `01_data_collection/raw/` 下）：
   - 格式：`YYYYMMDD_任务名_v版本`
   - 示例：`20261203_pick_cube_v1`
3. **模型权重目录**（放在 `02_model_training/checkpoints/` 下）：
   - 格式：`任务名_算法_YYYYMMDD_v版本`
   - 示例：`pick_cube_act_20261203_v1`
4. **每次完整实验后**，在 `docs/experiment_log.md` 里登记一行，记录「哪批数据 → 训出哪个权重 → 部署效果如何」，再用 Git 推送同步即可。

## Git 备份原则

- **自动进 Git**：所有代码、配置文件、标定参数、文档、实验记录表。
- **自动忽略（不进 Git）**：`raw/`、`processed/`、`checkpoints/`、`logs/`、`models/` 中的大体积数据与权重（已在 `.gitignore` 中配置好，防止超出 GitHub 100 MB 单文件限制）。
- **大文件备份建议**：原始数据集与精选权重建议定期备份到移动硬盘、网盘，或上传到 Hugging Face / ModelScope / Synria 云端。
- 详细 Git 操作命令请见：[docs/git_workflow.md](docs/git_workflow.md)。
