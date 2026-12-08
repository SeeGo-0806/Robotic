# Robotic 机械臂项目工作区

本目录用于统一管理 **Alicia-D（示教臂）+ Alicia-M（操作臂）+ RealSense D405 + 60 点电子皮肤** 项目的 **仿真上位机 → 数据采集 → 模型训练 → 真机安全部署** 全流程文件，适配 **GitHub 版本备份**。

## 目录结构（已模块化整理）

```text
C:\Robotic\
├── launch_studio.py                         # 【一键启动】实验室上位机 V3 根目录统一入口 [Git 跟踪]
├── studio/                                  # 【独立上位机工程包：MuJoCo 仿真 + 真机安全控制】 [Git 跟踪]
│   ├── core/
│   │   └── safety_guard.py                  # 仿真 & 真机统一安全护栏（软限位/防撞桌/自碰穿模/防乱飞/急停）
│   ├── sim/
│   │   ├── scene_builder.py                 # 官方 Alicia-M v1.2 + 高摩擦平指垫抓取物理 + Sim-to-Real 工作台
│   │   └── sim_workers.py                   # 500Hz 平滑插补物理进程 + 实时安全监测 + 480×360 双模相机渲染
│   ├── tactile/
│   │   └── finger_tactile.py                # Link7/Link8 1:1 真实轮廓 0.5mm 压触热力图（仿真/真机通用）
│   ├── ui/
│   │   └── studio_app.py                    # 主控面板（顶部安全横幅 + 急停 E-Stop + 视觉点选 + 一键抓取）
│   └── tests/
│       └── test_grasp_and_safety.py         # 真物理抓取抬升 & 安全护栏自动化验收测试
├── 01_data_collection/                      # 【模块一：数据采集】
│   ├── configs/                             # 采集配置（双臂串口、相机帧率等）           [Git 跟踪]
│   ├── scripts/                             # 数据采集、质检、格式转换脚本               [Git 跟踪]
│   ├── raw/                                 # 原始采集数据（按 YYYYMMDD_任务名_v1 存放） [Git 忽略]
│   └── processed/                           # 清洗/预处理后的训练集                      [Git 忽略]
├── 02_model_training/                       # 【模块二：模型训练】
│   ├── configs/                             # 模型与训练超参数配置（YAML / JSON）        [Git 跟踪]
│   ├── scripts/                             # 训练启动、断点续训、离线评估脚本           [Git 跟踪]
│   ├── checkpoints/                         # 训练产出的权重文件                         [Git 忽略]
│   └── logs/                                # 训练日志与可视化缓存                       [Git 忽略]
├── 03_inference_deploy/                     # 【模块三：推理部署】
│   ├── configs/
│   │   └── safety_limits.yaml               # 仿真 & 真机共用安全配置（软限位/防撞桌/限速/安全停泊姿态）
│   ├── scripts/                             # 导出的安全加固版真机执行脚本               [Git 跟踪]
│   └── models/                              # 精选待部署的最终权重                       [Git 忽略]
├── hardware/                                # 【硬件标定与手册】                         [Git 跟踪]
│   ├── calibration/
│   │   └── workbench_sim2real.yaml          # 仿真与真机工作台对齐标定参数（base_link / P1~P4 锚点）
│   ├── urdf/                                # 机械臂 URDF / 运动学配置
│   └── manuals/                             # 硬件手册、接线图、串口说明
├── docs/                                    # 【工程文档与实验追踪】                     [Git 跟踪]
│   ├── windows_lab_setup_sop.md             # Windows 环境安装与脱离上位机操作 SOP
│   ├── experiment_log.md                    # 采集-训练-部署对应关系实验记录表
│   ├── git_workflow.md                      # GitHub 关联与日常更新/备份命令速查
│   └── quickstart_dual_arm.md               # 双臂与 D405 官方示例速查
└── my_examples/                             # 【纯粹自学示例与个人学习笔记】             [Git 跟踪]
    ├── 01_native_sdk_guide.py               # 第 1 课：原厂 alicia_m_sdk 8 个核心方法逐行精讲（已真机验证通过）
    ├── virtual_alicia_m.py                  # 轻量离线虚拟操作臂（供第 1 课脱离真机练习）
    └── notes/                               # 个人学习笔记与原厂 API 速查表
```

## 快速启动上位机与自动化验收

```powershell
conda activate msdk

# 1. 启动可视化实验室上位机 V3（同时弹出原生 MuJoCo 3D 工作台 + 安全主控台）
python C:\Robotic\launch_studio.py

# 2. 运行真物理抓取抬升 & 安全护栏自动化验收测试
python C:\Robotic\studio\tests\test_grasp_and_safety.py
```

## 命名规范与 Git 备份原则

1. **所有新建文件夹和文件名用纯英文 + 下划线**，避免中文和空格（例如 `20261206_pick_cube_v1`）。
2. **自动进 Git**：`launch_studio.py`、`studio/`、`01~03` 中的代码与配置、`hardware/`、`docs/`、`my_examples/`。
3. **自动忽略（不进 Git）**：`sdk/`、`.vscode/` 以及 `raw/`、`processed/`、`checkpoints/`、`logs/`、`models/` 中的大体积数据与权重。
4. 详细 Git 操作命令请见：[docs/git_workflow.md](docs/git_workflow.md)。
