# 机械臂实验记录表（数据采集 / 模型训练 / 推理部署）

每次采集数据、训练模型或真机测试后，在下面追加一行记录，方便随时回溯和 Git 同步。

## 实验总表

| 编号 | 日期 | 任务名称 | 原始数据目录 (`01_data_collection/raw/`) | 采集条数 | 训练配置 (`02_model_training/configs/`) | 权重目录 (`02_model_training/checkpoints/`) | 真机成功率 / 现象备注 |
| :--- | :--- | :--- | :--- | ---: | :--- | :--- | :--- |
| EXP-001 | 2026-12-03 | 示例：抓取方块 (`pick_cube`) | `20261203_pick_cube_v1` | 50 | `act_pick_cube_v1.yaml` | `pick_cube_act_20261203_v1` | 待测试 |

---

## 硬件环境备忘

- **上位机软件**：Synria Desk（运行 Python SDK 前需先关闭，避免串口被占用）
- **示教臂（Leader）**：Alicia-D 示教臂 [强力版]
  - 串口：`COM7` | 序列号：`ADLX-261027-9J388F` | 固件：`6.1.2` | 硬件：`1.1.0`
  - SDK：`alicia_d_sdk`（源码：`C:\Robotic\sdk\Alicia-D-SDK`）
- **操作臂（Follower）**：Alicia-M 操作臂
  - 串口：`COM9` | 序列号：`AMFS-261019-48W6ML` | 固件：`1.0.8` | 硬件：`1.0.2`（对应 URDF `v1_2`）
  - 夹爪：`标准版` | 当前控制模式：`MIT`
  - SDK：`alicia_m_sdk`（源码：`C:\Robotic\sdk\Alicia-M-SDK`）
- **相机**：Intel RealSense D405（序列号 `261922276712`，固件 `5.17.0.10`；查看工具：桌面 `RealSense.Viewer.exe`，Python 库：`pyrealsense2` + `opencv-python`；使用 Python 取流前需关闭 `RealSense.Viewer`）
- **串口驱动**：WCH CH341 / CH343（驱动目录：`C:\WCH.CN`）
- **Python 环境**：Miniconda3（`C:\AGY\Miniconda3`），环境名 `msdk`（Python 3.11）
- **硬件配置文件**：`01_data_collection/configs/hardware_dual_arm.yaml`
- **注意事项**：每次更换相机位置或机械臂底座后，记得重新做标定并更新 `hardware/calibration/`。
