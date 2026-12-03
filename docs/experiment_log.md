# 机械臂实验记录表（数据采集 / 模型训练 / 推理部署）

每次采集数据、训练模型或真机测试后，在下面追加一行记录，方便随时回溯和 Git 同步。

## 实验总表

| 编号 | 日期 | 任务名称 | 原始数据目录 (`01_data_collection/raw/`) | 采集条数 | 训练配置 (`02_model_training/configs/`) | 权重目录 (`02_model_training/checkpoints/`) | 真机成功率 / 现象备注 |
| :--- | :--- | :--- | :--- | ---: | :--- | :--- | :--- |
| EXP-001 | 2026-12-03 | 示例：抓取方块 (`pick_cube`) | `20261203_pick_cube_v1` | 50 | `act_pick_cube_v1.yaml` | `pick_cube_act_20261203_v1` | 待测试 |

---

## 硬件环境备忘

- **上位机软件**：Synria Desk
- **相机**：Intel RealSense（查看工具：桌面 `RealSense.Viewer.exe`）
- **串口驱动**：WCH CH341 / CH343（驱动目录：`C:\WCH.CN`）
- **注意事项**：每次更换相机位置或机械臂底座后，记得重新做标定并更新 `hardware/calibration/`。
