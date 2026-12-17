# 机械臂实验记录表（数据采集 / 模型训练 / 推理部署）

每次采集数据、训练模型或真机测试后，在下面追加一行记录，方便随时回溯和 Git 同步。

## 实验总表

| 编号 | 日期 | 任务名称 | 原始数据目录 (`01_data_collection/raw/`) | 采集条数 | 训练配置 (`02_model_training/configs/`) | 权重目录 (`02_model_training/checkpoints/`) | 真机成功率 / 现象备注 |
| :--- | :--- | :--- | :--- | ---: | :--- | :--- | :--- |
| EXP-001 | 2026-12-03 | 示例：抓取方块 (`pick_cube`) | `20261203_pick_cube_v1` | 50 | `act_pick_cube_v1.yaml` | `pick_cube_act_20261203_v1` | 待测试 |
| EXP-002 | 2026-12-08 | 真机原厂 SDK 8 步基础控制 (`01_native_sdk_guide.py`) | —（无采数） | — | — | — | 真机实测 100% 成功（连接/MIT增益初始化/关节移动/FK/IK下探/夹爪开合/安全回零均正常）；下一步：真机联调自研上位机 `launch_studio.py` |
| EXP-003 | 2026-12-08 | 底层 MIT V5.0 真机动力学辨识 (SysID) + 8 档贝叶斯自动寻优 (`run_mit_sysid_and_tune.py`) | —（标定落盘至 `hardware/calibration/dynamics_sysid.yaml` 与 `03_inference_deploy/configs/safety_limits.yaml`） | — | `dynamics_sysid.yaml` (`with_d405_tactile`) | `safety_limits.yaml` (`mit_speed_table`) | 15s 傅里叶 SysID 实测真实重力比例 `1.446× URDF`、静摩擦 `fc=[2.11, 0.78, 1.43, 0.35, 0.20, 0.13] N·m`（残差从 `0.833→0.383 N·m`，J2 $R^2=0.943$）；叠加无源全前馈 + Matérn-5/2 GP-BO 后 8 档全段得分：`11-15: 92.1 / 16-20: 92.5 / 21-25: 92.3 / 26-30: 91.5 / 31-35: 91.2 / 36-40: 90.8 / 41-45: 90.6 / 46-50: 89.9`，夹爪开合 Z 下坠全段 `0.00–0.12 mm` |
| EXP-004 | 2026-12-10 | V5.2 工业级 7 段限加加速度 S 曲线柔顺缓启引擎 (`smooth_motion.py` + `verify_scurve_soft_start.py`) | —（真机/仿真/导出脚本三端 1:1 统一） | — | `a_max=1.40 rad/s², j_max=4.50 rad/s³` | `smooth_motion.py` | 真机 `COM9` 高速 `speed=45` 全 6 轴大跨度往返实测：去程 **`92.9/100`**、返程 **`94.5/100`**（全 6 轴均 ≥90，J2=97/J3=96/J5=98），起步前 0.4s 大关节速度顿挫压至 **`0.34–0.91°/s`**、力矩增量 `1.1–3.1 N·m`，彻底根治高速起步卡顿甩抖 |
| EXP-005 | 2026-12-16 | D405 目标抓取 V1 (`YOLO11s-Seg` 实例分割 + 零泄露 7 Session 划分 + ONNX 导出) | `projects/grasp/01_data_collection/raw/20261210_grasp_v1` (`block/pen/cap/stone`) | 280（198/42/40） | `yolo11_seg_rtx3060.yaml` (`yolo11s-seg.pt`, 100 ep, RTX 3060) | `grasp_v1_yolo11s_best.pt` → `03_inference_deploy/models/grasp_v1_yolo11s.onnx` | 独立 Test 集（`S01_t1429`, 40 图 / 144 实例）闭卷盲评：**Box/Mask mAP50 = `0.9819`**、**Box mAP50-95 = `0.8897`**、**Mask mAP50-95 = `0.8250`**（`block=0.956 / stone=0.889 / pen=0.769 / cap=0.686`），无过拟合；已导出 ONNX 待真机 `--dry-run` 与两段式 Look-Again 实抓验收 |
| EXP-006 | 2026-12-17 | Layer 1 跨机底层底座 (`packages/robot_core`) + V5.4 最小充分力 50Hz 压触力控 (`COM8` #1/#2 + `COM9`) | —（实测标定写入 `hardware/calibration/tactile_grasp_profile.yaml`） | — | `packages/robot_core/configs/profiles/alicia_m_d405_synria.yaml` | `tactile_grasp_profile.yaml` | ① 定位并解决 Alicia-M FW108 M7 约 `10u` 帧间边沿触发死区（引入 `12u` 迟滞事件门控，10/10 精确跟踪）；② 真机海绵实测：`COM8` 双指 60 点 @ 62 Hz（零点 `0.0 mN`），在线辨识 $K_{\text{eff}}=7.34\text{ mN/u}$、应力集中 `0.15`、夹爪段 Z 下坠 **`0.42 mm`**；③ 结合实测规律将力控升级为「最小充分力原则」（轻硬物小接触面给小 mN，软物大包络按温和面压，滑移按需补力），并抽离纯无 UI `packages/robot_core` 三层解耦架构（全套 `3+13+3` 测试 100% 通过） |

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
- **电子皮肤（压触传感器）**：Synria 60 点双指电子皮肤（`COM8`，从站 `#1` 左指 / `#2` 右指，4 Mbps Modbus RTU @ ~62 Hz，型号 `XY001 V1.0.6`，配置文件：`packages/robot_core/configs/profiles/alicia_m_d405_synria.yaml`）
- **串口驱动**：WCH CH341 / CH343（驱动目录：`C:\WCH.CN`）
- **Python 环境**：Miniconda3（`C:\AGY\Miniconda3`），环境名 `msdk`（Python 3.11）
- **硬件配置文件**：`01_data_collection/configs/hardware_dual_arm.yaml`
- **注意事项**：每次更换相机位置或机械臂底座后，记得重新做标定并更新 `hardware/calibration/`。
