# 项目交接文档（2026-12-08）— Alicia-M 实验室上位机 V3.2 真机联调前交接

> 本文件供新对话窗口快速接手全部上下文，避免重复排查环境、硬件参数和已解决的架构细节。

---

## 1. 当前进展里程碑

1. **开发环境与官方 SDK 已全部就绪**：
   - Windows 单 C 盘，纯英文路径 Conda：`C:\AGY\Miniconda3`，环境名 **`msdk`**（Python `3.11.18`）。
   - 已 editable 安装 `Alicia-D-SDK` (`6.1.0`)、`Alicia-M-SDK[all]` (`1.1.1rc2`)，并安装 `synria-robocore 2.5.0rc4`、`synriard 1.2.4`、`pyrealsense2 2.59.2`、`opencv-python 5.1.0`、`mujoco 4.1.0`、`trimesh`、`scipy`、`matplotlib`、`pillow`、`pyyaml`。
   - VS Code 工作区解释器已通过 `C:\Robotic\.vscode\settings.json` 绑定至 `C:\AGY\Miniconda3\envs\msdk\python.exe`。
   - Git 仓库：`C:\Robotic` → `https://github.com/SeeGo-0806/Robotic.git`（GitHub Desktop 负责推送，CLI 在 `C:\Program Files\Git\cmd\git.exe`）。

2. **真机基础验证已 100% 通过**：
   - **2026-12-08 真机实测 `C:\Robotic\my_examples\01_native_sdk_guide.py` 完全成功**（连接、`initialize_mit_gains`、关节移动、FK、IK 下探、夹爪开合、`go_home` 均一次通过，已登记至 `docs/experiment_log.md` `EXP-002`）。
   - `C:\Robotic\my_examples\` 冗余文件（`archive/`、`launch_mujoco_studio.py`、`__pycache__/`、`logs/`）已清理干净。

3. **自研可视化上位机 V3.2（仿真端已全部验收通过）**：
   - 统一启动入口：`C:\Robotic\launch_studio.py`
   - 核心架构（3 进程隔离零卡顿：Tkinter 主控 + MuJoCo 500Hz 物理与 3D 窗 + 独立 480×360 双视角相机渲染）：
     - `studio/core/safety_guard.py` + `03_inference_deploy/configs/safety_limits.yaml`：软角度限位、桌面防撞 Z-floor、实时撞桌/穿模/自碰警报、真机限速 (`default=20, max=35`)、MIT 刚度/阻尼安全区间 (`kp<=200, kd>=1.0`)、单步跳变 `>20°` 自动余弦分步插补、断开/退出前安全停泊、`Esc` 一键急停。
     - `studio/core/trajectory_planner.py`：默认 **`MoveL` 笛卡尔直线** + **`Arch` 门型抬移** + **`MoveJ` 6轴时间同步**，全路径中间点安全预检 + 3D 场景 24 点青色路径预览。
     - `studio/sim/scene_builder.py` + `studio/sim/sim_workers.py`：高摩擦平直硅胶指垫（已解除官方 XML `5N` 力矩限制，三个桌面物体均可稳定抓起抬升 13+ cm 与 `MoveL` 水平搬运）、精确逆动力学重力补偿 (`mj_step1` → `qfrc_applied = qfrc_bias` → `mj_step2`，可随时开关)、真实 `MIT`（实时联动面板 `Kp/Kd`）与 `PV`（高刚度）物理差异、1:1 零滞后 3D 绿球牵引（支持「垂直向下 / 锁当前姿态」、绿/黄/红变色防撞吸附、自动屏蔽连杆误拖弹簧外力）。
     - `studio/tactile/finger_tactile.py`：基于真实 `Link7.STL` / `Link8.STL`（`60.0×43.3 mm`）1:1 外轮廓与 0.5 mm 压触热力图（Blit 零卡顿，预留 `from_real_60pt_values` 接口直接对接 Synria `tactile_sdk` 60 点电子皮肤）。
     - `studio/ui/studio_app.py`：顶部绿/黄/红全局安全横幅 + 急停按钮、左侧上 68% 双画幅 480×360 相机（Click-to-Pick 3D 反投影）+ 下 32% 紧凑压触热力图、右侧单页滚动面板（含 8 行独立垂直滚动条 `Treeview` 路点编排表格，支持双击单步试跑、切行模式、调序、JSON 存取、导出安全加固版 `alicia_m_sdk` 真机脚本）。
   - 自动化验收测试：`C:\Robotic\studio\tests\test_grasp_and_safety.py`（全部 PASS）。

---

## 2. 实验室硬件与标定清单

| 设备 | 参数 |
| :--- | :--- |
| **操作臂（Follower）** | Alicia-M，串口 **`COM9`**（断电时可能重枚举为 `COM8`），SN `AMFS-261019-48W6ML`，HW `1.0.2`（对应 `synriard` **`v1_2`**），FW `1.0.8`，标准版夹爪，默认 `MIT` 模式 |
| **示教臂（Leader）** | Alicia-D 强力版，串口 **`COM7`**，SN `ADLX2610279J388F`，HW `1.1.0`，FW `6.1.2`，50mm 夹爪 |
| **深度相机** | Intel RealSense D405，SN `261922276712`，FW `5.17.0.10`（Python 取流前需关闭桌面 `RealSense.Viewer.exe`） |
| **压触传感器** | Synria 官方 60 点电子皮肤（`tactile_sdk`，Modbus RTU，单位 `mN`；运行 SDK 前需关闭 `Synria Desk`） |
| **Sim-to-Real 工作台标定** | `C:\Robotic\hardware\calibration\workbench_sim2real.yaml`（`base_link=(0,0,0)`，`P1~P4` 标定锚点） |
| **安全护栏配置** | `C:\Robotic\03_inference_deploy\configs\safety_limits.yaml` |

---

## 3. 下一阶段核心任务（新窗口直接继续）

用户接下来将**在真机上联调并检测自研上位机 `C:\Robotic\launch_studio.py`**，重点关注：
1. **首次真机接入检查**：
   - 关闭 `Synria Desk`，启动 `python C:\Robotic\launch_studio.py`，选择「真机 SDK (`COM9`)」点击「切换/连接」；
   - 验证连接瞬间是否正确读回真机当前关节角与夹爪值、不发生任何跳变/乱飞，且默认速度自动降至 `20`、`Kp=120`、`Kd=2.0`。
2. **真机核心功能逐项验证与排错**：
   - 单关节微调、安全回零、悬停预备、急停 (`Esc`)、路点记录与 `MoveL`/`Arch`/`MoveJ` 回放、导出真机 `.py` 脚本执行；
   - 如在真机联调中发现串口频率、IK 坐标偏置（`grasp_center` vs 原厂 `tool0`）、D405 真机实时画面接入或 `tactile_sdk` 真机 60 点压触实时接入需求，直接基于 `studio/` 模块化代码迭代。
3. **后续学习路线**：
   - 真机上位机联调稳定后 → 接入 D405 实测画面 + 60 点真机压触 → 进入 `01_data_collection/`（录制规范数据集）→ `02_model_training/` → `03_inference_deploy/`。

---

## 4. 必须持续遵守的全局约束

- **全局存储规则**（`C:\Users\张梦茹\.gemini\config\rules\local-storage-policy.md`）：纯英文无空格路径；禁动个人/微信/驱动/上位机保护区；大文件（数据集/权重）严禁进 Git；非明确临时文件删除前须经用户确认；`.bat` 脚本使用 GBK + CRLF。
- **物理机械臂安全规则**（`physical_robot_safety.md`）：真机调速不超过安全上限（默认 `<=0.50 rad/s`）、余弦平滑插补、断电/退出前先平滑停泊不悬空卸力、保持电机心跳防看门狗掉线、警惕夹爪长时高压过热。
- **代码风格**：所有控制逻辑尽量贴合原厂 `alicia_m_sdk` API，便于从离线脚本无缝迁移真机。
- **历史待确认事项（未删）**：之前遗留的两个旧安装包 `C:\AGY\installers\Miniconda3-latest-Windows-x86_64.exe` (155 MB) 与 `C:\Users\张梦茹\Downloads\GitHubDesktopSetup-x64.exe` (275.6 MB) 尚未经用户确认，勿擅自删除。
