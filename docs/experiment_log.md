# 机械臂实验记录表（数据采集 / 模型训练 / 推理部署）

2026-12-23 · [064 独立复核](reviews/R06_061_CODEX.md)。061–063 仅 Windows 离线签收，44 个进程正常退出，11 份保护文件一致。04 现为离线合成及回放，M2 保持锁定，未放行运动或 P3。

2026-12-23 · [059 R06-B2 离线开发（待复核）](reviews/R06_B2_DEVELOPMENT_REPORT.md)。完成真实控制器工作区切换、代际准入、软件取消确认与反馈/姿态重验。修复前 `B2-1`/`B2-2` 仍继续发帧 `121`/`259` 帧并回调 `True`，修复后均 `0` 帧并回调 `False`；新增专项 12/12 与 Studio 门禁 3/3，控制器基线 18/12/44、动力学 1,501 帧、核心与 Studio 相关回归及 `compat_056` 全通过，11 份受保护文件摘要不变。未接设备，未进入 Ubuntu 或 P3。

2026-12-23 · [057 R06-A 离线签收](reviews/R06_A_ACCEPTANCE_057.md)，[B1 无窗口仿真复测](reviews/R06_B_WORKSPACE_057.md) 5/5、调度 8/8。未接设备，未进入 P3。

2026-12-22 · [056 R06-A 最终补修](reviews/R06_A_FINAL_056.md)。回零补偿开关对照、18 项核心与 6 项界面专项通过。旧摘要仅两项硬限强化差异。现役配置不变，未接设备。

2026-12-22 · [054 R06-A 补修离线复测](reviews/R06_A_SUPPLEMENT_054.md)。核心专项 15/15，Studio 调度 3/3，原 053 危险路径在源码和临时安装核心均拒绝。11 份现役输入不变，未接设备。

2026-12-22 · [052 R06-A 离线自测](reviews/R06_A_TABLE_RECOVERY.md)。冻结模型原 14 点中 10 点违规，修复后两种开关均第 4 段拒绝。新增 12 项源码和临时包均通过。夹紧后仿真显式脱离，未接实机。050/051 的安全结论待重审。

2026-12-21 · [051 R06 wheel 验收](reviews/R06_WHEEL_WINDOWS.md)。Windows 1.0.2 干净安装、升级、设备模拟与模板回归通过。两次构建内容一致。Ubuntu 与 P3 保留。

2026-12-21 · [050 R06 桌高保护](reviews/R06_TABLE_GUARD.md)。配置失效阻断、工作区和规划离线复核通过。11 项专项，控制器 18/12/44，硬件文件摘要不变。未接设备，未启动 P3。

2026-12-21 · [049 Studio 与 Replay 验收](reviews/P2_03_STUDIO_REPLAY.md)。Windows 主页、CLI、干净安装、回放与失败边界离线复测通过，48 份原始记录文件摘要未变。证据在 `runtime_logs/p203_048/`。桌高风险 R06 仍在，未做真机和 Ubuntu 验收。

2026-12-20 · [P2-03 标准实验模板与一键 CLI](reviews/P2_03_EXPERIMENTS.md)。046 原 wheel 新环境与 msdk 各 15/15；关节、夹爪模板移植复算通过。异构模拟臂换装与拒绝路径符合预期。证据在 `runtime_logs/p203_047/`。未执行 Ubuntu 和真机实验。

2026-12-20 · [Ubuntu 24.04 同轮次安装准备](reviews/P2_01_UBUNTU_PREFLIGHT.md)。同一 wheel 的准备、解压、错误平台拒绝、损坏与旧输出保护已验。证据在 `runtime_logs/p201_046/`。未运行 Ubuntu 安装或实机。

2026-12-20 · [P2-02 控制器离线验收](reviews/P2_02_04_CONTROLLER_INTEGRATION.md)。迁移前后 18/12/44 三组一致，安装版复算 1,501 帧一致，P0 离线 208 项通过，2 项待验。P1 两算法各 18 条两遍一致。见 `runtime_logs/p202_045/`。未运行真机。

2026-12-20 · [动力学档案和 FK 数值复核](reviews/P2_02_04_DYNAMICS_FK.md)。合成 1,501 帧三路输出逐字节一致，18/18、12/12、44/44 回归通过。未连接设备。证据在 `runtime_logs/p202_044/`。

2026-12-20 · [P2-02 第 4 项队列独立化](reviews/P2_02_04_QUEUE_SLICE.md)。原实现摘要相同，前后 18/18、12/12、44/44。核心独立探针通过。日志在 `runtime_logs/p202_043/`，控制器仍在 Studio。

2026-12-20 · [P2-02 第 4 项取消和停泊离线修复](reviews/P2_02_04_CANCEL_PARK_FIX.md)。原矩阵 14/18 → 18/18，新增边界 12/12，相关回归 44/44，部分用例重叠。保留原始失效证据。无真机、无迁移，整项未签收。

2026-12-20 · [P2-02 第 4 项，控制器离线基线](reviews/P2_02_04_CONTROLLER_BASELINE.md) 未签收。基础 14/14，故障 0/4。跨线程取消后仍发帧，停泊无新读数仍确认。内存预演结果相同，保留原代码。完整命令已复跑，证据在 `runtime_logs/p202_041/`。

2026-12-20 · [P2-02 第 3 项 Synria 离线签收](reviews/P2_02_03_SYNRIA_ACCEPTANCE.md)。本机假读数复现失读误报在线，修复后区分有效全零与无效占位。两指 8 组输出一致，源码及隔离安装各 10/10。未验证真机压力精度和同步。

2026-12-20 · [P2-02 第 3 项 D405 离线签收](reviews/P2_02_03_D405_ACCEPTANCE.md)。假 SDK 和隔离安装验证通过。停流后旧帧已失效。未连接相机或验证真实同步。

2026-12-20 · [P2-02 第 2 项](reviews/P2_02_02_PLANNING_ACCEPTANCE.md)离线回归 123/123，Windows 临时环境安装 9/9。MuJoCo 仿真结果独立记录，未进行真机实验。

2026-12-20 · [P1-03 合成回放](reviews/P1_03_REPLAY_BASELINE.md)及 [P2-02 第 1 项 M2](reviews/P2_02_01_M2_ACCEPTANCE.md)离线通过。旧清单配置失配，未覆盖原件。

2026-12-20 · [P1 离线验收 034–036](reviews/P1_OFFLINE_034.md)。M1 临时档案、坐标与时序、记录器合计 13 项测试通过。`offline_c7e853aa9e2d` 中一例定位成功、四例按预期拒绝、一例模拟中断。无真实抓取或新采集，不计入科研成功率。

2026-12-20 · [P2-01 Windows 独立安装签收](reviews/P2_01_ACCEPTANCE.md)。robot-core 1.0.1 普通安装 8/8，P0 回归 210/210，触觉 Mock 5 条另计。无真机实验，Linux 待验。

2026-12-20 · [P0-03D 离线签收](reviews/P0_03D_ACCEPTANCE.md)。Codex 接管修复并自复核。210/210 通过，触觉 Mock 5 条另计，两项线程检查各重复 5 次通过。无真机实验。

2026-12-19 · P0-03C [第四轮离线签收](reviews/P0_03C_ACCEPTANCE.md)。Codex 复跑 190/190，超时对照探针连续三轮 4/4。触觉 Mock 自检 5 条另计。未连接硬件、未进行真实实验。

2026-12-19 · P0-03B [第四轮离线签收](reviews/P0_03B_ACCEPTANCE.md)。Codex 复跑 146/146，触觉 Mock 自检 5 条另计。019 的组合夹爪接管和准备期取消探针连续 4 轮通过。未连接硬件、未进行真实实验。

2026-12-18 · P0-03A [第三轮离线签收](reviews/P0_03A_ACCEPTANCE.md)。Codex 独立复跑 7 组 70/70、两份探针 15/15。另查默认回退拒绝 5/5、触觉 Mock 自检 5 条。未连接设备，未新增真实实验。驱动队列和退出清理另验。

2026-12-18 · P0-02 离线验收。派工前模拟相机和触觉同时返回 offline，旧接口总值为 True。保留旧接口可选语义，改用明确需求后必需项失效阻断任务。Antigravity 实现通用声明和初版检查，Codex 合并连接与运行判定、修复超时及回收边界、接入项目并独立复核。msdk 从 runtime_logs 用绝对路径运行[设备需求 11/11](../packages/robot_core/tests/test_device_requirements.py)、[入口 7/7](../projects/grasp/03_inference_deploy/scripts/test_task_admission.py)、核心 3/3、架构 7/7、夹爪 12/12、V6 4/4，另运行 `collect_tactile_grasp_bench.py --mock --self-test` 生成临时样本 5 条。相机断流、抓取缺触觉时未调用运动、抓取、释放或停泊，健康扫描调用一次运动。未连接真机，未测 Ubuntu、新机械臂或 GPU 性能。

2026-12-18 · P0-01 离线工程验收。Antigravity 在桌面会话实现，Codex 复测。派工前独立探针 16 项有 8 项误报，修复后无误报。将工作区原适配器（SHA-256 `B0FCE14E73B088C4C3B2E6C56F8F00AC8FCF24673E9BA02AB870E346F493B75A`）的旧方法在独立进程内存中替换回去，运行[同一测试](../packages/robot_core/tests/test_alicia_gripper_semantics.py) 12 项失败 8 项，修复后 12/12 通过。核心 3/3、架构 7/7、V6 4/4 通过，V6 无 CUDAExecutionProvider。复现入口见[工作区地图](WORKSPACE_MAP.md)和[路线图第 10 节](ROBOTIC_ROADMAP.md)。无真机操作，不代表夹爪物理到位或控制台失败提示已修复。

2026-12-18 工程回归 ARCH-01 已通过 7 组离线检查，详见 [交接记录 002](HANDOFF.md)。无新增真机试次或训练。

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
| EXP-007 | 2026-12-23 | 压触自适应力控 V3 (`fingertip_grasp_stop_v3`) + P0–P2/R06 底座真机夹爪实测验收 | `projects/grasp/01_data_collection/raw/tactile_grasp_bench/` | 27 | `hardware/calibration/tactile_grasp_profile.yaml` (`fingertip_grasp_stop_v3`) | `packages/robot_core/robot_core/force_control.py` | 离线 44/44 进程通过（067/069 收口）后，负责人现场使用上位机真机多轮实测 V3 压触抓取：**多个物体均在刚达到可抓取状态时灵敏锁停、不再过压**，无异常抖动；以此版本为稳定底层基线，下一步推进 V6 视觉悬停与自动抓取联调 |
| EXP-008 | 2026-12-23 | Grasp V6 封板真机验收（RTX 3060 DirectML 实时识别 + 压触 V3 多帧中值夹稳闭环 + `back` 复位） | —（复用 `EXP-005` 权重与 `EXP-007` 压触 V3 基线） | — | `projects/grasp/03_inference_deploy/configs/grasp_deploy_config.yaml` (`grasp_depth=22mm`) | `03_inference_deploy/models/grasp_v1_yolo11s.onnx` | 真机实测 `block`/`stone` 两段式悬停丝滑精准、运动期 GPU 实时识别正常、`pick block#1` 双指均衡稳抓（`L=253mN R=234mN`）并成功悬空抬升（`F=238mN`）；接入 5 帧中值防抖夹稳实证、`back` 复位指令与纯净 4:3 画面，全套回归通过，正式封板为跨项目可复用基线（见 `V6_CAPABILITY_AND_REUSE_GUIDE.md`） |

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

### 2026-12-23 · 066 离线预检

[独立复核](reviews/R06_065_CODEX.md)记载 L0 阻断与合成力控反例。未联机。

### 2026-12-23 · 068 力控复核

[067 反例、27 条历史曲线和 44 个隔离进程](reviews/R06_067_CODEX.md)。未经真机验证。

### 2026-12-23 · 071 压触 V3 真机实测通过（EXP-007）

负责人现场通过 Studio 上位机实测新版压触力控 V3（多物体连续验证），在可抓取瞬间灵敏停压、无过压继续加 mN 现象；确立当前 `robot_core` + Studio + 压触 V3 为稳定底座基线，下一步清理冗余临时测试文件并推进 V6 视觉悬停与抓取验证。
