# Robotic 三方交接板

主仓 `C:\Robotic` · [项目规则](../AGENTS.md) · [任务与验收标准](ROBOTIC_ROADMAP.md)

## 每周巡查

Codex 每周一 09:00（本机东京时间）独立巡查，报告与给 Antigravity 的建议按日期保存在[架构巡查时间轴](../architecture_reviews/README.md)。巡查不改变开发卡状态，不自动向桌面会话发送消息。

## 当前协作方式（Antigravity 主力 + ChatGPT 协同）

- **Antigravity（主力开发与真机验证）**：直接操作本地 `C:\Robotic` 仓库、运行 `msdk`/`grasp_train` 测试与真机联调、维护文档同步与 Git 提交推送。
- **ChatGPT（算法推演、6D 位姿数学设计与方案共创）**：与负责人讨论新算法原理、数学公式、架构权衡与代码草案，由 Antigravity 落地到工程底座并完成测试与真机闭环。
- **Codex（按需独立架构巡查与复核）**：按需提供独立代码审查与边界巡查。

### 给 ChatGPT 的一键同步上下文（开新对话可直接复制粘贴）

```text
我们正在推进 Alicia-M 6-DoF 机械臂 + RealSense D405 + Synria 60点双指电子皮肤的研发，主仓 GitHub: SeeGo-0806/Robotic（本地 C:\Robotic，基线 tag: v6.0-grasp-baseline）。
由 Antigravity 作为本地主力开发与真机执行，你（ChatGPT）负责和我一起推演算法、数学与方案设计。

已封板且真机验证通过的现有底座（不要从 0 重做，也不改坏 V6 源码）：
1. Layer 1 `packages/robot_core/`：统一 `RobotPlatform.from_profile(yaml)`（真机 `alicia_m_d405_synria.yaml` / 零硬件 `mock_robot_dev.yaml`）、100Hz 7段S曲线、8档MIT增益表、SysID动力学前馈、压触自适应力控 V3（EXP-007 多物体实测通过，软物 140mN 灵敏锁停、搬运防滑）。
2. 手眼与安全标定：`hardware/calibration/workbench_sim2real.yaml`（D405 Eye-in-Hand HORAUD, RMSE=4.03mm; tool0=+150mm, grasp_center=+122mm）、`hardware/configs/safety_limits.yaml`（硬桌面底线 z>=15mm）。
3. Layer 3 `projects/grasp/03_inference_deploy/`（V6 封板）：RTX 3060 DirectML 实时识别（17.9ms）、可插拔 `BasePerceptionModel`、独立 6-DoF `BaseGraspPredictor`（输出标准 4×4 `GraspPose6D`，支持 `requires_detections=False` 跳过 YOLO 直接吃 RGB-D 点云）、通用 180°对称 6-DoF IK (`solve_hover_ik`)、5帧中值防抖独立压触夹稳实证 (`TactileHoldProof`)、`back` 人工核查复位。

详细接口清单见仓库 `projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md` 与 `packages/robot_core/README.md`。
接下来的新项目目标：在 `projects/` 下平行新建独立项目（如 6D 位姿估计与抓取），直接复用上述底座与 V6 接口。
```

## 当前交接

| 字段 | 唯一当前值 |
|---|---|
| 交接序号 | 073 |
| 任务 | 仓库整合封板（`v6.0-grasp-baseline`）：删除未落地的 `projects/auto_real2sim/` 与 4 个低频启动器，订正全仓 README/交接文档并推送 GitHub |
| 状态 | V6 封板收尾完成，全仓已清理并同步至远端 `origin/main`（标签 `v6.0-grasp-baseline`），随时可开启新项目（6D 位姿估计与抓取） |
| 下一位 | Antigravity 主力开发 + ChatGPT 协同推演（新项目优先复用 `robot_core` 与 V6 接口） |
| 下一步 | 开启 6D 位姿新项目前，先对照 [V6_CAPABILITY_AND_REUSE_GUIDE.md](../projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md) 盘点可复用模块，再在 `projects/` 下平行建项 |
| 证据 | [EXP-007、EXP-008](experiment_log.md) · [V6 复用指南](../projects/grasp/03_inference_deploy/V6_CAPABILITY_AND_REUSE_GUIDE.md) · [根目录 README](../README.md) |
| 边界 | 保留原路径不变（`packages/robot_core`、`apps/studio`、`projects/grasp`、`hardware`、`remote_train`、`workspaces`）；已删除 `projects/auto_real2sim/` 及低频启动器 `02`/`03`/`04`/`05` |

## 如何交接

1. 两边都在同一个主仓工作。先核对当前交接、相关文件内容及 `git status --short`。本机已有未提交改动和未跟踪文件，记录本卡前后差异，不清理他人工作。若当前请求只是咨询，不自行启动开发。
2. 轮到自己时先把“状态”改为开发中或复核中，写明本次范围，回读确认。交接前再次核对序号与写入范围。若另一方已更新，保留双方记录并先解决冲突。这是协作约定，没有文件锁。
3. 开发完成后，Antigravity 把证据追加到下方日志，更新顶部为“待复核 / Codex”，交接序号加一。不得替自己签收。若中途暂停，记录已做、未做与恢复点，保持当前负责人。
4. Codex 独立复测。退回时保留卡号，写最小失败例、预期、实际和复测命令，下一位为 Antigravity。通过时更新路线图清单与验收记录，再指定下一卡和负责人。每次移交递增序号。证据对应的代码已变化时重新验证。
5. 新方向由听到的一方记录在“项目决定”，注明影响哪些卡。旧决定被取代时保留历史。仅在科研目标、外部代价、不可逆变动或现场操作确实需要负责人决定时，汇总成一个问题，其他离线工作可继续。

## 项目决定

- 2026-12-23 · 负责人要求 Antigravity 准备真机分级验证，Codex 主持架构和独立复核，先交付今日首步。未授权联机或运动。

- 2026-12-23 · 负责人要求 Antigravity 立即整改真机实验前问题，由 Codex 直接派工、负责架构和独立复核。

- 2026-12-23 · 负责人准备做抓取或自动采集，担心改动影响既有上位机保护。按入口分别验收，保留 M2 真机锁，Stage 5 直调 SDK 需单独评审。

- 2026-12-23 · 负责人指定 R06-B2 由 Antigravity 主持开发，Codex 负责交付后独立离线复测。本卡由负责人转发提示词。

| 日期 | 来源 | 决定及影响 |
|---|---|---|
| 2026-12-20 | 负责人授权续接 036 | 保留模型和推理配置，完成 P1-03，按路线图继续可独立验收的 P2-02 离线部分。 |
| 2026-12-20 | 负责人授权续接 | 由 Codex 完成 P1-01 离线验证后推进 P1-02 离线记录，区分通过、拒绝与未验证。保留工作树，不启动真机或远程任务。 |
| 2026-12-20 | 负责人 | P2-01 由 Codex 直接开发、全面复测并按路线图签收，未实测平台单独列出。 |
| 2026-12-20 | 负责人 | P0-03D 由 Codex 直接接管、修复、复测与签收。Antigravity 通过 [V6 接口说明](../projects/grasp/03_inference_deploy/INTERFACES.md)了解变更，无需并行修改。 |
| 2026-12-19 | 负责人 | 保持现分工。若开发中途暂停，负责人明确通知后 Codex 可直接从当前卡接管，包括 D 的未完成工作。见[接管说明](reviews/ROBOTIC_DEVELOPMENT_HANDOVER.md) |
| 2026-12-18 | 负责人 | 先稳底座、减少跨项目返工。P0 → P2-01 → P1 离线保护用例 → P2-02 分批迁移。新实验及训练暂缓。恢复时间由负责人决定 |
| 2026-12-18 | 负责人 | Antigravity 主开发，Codex 主架构与独立复核，可按范围参与开发。需求、交付和退回意见由接收方记录，负责人不负责搬运聊天内容 |
| 2026-12-18 | 负责人 | 日常由负责人直接跟进 Antigravity，Codex 主要交流架构建议。明确委托开发时再直接派工、复核和退回。 |

## 交接日志（追加，不覆盖）

每次一段，格式为“序号、日期、卡号、交出方 → 接手方、文件及差异、工作目录和命令、预期与实际、未测项、恢复或回退办法”。大段报告用相对链接，禁止附密钥及原始数据。

- 001 · 2026-12-18 · Codex → Antigravity。只读核对主仓、交接序号和 P0-01 成因，CLI 正常返回。未启动夹爪修复。
- 002 · 2026-12-18 · ARCH-01 · Codex → Antigravity → Codex。指定新建 [静态边界测试](../packages/robot_core/tests/test_architecture_boundaries.py)。CLI 150 秒超时未回传完整报告，进程结束后已找到完整文件，未重派。SHA-256 为 `1BA46BCF241041F7FE4E46BD09A74FC89E18C4D840F1EBC004C693186B9D9096`。主仓 msdk 执行 `python -X utf8 -B packages/robot_core/tests/test_architecture_boundaries.py -v`，7/7 通过。独立临时反例定位 demo.py 第 2、3 行，忽略 studio_fake。只签收静态导入检查，不覆盖动态加载。可单独撤回该测试及文档引用，不影响运行代码。
- 003 · ARCH-01 已独立签收。P0-01 保持待开发，下一次派工使用新序号并检查现有文件，勿重做 ARCH-01。
- 004 · 2026-12-18 · P0-01 · Codex → Antigravity 桌面 → Codex。派工限定 AliciaMGripperAdapter.set_position 与独立假控制器测试。Codex 核对派工前后方法外源码行一致，澄清异步文档并[独立复测](experiment_log.md)。如需回退仅撤回本卡方法差异，保留失败用例及派工前其他改动。
- 005 · 2026-12-18 · P0-01 适配器与平台转发通过。R01 上层误报尚未完全关闭，V6 手动合爪输出及驱动反馈见 P0-03。下一卡 P0-02 尚未启动。
- 006 · 2026-12-18 · P0-02 · Antigravity 桌面交付核心声明、连接检查和测试，Codex 复核后统一判定、补故障回收与两个入口。详见[验收记录](experiment_log.md)。回退时先撤回两个入口的新调用，再撤回本卡核心增量，保留原工作区修改及离线反例。
- 007 · P0-02 软件范围通过。负责人确认六层目标、新项目一键建实验及 Ubuntu 与换臂移植，见[路线图 P2-03](ROBOTIC_ROADMAP.md)。下一卡 P0-03。
- 008 · 2026-12-18 · P0-03A · Antigravity → Codex。新增 [action_result.py](../packages/robot_core/robot_core/action_result.py)、[test_action_result.py](../packages/robot_core/tests/test_action_result.py) 与 [P0-03A 交付报告](reviews/P0_03A_DEVELOPMENT_REPORT.md)，修改 `__init__.py`、`interfaces.py`、`adapters/alicia_m.py`、`adapters/mock_sim.py`、`platform.py`、`packages/robot_core/README.md`。在 `C:\Robotic\runtime_logs` 用 msdk 运行 7 组离线回归全部通过：`test_action_result.py` 21/21、`test_alicia_gripper_semantics.py` 12/12、`test_device_requirements.py` 11/11、`test_architecture_boundaries.py` 7/7、`test_robot_core.py` 3/3、`test_task_admission.py` 7/7、`test_modular_grasp_stack.py` 4/4（CPUExecutionProvider）。未测真机与 P0-03B/C/D。可按报告第 13 节单独撤回本卡增量而不影响 P0-01/P0-02。
- 009 · 2026-12-18 · P0-03A · Codex → Antigravity（待负责人转发）。原 7 组通过，独立探针两次均 1/11 通过。无回调超时却判执行终态，明确拒绝却返回成功，非法输入在下发或改状态后才报错。详见[复核报告与复测命令](reviews/P0_03A_ENGINEERING_REVIEW.md)。未改业务代码，未测真机。
- 010 · 2026-12-18 · P0-03A · Antigravity → Codex。按 009 复核意见修复 R1–R3 并全部采纳 H1–H3（未改动 `p0_03a_review_probe.py`），修改 `action_result.py`、`interfaces.py`、`adapters/alicia_m.py`、`adapters/mock_sim.py`、`platform.py`、`tests/test_action_result.py` 与 [P0-03A 交付报告](reviews/P0_03A_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 复跑：Codex 独立探针 11/11 OK（原 1/11）、`test_action_result.py` 25/25 OK、`test_alicia_gripper_semantics.py` 12/12 OK、`test_device_requirements.py` 11/11 OK、`test_architecture_boundaries.py` 7/7 OK、`test_robot_core.py` 3/3 PASS、`test_task_admission.py` 7/7 OK、`test_modular_grasp_stack.py` 4/4 PASS（CPUExecutionProvider），剩余失败 0 项。未测真机与 P0-03B/C/D。回退范围同报告第 13 节。
- 011 · 2026-12-18 · P0-03A · Codex → Antigravity（待负责人转发）。原 69+11 全通过，增补 1/4。缺失轴值触发调速与提交调用，缺失超时先改 Mock 状态再报错，超大超时先提交再溢出。预期均为零副作用拒绝，见[二次复核与复测命令](reviews/P0_03A_REVISION_REVIEW.md)。
- 012 · 2026-12-18 · P0-03A · Antigravity → Codex。按 011 意见仅完善 R3 参数校验（未改动两份独立探针），区分必填与可选数值、拒绝必填与坐标元素为 `None`、在下发/状态变更前完成转换并按运行时 `threading.TIMEOUT_MAX` 检查超时上限；修改 `interfaces.py`、`adapters/alicia_m.py`、`adapters/mock_sim.py`、`tests/test_action_result.py` 与 [P0-03A 交付报告](reviews/P0_03A_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 复跑全部通过：首轮探针 11/11 OK、增补探针 4/4 OK（原 1/4）、`test_action_result.py` 26/26 OK、`test_alicia_gripper_semantics.py` 12/12 OK、`test_device_requirements.py` 11/11 OK、`test_architecture_boundaries.py` 7/7 OK、`test_robot_core.py` 3/3 PASS、`test_task_admission.py` 7/7 OK、`test_modular_grasp_stack.py` 4/4 PASS（CPUExecutionProvider），合计 85/85，剩余失败 0 项。未测真机与 P0-03B/C/D。回退范围同报告第 13 节。
- 013 · 2026-12-18 · P0-03A · Codex 正式签收。7 组 70/70、独立探针 11/11 与 4/4，另查默认回退 5/5、触觉 Mock 自检通过。R3 关闭，见[签收报告](reviews/P0_03A_ACCEPTANCE.md)。P0-03B 待开发。
- 014 · 2026-12-19 · P0-03B · Antigravity → Codex。新增 [command_queue.py](../apps/studio/drivers/command_queue.py)、[test_driver_queue_lifecycle.py](../apps/studio/tests/test_driver_queue_lifecycle.py)、[test_alicia_queue_bridge.py](../packages/robot_core/tests/test_alicia_queue_bridge.py) 与 [P0-03B 交付报告](reviews/P0_03B_DEVELOPMENT_REPORT.md)，修改 `real_robot_worker.py`、`alicia_m.py`、`packages/robot_core/README.md`。在 `C:\Robotic\runtime_logs` 用 msdk 离线运行全部通过：驱动队列生命周期 9/9（含 20 轮并发竞态压测）、Alicia 队列桥接 5/5、P0-03A 85/85（原 7 组 + 两份未改动探针）、触觉 Mock 自检 5 样本、Studio `test_grasp_and_safety.py` 3/3、`test_v4_modules.py` 13/13（offscreen Qt）。未测真机、Ubuntu 与阻塞中原生 SDK I/O 强占。可按报告第 7 节独立回退。
- 015 · 2026-12-19 · P0-03B · Codex → Antigravity（待负责人转发）。原 115 项与触觉自检通过，增补两次均 1/10。取消后仍推进松爪，失败目标被复用，发送拒绝与等待超时仍可能误报成功，另有部分提交、重复调用及启动失败清理问题。见[独立复核报告](reviews/P0_03B_ENGINEERING_REVIEW.md)。仅离线，未改业务代码。
- 016 · 2026-12-19 · P0-03B · Antigravity → Codex。按 015 复核意见修复 B1–B5 并追加生产 `_worker_loop` 与 B4 回归（未改动 `p0_03b_review_probe.py`），修改 `command_queue.py`、`real_robot_worker.py`、`alicia_m.py`、`test_driver_queue_lifecycle.py`、`test_alicia_queue_bridge.py`、`packages/robot_core/README.md` 与 [P0-03B 交付报告](reviews/P0_03B_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 全量复跑全部通过：Codex 探针 10/10 OK（原 1/10）、`test_driver_queue_lifecycle.py` 14/14 OK（含 5 项生产循环回归与 20 轮并发压测）、`test_alicia_queue_bridge.py` 7/7 OK、P0-03A 85/85 OK、Studio 16/16 PASS（offscreen Qt）、触觉 Mock 自检 5 样本 PASS，合计 132/132，剩余失败 0 项。未测真机、Ubuntu 与阻塞中原生 SDK I/O 强占。回退范围同报告第 7 节。
- 017 · 2026-12-19 · P0-03B · Codex → Antigravity（待负责人转发）。原 132/132 与触觉自检通过，增补两次均 2/5。取消后仍发送，手动接管未及时通知旧释放，MIT 末端夹爪帧拒绝仍报成功。见[二次复核与复测命令](reviews/P0_03B_REVISION_REVIEW.md)。未改业务代码，未接硬件。
- 018 · 2026-12-19 · P0-03B · Antigravity → Codex。按 017 二次复核意见仅针对性修复 R1–R3 并追加 3 项生产 `_worker_loop` 回归（未改动任何 Codex 探针），修改 `apps/studio/drivers/real_robot_worker.py`、`apps/studio/tests/test_driver_queue_lifecycle.py` 与 [P0-03B 交付报告](reviews/P0_03B_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 全量离线复跑全部通过：Codex 二次增补探针 5/5 OK（连续两次一致，原 2/5）、首轮探针 10/10 OK、`test_driver_queue_lifecycle.py` 17/17 OK（原 14 项 + 新增 3 项 R1–R3 生产循环回归）、`test_alicia_queue_bridge.py` 7/7 OK、P0-03A 85/85 OK、Studio 16/16 PASS（offscreen Qt）、触觉 Mock 自检 5 样本 PASS，合计 140/140，失败 0 项。未测真机、Ubuntu 与阻塞中原生 SDK I/O 强占。回退范围同报告第 7 节。
- 019 · 2026-12-19 · P0-03B · Codex → Antigravity（待负责人转发）。原 140/140 与触觉自检通过，增补四次均 2/4。组合目标 400 后旧释放继续至 900，读状态期间取消后仍发送 506 并回调成功。见[第三轮复核与复测命令](reviews/P0_03B_THIRD_REVIEW.md)。未改业务代码，未接硬件。
- 020 · 2026-12-19 · P0-03B · Antigravity → Codex。按 019 第三轮复核意见建立统一夹爪控制权接管 `_takeover_gripper_control` 与取消优先/准备期原子激活门禁（覆盖 R1 组合固件与短路径接管、前置安全拒绝与纯关节 HOLDING 保护，及 R2 释放/抓取读状态期间 `cancel_motion`/`stop_adaptive_grasp` 取消；未改动任何 Codex 探针），修改 `apps/studio/drivers/real_robot_worker.py`、`apps/studio/tests/test_driver_queue_lifecycle.py` 与 [P0-03B 交付报告](reviews/P0_03B_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 全量离线复跑全部通过：第三轮增补探针 4/4 OK（连续 4 次一致，原 2/4）、第二轮探针 5/5 OK、首轮探针 10/10 OK、`test_driver_queue_lifecycle.py` 19/19 OK（新增 2 项共 7 子场景生产循环回归）、`test_alicia_queue_bridge.py` 7/7 OK、P0-03A 85/85 OK、Studio 16/16 PASS（offscreen Qt）、触觉 Mock 自检 5 样本 PASS，合计 146/146，失败 0 项。未测真机、Ubuntu 与阻塞中原生 SDK I/O 强占。回退范围同报告第 7 节。
- 021 · 2026-12-19 · P0-03B · Codex 正式签收。146/146，触觉 Mock 自检通过。019 阻断均关闭。见[签收证据](reviews/P0_03B_ACCEPTANCE.md)。[P0-03C](reviews/P0_03C_TASK.md) 待负责人转发。
- 022 · 2026-12-19 · P0-03C · Antigravity → Codex。新增 [shutdown_policy.py](../packages/robot_core/robot_core/shutdown_policy.py) 与 3 份离线故障注入测试（[test_shutdown_policy.py](../packages/robot_core/tests/test_shutdown_policy.py) 7/7、[test_driver_shutdown_lifecycle.py](../apps/studio/tests/test_driver_shutdown_lifecycle.py) 5/5、[test_v6_exit_cleanup.py](../projects/grasp/03_inference_deploy/scripts/test_v6_exit_cleanup.py) 5/5）及 [P0-03C 交付报告](reviews/P0_03C_DEVELOPMENT_REPORT.md)，修改 `platform.py`、`__init__.py`、`alicia_m.py`、`real_robot_worker.py`、`interactive_hover_console.py` 与 `packages/robot_core/README.md`（未改动任何 Codex 探针、安全参数或控制算法）。在 `C:\Robotic\runtime_logs` 用 msdk 绝对路径全量离线复跑全部通过：新增 P0-03C 17/17 + P0-03A 85/85 + P0-03B 61/61（含全部 5 份 Codex 探针）= 163/163，触觉 Mock 自检 5 样本 PASS，失败 0 项。未测真机、Ubuntu 与内核态永久阻塞 I/O；真机持物断联供力策略已单列在报告第 5 节待架构师评估。可按报告第 5 节独立回退。
- 023 · 2026-12-19 · P0-03C · Codex → Antigravity（待转发）。原 163/163、触觉自检通过，独立探针两次均 2/9。急停插入清理后仍传入停泊请求，重复清理及重入阻塞，SDK 关闭失败和视觉线程存活未如实报告。见[首轮复核与复测命令](reviews/P0_03C_ENGINEERING_REVIEW.md)。未改业务代码，未接硬件。
- 024 · 2026-12-19 · P0-03C · Antigravity → Codex。按 023 首轮复核意见针对性修复 C1–C4 及两项 V6 静态线索并追加 4 项回归（未改动任何 Codex 探针、安全参数或物理供力策略），修改 `packages/robot_core/robot_core/platform.py`、`apps/studio/drivers/real_robot_worker.py`、`projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py`、3 份 P0-03C 离线测试与 [P0-03C 交付报告](reviews/P0_03C_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 绝对路径全量离线复跑全部通过：P0-03C 独立探针 9/9 OK（原 2/9，多次运行一致）、P0-03C 专项 21/21 OK（`test_shutdown_policy.py` 9 + `test_driver_shutdown_lifecycle.py` 6 + `test_v6_exit_cleanup.py` 6）、P0-03A 85/85 OK、P0-03B 61/61 OK、触觉 Mock 自检 5 样本 PASS，合计 176/176，失败 0 项。未测真机、Ubuntu 与内核态永久阻塞 I/O。回退范围同报告第 5 节。
- 025 · 2026-12-19 · P0-03C · Codex → Antigravity（待转发）。原 176/176、触觉自检通过，增补三次均 2/7。清理开始后仍可提交动作，未决动作未可靠阻止停泊。见[第二轮复核与复测命令](reviews/P0_03C_REVISION_REVIEW.md)。未修改业务代码，未连接硬件。
- 026 · 2026-12-19 · P0-03C · Antigravity → Codex。按 025 第二轮复核意见在 `platform.py` 实现统一业务动作准入（`_begin_business_action` 在退出中零下发拒绝全部 9 个业务入口，保留急停与清理）与按会话/资源隔离的在途及未决动作管理（覆盖在途未返回、旧接口 `wait=False` 提交、跨资源超时隔离与重连复位；未改动任何 Codex 探针、控制算法或物理供力策略），修改 `packages/robot_core/robot_core/platform.py`、`packages/robot_core/tests/test_shutdown_policy.py` 与 [P0-03C 交付报告](reviews/P0_03C_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 绝对路径全量离线复跑全部通过：P0-03C 第二轮增补探针 7/7 OK（连续 3 次一致，原 2/7）、首轮探针 9/9 OK、P0-03C 专项 23/23 OK（`test_shutdown_policy.py` 11 + `test_driver_shutdown_lifecycle.py` 6 + `test_v6_exit_cleanup.py` 6）、P0-03A 85/85 OK、P0-03B 61/61 OK、触觉 Mock 自检 5 样本 PASS，合计 185/185，失败 0 项。未测真机、Ubuntu 与内核态永久阻塞 I/O。回退范围同报告第 5 节。
- 027 · 2026-12-19 · P0-03C · Codex → Antigravity（待转发）。原 185/185、触觉自检通过，增补三次均 3/4。关节等待超时后旧接口仍传入 park_first=True。见[第三轮复核与命令](reviews/P0_03C_THIRD_REVIEW.md)。[D 草案](reviews/P0_03D_TASK_DRAFT.md)未派工。
- 028 · 2026-12-19 · P0-03C · Antigravity → Codex。按 027 第三轮复核意见在 `platform.py` 统一旧入口（`move_joints`、`move_cartesian`、`set_gripper_position`）优先复用 `*_result` 单次执行路径并保留完整 `ActionResult` 证据（零下发 `REJECTED` 不误杀正常停泊，超时与未确认停止均按资源登记未决状态，第三方旧适配器回退保守处理且单次下发；未改动任何 Codex 探针、控制算法或物理供力策略），修改 `packages/robot_core/robot_core/platform.py`、`packages/robot_core/tests/test_shutdown_policy.py` 与 [P0-03C 交付报告](reviews/P0_03C_DEVELOPMENT_REPORT.md)。在 `C:\Robotic\runtime_logs` 用 msdk 绝对路径全量离线复跑全部通过：P0-03C 第三轮超时对照探针 4/4 OK（连续 3 次一致，原 3/4）、第二轮探针 7/7 OK、首轮探针 9/9 OK、P0-03C 专项 24/24 OK（`test_shutdown_policy.py` 12 + `test_driver_shutdown_lifecycle.py` 6 + `test_v6_exit_cleanup.py` 6）、P0-03A 85/85 OK、P0-03B 61/61 OK、触觉 Mock 自检 5 样本 PASS，合计 190/190，失败 0 项。未测真机、Ubuntu 与内核态永久阻塞 I/O。回退范围同报告第 5 节。
- 029 · 2026-12-19 · Codex → Antigravity（待转发）。[P0-03C 第四轮正式离线签收](reviews/P0_03C_ACCEPTANCE.md)。027 反例关闭，超时对照探针连续三轮 4/4，合计 190/190，触觉 Mock 5 条另计。未验证真机与 Ubuntu。下一卡为 [P0-03D](reviews/P0_03D_TASK.md)，总卡保持开放。
- 030 · 2026-12-19 · P0-03D · Antigravity → Codex。新增 [v6_task_runner.py](../projects/grasp/03_inference_deploy/scripts/v6_task_runner.py)、[test_v6_failure_propagation.py](../projects/grasp/03_inference_deploy/scripts/test_v6_failure_propagation.py) 与 [P0-03D 交付报告](reviews/P0_03D_DEVELOPMENT_REPORT.md)，修改 `projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py` 与 `projects/grasp/03_inference_deploy/INTERFACES.md`（未改动任何核心公共接口、安全/标定参数、控制算法或 Codex 独立探针）。在 `C:\Robotic\runtime_logs` 用 msdk 绝对路径全量离线复跑全部通过：新增 P0-03D 8/8 OK + P0-03A 85/85 OK + P0-03B 61/61 OK + P0-03C 44/44 OK = 198/198，触觉 Mock 自检 5 样本 PASS，失败 0 项。未测真机与 Ubuntu。可按报告第 4 节独立回退。

- 031 · 2026-12-19 · P0-03D · Codex → Antigravity（待转发）。[第一轮独立复核退回](reviews/P0_03D_ENGINEERING_REVIEW.md)。198 项与触觉 Mock 自检通过，[独立探针](reviews/p0_03d_review_probe.py)连续两轮 1/5，运行中急停、超时排队、空抓退出及异常上下文待修复。交接 032 后复核。
- 032 · 2026-12-20 · P0-03D · 负责人指定 Codex 直接接管，取消 031 待转发安排。修改 V6 命令处理、任务结果判定与开发测试，保持原探针及 A/B/C 代码不变。见[修订说明](reviews/P0_03D_DEVELOPMENT_REPORT.md)。

- 033 · 2026-12-20 · P0-03D · Codex 接管及自复核后[正式离线签收](reviews/P0_03D_ACCEPTANCE.md)。四个反例关闭，210/210 通过，触觉 Mock 自检 5 条另计。下一卡 P2-01 待开始。

- 034 · 2026-12-20 · P2-01 · Codex 开发并自复核，[Windows 独立安装正式签收](reviews/P2_01_ACCEPTANCE.md)。安装 8/8，P0 回归 210/210，触觉 Mock 5 条另计。Linux 待验。下一卡 P1-01 离线部分待开始。
- 035 · 2026-12-20 · Codex 续接 034。M1 当前实现已通过人工核验拦截及 V2 对照。P1-01 离线几何和时间检查 5/5，33 帧合成资料完成审计，280 份真实保存记录不能推定同步。按授权继续 P1-02 离线部分，未启动真机。
- 036 · 2026-12-20 · Codex [签收 P1-01 离线项与 P1-02 合成记录](reviews/P1_OFFLINE_034.md)。M1 1/1、几何与时间 5/5、记录与故障 7/7，6 例分别由两个新进程读回，复跑报告命令通过。下一卡 P1-03 只读 Replay。
- 037 · 2026-12-20 · Codex [P1-03 离线签收](reviews/P1_03_REPLAY_BASELINE.md)。两个预测器各 18/18 复现，12 个独立参考点单列。接续 P2-02 第 1 批。
- 038 · 2026-12-20 · [M2 数值迁移离线签收](reviews/P2_02_01_M2_ACCEPTANCE.md)。12 组共 530 个采样点一致，两旧清单因安全摘要变化拒绝，新预演两正例及 18 个反例通过。继续安全判定与轨迹规划离线部分。
- 039 · 2026-12-20 · Codex [安全与规划离线签收](reviews/P2_02_02_PLANNING_ACCEPTANCE.md)。123 项 unittest、Windows 安装 9 项及旧入口分组测试通过。下一项先做 D405，保留全部未提交变更和独立待验证据。
- 040 · 2026-12-20 · Codex [D405 离线签收](reviews/P2_02_03_D405_ACCEPTANCE.md)。源码 11/11、隔离安装专项 11/11、静态边界 1/1。修复停流后缓存误报在线，旧界面导入与 RGB 预览保留。下一批为触觉，未启动硬件。
- 041 · 2026-12-20 · Codex [Synria 离线签收](reviews/P2_02_03_SYNRIA_ACCEPTANCE.md)。源码与隔离安装各 10/10，静态边界 1/1。修复本机失读误报在线，保留有效全零和 Studio 入口，双指 8 组名义映射一致。证据 `runtime_logs/p202_040/`。第 4 项尚未启动。
- 042 · 2026-12-20 · Codex [第 4 项离线基线与阻塞](reviews/P2_02_04_CONTROLLER_BASELINE.md)。14/18，取消返回后仍调用模拟发送，停泊失读仍确认。未签收，控制器、队列与旧入口未动。报告命令已独立复跑。
- 043 · 2026-12-20 · Codex [取消与停泊离线修复](reviews/P2_02_04_CANCEL_PARK_FIX.md)。原矩阵 18/18，新增 12/12，相关回归 44/44。6 个进程复核通过，原失败证据保留。未迁移，控制器及真机行为未签收。
- 044 · 2026-12-20 · Codex [控制器队列离线切片](reviews/P2_02_04_QUEUE_SLICE.md)。仅拆出队列并保留旧导入，18/18、12/12、44/44 前后一致，核心独立探针通过。未迁移控制器，整项未签收。
- 045 · 2026-12-20 · Codex [动力学档案与 FK 数值离线复核](reviews/P2_02_04_DYNAMICS_FK.md)。1,501 帧三路一致，原导入保留，运动和力控 10 个转发对象身份一致。未迁移控制器整体，场景构建与真实设备待验。
- 046 · 2026-12-20 · Codex [签收 P2-02 Windows 离线范围](reviews/P2_02_04_CONTROLLER_INTEGRATION.md)。控制器三组 18/12/44 与迁移前一致，安装版 FK 与力矩 1,501 帧一致，静态例外归零。两项 SDK、Ubuntu 和真机待验。
- 047 · 2026-12-20 · Codex [同一 wheel 的 Ubuntu 准备](reviews/P2_01_UBUNTU_PREFLIGHT.md)。准备工具 8/8，归档验证与反例复测通过。未安装 Ubuntu 或运行其 Mock，未动现役配置。
- 048 · 2026-12-20 · Codex [签收 P2-03 Windows 离线范围](reviews/P2_03_EXPERIMENTS.md)。两模板均可一键生成并首跑，通用任务六轴换七轴同代码，专用任务拒绝错误档案或夹具。Ubuntu 保留，P3 暂缓。
- 049 · 2026-12-21 · Codex [签收 P2-03 Studio 与 Replay Windows 离线范围](reviews/P2_03_STUDIO_REPLAY.md)。两环境各 25/25，主页 5/5，P1 18/18，底层相关 59/59。四组一致、五组拒绝、48 文件未变，R06 仍开放。
- 050 · 2026-12-21 · Codex [签收 R06 桌高防护离线修复](reviews/R06_TABLE_GUARD.md)。专项 11/11，配置及标定 11 文件摘要不变。待负责人安排 Antigravity 独立复核。
- 051 · 2026-12-21 · Codex [签收 R06 wheel Windows 离线安装与升级](reviews/R06_WHEEL_WINDOWS.md)。1.0.2 两次构建一致，基础 13、D405 11、Synria 10、桌高 8 项通过，模板在干净与升级环境各 25/25。Ubuntu 与 P3 保留。
- 052 · 2026-12-22 · [R06-A 规划整改](reviews/R06_A_TABLE_RECOVERY.md)。原件同一反例放行 14 点，源码与临时包第 4 段拒绝，空路径。12 项新增测试在两环境通过，原有回归通过。等待 Antigravity，不能据此放行执行层或真机。
- 053 · 2026-12-22 · [R06-A 交叉审查核实](reviews/R06_A_CODEX_AUDIT_053.md)。规划专项通过，Studio 直控指令越界可复现，暂不签收。
- 054 · 2026-12-22 · [R06-A 补修自测通过](reviews/R06_A_SUPPLEMENT_054.md)。危险直控预检拒绝，独立注入后第 119 个候选拦截，等待交叉复核。
- 055 · 2026-12-22 · [第二轮独立核实](reviews/R06_A_CODEX_AUDIT_055.md)。微超调在未补偿模型复现，默认补偿对照正常。非法入队与在途工作区变更缺口成立。
- 056 · 2026-12-22 · [R06-A 最终补修与复测](reviews/R06_A_FINAL_056.md)。未放宽硬限，恢复专项 18/18、界面调度 6/6、独立安装通过。待交叉复核。
- 057 · 2026-12-23 · [R06-A 正式离线签收](reviews/R06_A_ACCEPTANCE_057.md)。[R06-B1](reviews/R06_B_WORKSPACE_057.md) 仿真切换 5/5，调度 8/8。真实控制器待验。
- 058 · 2026-12-23 · [R06-B2 开发任务书](reviews/R06_B2_ANTIGRAVITY_DEVELOPMENT_BRIEF.md)。Antigravity 待接手，完成后按手工交接转 Codex 独立复测。
- 059 · 2026-12-23 · R06-B2 · Antigravity → Codex。新增 `workspace_transition.py`、`test_controller_workspace_transition.py`（12/12）、`test_studio_workspace_real_gate.py`（3/3）及 [R06-B2 开发报告](reviews/R06_B2_DEVELOPMENT_REPORT.md)，修改 `safety_guard.py`、`command_queue.py`、`__init__.py`、`alicia_controller.py`、`main_window.py`、`packages/robot_core/README.md`、`docs/experiment_log.md`。证据位于 `runtime_logs/antigravity_r06b2_058/run_20261223_010028/`。修复前同输入 `B2-1`/`B2-2` 仍继续发帧 `121`/`259` 帧并回调 `True`，修复后均 `0` 帧并回调 `False`；不相交围栏拒绝反转、旧 `workspace_gen` 规划拒绝。在 `C:\Robotic\runtime_logs` 用 msdk `-I -S -B -X utf8` 完成全量离线回归（12/12、3/3、`controller_baseline` 18/12/44、队列隔离、动力学 1,501 帧、`table_recovery` 18/18、`table_guard` 11/11、边界 7/7、A/B/C 与 Studio/B1 相关全通过、`compat_056` 摘要不变，`BLOCKED []` 全部通过），11 份受保护文件 SHA-256 零变动。未测物理停稳、真实固件取消距离、真实设备时钟域、完整 Qt 窗口循环、Ubuntu 与 P3。可按报告第 10 节独立回退。
- 060 · 2026-12-23 · R06-B2 · Codex → Antigravity。[第一轮复核与退修](reviews/R06_B2_CODEX_AUDIT_060.md)。原回归通过，独立发现旧反馈、固件在途漏判、两处自锁、断连后解禁、巡检先保存。另证 B3/B4 仍可发送违规目标。未放行真机。
- 061 · 2026-12-23 · Codex → Antigravity。按 060 证据分派 B2、B3/B4 和 G1/M2，仅离线开发。
- 062 · Codex → Antigravity · 061 二审新增三项，证据 runtime_logs/r06_061/run_82395ad735574e41aa88f3c2508e17e4/next.txt。控制器离线补修，其他文件不动。
- 063 · Codex → Antigravity · 执行中断流，证据 runtime_logs/r06_061/run_67f6d59fa940405fa300bc2180d200c1/drop.txt。只改控制器。
- 064 · 2026-12-23 · Antigravity → Codex 已收回，独立复核 [061–063 整改](reviews/R06_061_CODEX.md)。44 个进程均退出 0，11 份保护文件一致。仅所列离线范围签收。未授权真机。
  - 范围外 collect_tactile_grasp_bench.py 同期变更，来源未确认，保留并排除在本轮签收范围外。
- 065 · 2026-12-23 · Codex → Antigravity。先离线准备验证计划和不访问设备的版本预检，保留 064 禁入及历史证据。
- 066 · 2026-12-23 · 收回 065 和附加 HOLDING 退修设计。四项偏差，合成复现保护与补夹冲突，未授权联机。
- 067 · 负责人确认力控改动来自原会话，要求 Codex 协调整改。限定离线，撤回试抓建议。
- 068 · 2026-12-23 · 原力控会话撤回直接试抓建议。Codex 收回 067，独立专项和 44 进程通过，离线 L0 对 064 仍阻断。
- 069 · 负责人委托夹稳判据和只读准入整改。无独立实证不得自动抓运，无只读证据不得连接。
- 069 补充 · 发现 07 预演及 hover_above_target.py 默认路径会调用 SDK。追加后者与 07 预演的联机准入阻断。
- 070 · 2026-12-23 · 069 离线收口 · Antigravity（经负责人确认，Codex 额度耗尽前已跑完全部 `r06_069` 验证）。核实 `runtime_logs/r06_069/final_full.log` 全部 44/44 离线进程 `exit=0`、`admit_end.log` 7 组只读准入阻断探针通过、复跑 `test_v6_failure_propagation.py` 18/18 OK、`hover_above_target.py --target block` 默认路径 `L1 BLOCKED / DEVICE_IO=NONE (exit=2)`、`shared/check_readonly_admission.py` 正常输出 `L1 BLOCKED (exit=1)`。按负责人决定先执行本地分批 Git 提交（排除 `projects/auto_real2sim/`，暂不 push），再由负责人在 Studio 人工监护下实测压触夹爪 V3；V6 自动 `pick` 保持 `grip_unverified` 阻断直至独立夹稳判据闭环。
- 071 · 2026-12-23 · 压触 V3 真机实测通过 & 架构基线确立 · 负责人 + Antigravity。负责人使用上位机实测新版压触力控 V3（多个物体连续抓取），可抓取时灵敏锁停且无过压，记为 [EXP-007](experiment_log.md)。同步更新 `README.md`、`docs/experiment_log.md`、`docs/HANDOFF.md`；已扫描冗余测试日志与临时目录待负责人确认后清理，下一步朝 Robotic 统一框架目标推进 V6 视觉悬停与抓取。

- 072 · 2026-12-23 · 负责人确认 V6 审核通过，框架阶段结束。后续新开发由 Antigravity 独立推进，Codex 按需协作。
