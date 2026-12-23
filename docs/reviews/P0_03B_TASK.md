# P0-03B · 驱动队列与动作生命周期

Antigravity，请在 C:\Robotic 主仓接手交接 013，完成 P0-03B 开发、离线测试和交付报告。Codex 独立复核。先读 AGENTS.md、docs/HANDOFF.md、docs/ROBOTIC_ROADMAP.md 的 P0-03 和 docs/reviews/P0_03A_ACCEPTANCE.md。核对当前卡与 git status --short，避免重复派工。若仍待开发，先在交接板登记开发中和写入范围，回读后开始。保留已有未提交工作，尤其是 set_gripper_speed 的 5～300 限幅。无需等待确认即可在下述范围内完成开发。

## 1. 先复现，再修改

使用假设备、可控回调和同步事件，通过真实控制器代码路径记录修复前后的调用顺序。禁止连接设备。以下行号为交接 013 时的定位参考，以函数名为准。

| 入口 | 源码线索与待验证问题 |
|---|---|
| apps/studio/drivers/real_robot_worker.py 的 _enqueue（508） | 容量 64，满时取走旧项重试。记录被移除命令的等待方是否获得结果，新提交能否知道拒绝。 |
| _send_latched_gripper_only（688）和 _worker_loop 的 move_target（约 1182） | 无设备直接返回，外层可能沿用初始成功值。固定 0.35 秒延迟不构成位置反馈。 |
| cancel_motion、estop、disconnect、_execute_firmware_move、_execute_stream_path | 对照取消标志的设置和清除，复现入队后执行前取消、执行中取消、队列满时急停和退出。核查旧命令会否在清除标志后继续执行。 |
| start_adaptive_grasp、release_adaptive_grasp、stop_adaptive_grasp 和 Alicia-M 适配器 | 核查回调被覆盖或清空、等待超时后读取旧状态、release 尚未执行却读取到上一次 IDLE。区分抓取结果和持续保持状态。 |

同时追踪关节、笛卡尔路径、手动夹爪以及共享队列的配置命令和自定义任务。只读追踪 Studio 与 V6 调用方。先留下失败轨迹，再实现最小修复。

## 2. 本卡验收条件

1. 普通命令满队列时优先显式拒绝新项，不能静默丢失已接收动作。特殊优先级与合并策略需列出理由和受影响项的结果。急停、取消和关闭不能因普通队列满而丢失或排在旧动作之后继续放行旧动作。不得无限阻塞提交线程。
2. 沿用 P0-03A 的 ActionResult、ActionSettlement 与既有接口语义。保持旧调用形式和回调参数兼容。提交拒绝能传到适配器，异步调用不可把拒绝报成 SUBMITTED。每次动作最多下发一次。可用内部命令 ID 关联轨迹，说明与上层动作 ID 的对应关系，避免新建平行结果体系。
3. 对每个已接收动作记录排队、执行、回调或取消的归宿。有等待方的动作必须可结束等待，重复取消、重复回调、迟到回调不得二次结算或覆盖超时。区分调用方等待结束、驱动执行结果、物理停止证据。无法证明停止时保持 UNKNOWN。对阻塞中的 SDK 调用如实说明可中断边界。
4. 设备缺失、未使能、发送异常、明确拒绝不得报成功。夹爪发帧最多是驱动级证据。自适应抓取与释放须关联本次请求，不能用旧 HOLDING 或 IDLE 冒充新动作完成。手动夹爪涉及停止力控和发送目标两步，验证队列仅余一个空位时不会留下未报告的部分操作。
5. 取消或急停后，受影响的待执行动作不得下发。断联、关闭或工作线程异常时清理待结算项，重连不重放旧命令。回调抛错不能终止其他结果通知。禁止持有队列锁或控制器状态锁执行外部回调，测试回调重入。不得自动重试、恢复运动或新增松爪、停泊行为。

## 3. 修改边界

- 允许修改 apps/studio/drivers/real_robot_worker.py，必要时在同目录新增一个独立队列辅助模块。允许对 packages/robot_core/robot_core/adapters/alicia_m.py 做必要的最小接入。保持通用核心与具体驱动分离，不引入新的 Studio 依赖。
- 新增 apps/studio/tests/test_driver_queue_lifecycle.py，必要时新增 packages/robot_core/tests/test_alicia_queue_bridge.py。新增 docs/reviews/P0_03B_DEVELOPMENT_REPORT.md，更新 docs/HANDOFF.md。接口说明随变更同步到 packages/robot_core/README.md 或 docs/WORKSPACE_MAP.md。验收与路线图由 Codex 更新。
- 不改 P0-03A 公共契约、既有测试或 Codex 探针。不改 V6、UI、退出停泊策略、控制算法、时序参数、硬件配置、标定、SDK 或安全阈值。退出策略和应用层失败传播分别留给 C、D。若必须超范围，先完成独立部分并列出具体阻塞、证据和最小变更建议。
- 不连接串口、相机或机械臂，不启动真实控制进程、训练或远程任务，不安装依赖、不提交、不重置工作树。

## 4. 离线测试与交付

从 C:\Robotic\runtime_logs 使用 C:\AGY\Miniconda3\envs\msdk\python.exe -X utf8 -B 和绝对脚本路径。新入口遵守 shared.env_guard。用假 SDK 隔离所有硬件访问，测试真实队列与消费分支，不用纯替身重写被测逻辑。并发测试使用屏障或事件及有界等待，避免靠 sleep 碰时序。

- 测试上述故障路径及正常对照。逐项断言接收结果、实际发送次数和顺序、回调次数、终态、被取消项零下发、队列残留、等待方与线程退出情况。补测丢失回调、重复取消、回调异常、执行异常、满队列关闭与重连。重复运行竞态用例并报告次数。
- 按 P0_03A_ACCEPTANCE.md 原命令复跑 85 项与触觉 Mock 自检，另跑新增用例及 apps/studio/tests/test_grasp_and_safety.py、test_v4_modules.py 中可安全离线执行的测试。先检查入口是否会连硬件。不能离线运行的项目注明原因，不计入通过。
- 报告列出改动文件、旧行为复现、五类动作调用轨迹表、队列策略、兼容性、失败注入结果、命令和退出码、未验证项、回退范围和留给 C/D 的问题。明确哪些是静态推断、哪些已执行。保留可复现的测试入口。
- 交付前重新核对交接板。若仍为 013，递增到 014，状态改为待 Codex 独立复核，追加日志和报告链接。不要自行签收或启动下一卡。回复摘要、文件路径和剩余风险。
