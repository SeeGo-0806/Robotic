# P0-03C · 异常退出、急停与资源清理

Antigravity，请接手交接 021，在 C:\Robotic 主仓完成 P0-03C 的开发、离线测试与交付。先读 AGENTS.md、docs/HANDOFF.md、docs/ROBOTIC_ROADMAP.md 的 P0-03、[A](P0_03A_ACCEPTANCE.md) 和 [B](P0_03B_ACCEPTANCE.md) 的签收边界。核对当前卡、git status --short 和相关 diff，确认未重复派工后在交接板登记开发中与实际写入范围。保留已有工作。Codex 独立验收。

## 1. 先记录现状，再动代码

先用调用记录和假 SDK 跑真实入口，逐项列出触发原因、最后可信状态、调用顺序、线程存活、发送目标和清理错误。以下为 020 工作树静态线索，需要实测，不能直接写成已复现缺陷。

- [RobotPlatform](../../packages/robot_core/robot_core/platform.py#L98) 的 __exit__、连接失败回滚、disconnect（414）、estop（491）。跟踪上次就绪结果是否过期，逐设备 except 是否隐藏错误，停止力控失败是否跳过后续断开或机械臂急停。
- [Alicia-M](../../packages/robot_core/robot_core/adapters/alicia_m.py#L523) 夹爪与机械臂共用控制器。核查重复 stop、持物、停泊隐含夹爪目标和设备所有权。
- [控制器](../../apps/studio/drivers/real_robot_worker.py#L657) 的 shutdown、join、_safe_park、worker finally、connect。检查等待超时仍清除线程引用和报告断开、回调重入触发自等待、旧线程迟到清理新会话、取消标志对正常停泊的影响。不可通过无条件清除取消标志恢复运动。
- [V6](../../projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py#L1736) 的 stdin_cmd、cmd_worker、视觉线程和 finally。检查状态值小于 600 时自动 release、park_first=True、无条件打印已停泊及早期清理错误跳过后续释放。只改退出相关路径。

## 2. 退出策略与验收

| 情况 | 预期证据 |
|---|---|
| 正常退出且明确请求停泊 | 仅在已确认空手、在线、状态可信、无在途动作和禁止标志时允许一次既有停泊。未请求时零停泊。明确区分请求、执行结果和未确认。 |
| 异常、Ctrl+C、急停、断联、设备失效、超时或状态未知 | 禁止新增业务动作、自动松爪、停泊、重试和恢复。急停不因其他资源抛错被跳过。保留已有必要停止措施，区分停止请求与物理停止。 |
| HOLDING、疑似持物或反馈过期 | 不能靠开度、旧缓存或等待时长判定空手。不得自动松爪或停泊。记录需人工处置，未知时不承诺保持或停止。若涉及改变真实持物供力策略，单列决策，勿自行改算法。 |
| 重复断开、并发退出、回调重入、连接中途失败 | 先停止接收业务请求，协调生产者和执行者，旧回调只结算一次。避免自等待、重复释放和误关借用设备。保留 A/B 回滚与兼容接口。 |
| SDK 阻塞、线程超时、清理抛错 | 有界等待。仍存活时保留可追踪句柄，标记清理未完成，禁止复用或重连覆盖。解除模拟阻塞后验证可收尾。独立资源继续清理，保留原始异常与逐项错误。 |

退出判定在通用层复用，避免各应用自行猜测。沿用 ActionResult 的证据语义，退出结果与单次动作结果分开。至少可检查退出原因、是否允许运动及依据、停泊和释放结果、未完成资源与错误。不新增对 Studio、Windows 或特定机械臂的核心依赖。若不能确认退出成功，禁止显示成功横幅。不要把软件急停等同于物理安全确认。

## 3. 开发边界

- 允许在 packages/robot_core/robot_core/ 的 platform.py、adapters/alicia_m.py 和必要的独立清理模块做最小修改。按需调整 __init__.py 导出。允许修改 apps/studio/drivers/real_robot_worker.py 与 command_queue.py 的关闭、清退和会话隔离逻辑。V6 仅限 projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py 的退出、线程收尾及相关提示。
- 在上述模块各自的 tests 或部署 scripts 目录新增独立离线测试。同步 packages/robot_core/README.md、受影响的接口说明、docs/reviews/P0_03C_DEVELOPMENT_REPORT.md 与 docs/HANDOFF.md。路线图与签收记录由 Codex 更新。
- 保留 A/B 已验收契约和原测试、全部 Codex 探针。禁止修改安全阈值、控制算法、硬件参数、标定、SDK、模型和抓取业务序列。不启动 P0-03D、真实设备、串口、摄像头、训练、远程任务或 Git 提交。不清理他人文件。超范围事项记录最小阻塞及建议，继续其余独立工作。

## 4. 离线证明与交接

在 C:\Robotic\runtime_logs 用 C:\AGY\Miniconda3\envs\msdk\python.exe -B -X utf8 和绝对脚本路径运行，新增入口接入 shared.env_guard。模拟 SDK、时钟、设备和故障，走实际平台、生产工作循环及 V6 清理路径。不得只验证替代循环或只断言返回值。

1. 覆盖上表及窗口关闭、命令线程执行中退出、队列满、清理子步骤分别抛错、旧回调晚到和正常对照。用事件控制并发，等待有界。断言实际调用顺序与次数、无禁止帧、无虚假成功、无遗留可执行任务。模拟阻塞时先证明隔离，再放行并检查线程退出。
2. 复跑 [B 验收命令](P0_03B_ACCEPTANCE.md)含 A 的 146 项及触觉 Mock 自检。新增测试单列。记录命令、退出码、逐场景前后轨迹、修改清单、兼容性、未测风险与回退范围。区分实测和静态推断。
3. 交付前回读交接板。若仍为 021，递增至 022，标记待 Codex 独立复核，追加日志和报告链接。不得自行签收。回复开发摘要、测试结果、报告路径与剩余风险。
