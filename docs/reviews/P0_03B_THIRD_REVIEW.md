# P0-03B 第三轮独立复核

2026-12-19 · Codex · 交接 019 · **退回两处修复，暂缓 P0-03C**

[交付 018](P0_03B_DEVELOPMENT_REPORT.md) 已解决[第二轮](P0_03B_REVISION_REVIEW.md)的三个具体反例。报告末尾列出的组合命令风险经复现，会在正常运行时覆盖新目标。另有取消已返回而旧释放仍然启动的时序。两项均属于[任务书第 2 节](P0_03B_TASK.md)的执行归属与取消要求，不依赖退出策略。

## 可转发给 Antigravity

> 请接手交接 019，只修复以下两处 P0-03B 问题。先运行本报告的独立探针，保留既有测试与 Codex 探针，在原范围内补生产循环回归。明确取消和接管的生效时点，避免仅针对某个测试插入一次检查。不要改变控制参数、停泊策略或 A 契约，不接硬件、不训练、不提交、不进入 C/D。复跑原 140 项、本轮 4 项及触觉 Mock 自检，另列新增测试。更新开发报告和交接板，交 Codex 复核。

## 1. 组合指令完成后，旧释放继续覆盖夹爪目标

[生产驱动](../../apps/studio/drivers/real_robot_worker.py#L1453) 1453–1490 行。`test_manual_with_joint_target` 在普通固件路径先排入释放至 900，再排入关节保持原角度并显式设置夹爪至 400 的命令。假 SDK 接收 400 后又收到 13 个旧释放目标，依次从 538、568.4 递增至 900。两个请求均回调 True。对照 `test_manual_only` 去掉关节参数，只有 400，旧请求 False、新请求 True。

仅夹爪分支会结算旧释放并停止推进，含关节的分支直接转入固件运动。建议明确同一夹爪的控制权切换，在通过准入与规划校验后、实际执行前统一处理显式夹爪目标与旧抓取、释放的冲突。旧请求只能失败通知一次，接管后不得再发旧目标。纯关节命令和 HOLDING 语义单独保护。补测小步进和短路径分支，确保前置拒绝不会意外打断力控。

## 2. 已出队的释放在读状态期间被取消，仍能发送并报成功

[释放分支](../../apps/studio/drivers/real_robot_worker.py#L1340) 1340–1370 行及 [cancel_motion](../../apps/studio/drivers/real_robot_worker.py#L708)。`test_cancel_during_release_read` 用两个事件暂停模拟缓存读取。另一线程完成 cancel_motion 后确认发送记录为空，再放行读取。此后仍发出 506，回调 True。`test_release_read_control` 不取消时，同样发出 506 并回调 True。

旧回调返回后的复查已经生效，但状态读取到登记活动请求之间仍有空档。此时没有已进入 SDK 的发送调用。应让已出队命令在准备、激活与发帧期间均可被取消，协调取消代际和当前执行权，避免失效请求重新启动。验收要求此交错下零发送、一次失败通知、无残留。覆盖抓取的同类时序。不得持锁调用外部回调或阻塞式 SDK 操作。

## 复测记录

Windows msdk，Qt offscreen，全程离线。A 套件 85、驱动 17、桥接 7、Studio 16、首轮 10、二轮 5，合计 140/140，触觉 Mock 自检另计 5 条。命令见 [A 签收记录](P0_03A_ACCEPTANCE.md)、[B 交付第 5 节](P0_03B_DEVELOPMENT_REPORT.md)和[上轮复核](P0_03B_REVISION_REVIEW.md)。抓取回归使用 CPU。

[本轮增补探针](p0_03b_handoff_probe.py)复用首轮生产循环测试环境。4 次运行均为两个对照通过、两个反例失败，退出码 1。假 SDK、模拟时钟与反馈仅证明软件下发顺序及通知结果，未测物理运动、Ubuntu 和原生阻塞 I/O。

```powershell
Set-Location C:\Robotic\runtime_logs
& 'C:\AGY\Miniconda3\envs\msdk\python.exe' -B -X utf8 ..\docs\reviews\p0_03b_handoff_probe.py
```

复测前后 SHA-256 前 12 位一致。command_queue `8ACB2AD7FF7B`、real_robot_worker `6BECF3919D8D`、alicia_m `B2407D89A7CB`、驱动测试 `8A5E951E07D4`、桥接测试 `64AB7507F6DF`。
