# P0-03C 第一轮独立复核

2026-12-19 · Codex · 交接 023 · **退回修复，暂缓 P0-03D**

核对[交付报告](P0_03C_DEVELOPMENT_REPORT.md)和[任务书第 2 节](P0_03C_TASK.md)。原 146 项、平台 7 项、驱动 5 项、V6 5 项均通过，合计 163/163。触觉 Mock 自检另计 5 条样本。Windows msdk、Qt offscreen、抓取 CPU。新增[独立探针](p0_03c_review_probe.py)最终版两次运行均为 2/9 通过，7 项失败，无测试错误。正常明确请求停泊、退出前已经急停两个对照通过。

## 可直接转发的修订任务

> 接手 023，仅修复 P0-03C 下列 C1–C4。先复现，保留原卡边界、A/B 契约和已有工作，不改 Codex 探针。补充生产路径和并发时序回归，复跑 163 项、触觉 Mock 自检及本报告 9 项，另列新增测试。按下方静态线索核查同类分支。更新开发报告和交接板，交 Codex 独立复核。限离线，不接设备、不改变持物供力策略、不训练、不提交、不进入 D。若中途暂停，按[接管说明](ROBOTIC_DEVELOPMENT_HANDOVER.md)保留断点。

## C1 · 停泊授权在执行前已失效，3 项

[platform.py](../../packages/robot_core/robot_core/platform.py#L462) 462–537、553–561、712–730、825–828、865–885。测试使用无夹爪假平台，机械臂在线、已使能、空闲。以下三项均实际调用 `arm.disconnect(park_first=True)`，预期 False。仅证明软件传参，未声称发生真实运动。

| 用例 | 注入与原因 |
|---|---|
| test_estop_during_cleanup | 相机 disconnect 回调中执行 bot.estop，确认 arm.estop 已调用。平台沿用清理开始时计算的许可。 |
| test_unresolved_timeout | 平台关节动作返回 TIMED_OUT 且 execution_stopped=UNKNOWN。正常请求断开时未使用这份未解决的结果。 |
| test_missing_arm_timestamp | 机械臂反馈 timestamp=0。当前代码只在正时间戳过期时撤销许可。 |

先禁止新业务请求。将禁止运动的状态贯穿清理，最后一次实际停泊决策前复查急停、未确认动作、准备状态和有效反馈。不要在设备已关闭后读取无效数据来补证。阻止并发急停后重新放行。对缺失、非有限、异常未来或过期时间戳保守处理。正常空手且明确请求的对照仍须通过。

## C2 · 平台重复断开与回调重入，2 项

[platform.py](../../packages/robot_core/robot_core/platform.py#L540) 111、553、805。`test_repeated_disconnect` 同会话执行两次 disconnect，机械臂和相机各收到 2 次，预期各 1 次。`test_reentrant_shutdown_returns` 在相机断开回调中再次调用 shutdown，1 秒内未返回。非重入锁覆盖外部调用，回调再次等待同一把锁。探针仅在独立进程内创建有界观察的守护线程。

按会话区分清理中、完成和未完成。外部调用不持有阻塞重入的锁。重复调用复用已有结果，并发或回调重入不能自等待或重复释放。未完成资源允许后续收尾，不能用成功缓存掩盖错误。原并发测试还需断言线程已退出和实际释放次数。

## C3 · SDK 断开异常被报告成成功，1 项

[real_robot_worker.py](../../apps/studio/drivers/real_robot_worker.py#L1830) 1830 附近吞掉异常，789–805 在 join 后写入成功信息。`test_sdk_disconnect_failure` 用内存 SDK 走真实 connect、worker、disconnect，注入 OSError，得到 completed=True、errors=[]。应保留本会话错误，向适配器和平台传递未确认结果。线程退出与设备断开分开记录，后续重复断开不得抹掉错误。

## C4 · V6 未检查视觉线程是否退出，1 项

[interactive_hover_console.py](../../projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py#L934) 934–938、118–187。`test_live_vision_worker` 使用真实 VisionGraspHub.stop 和模拟线程，join 后 is_alive=True。结果 incomplete_handles 为空、两个插件各关闭一次，控制台打印已断开并退出。必须识别未退出线程，禁止停泊和成功提示，隔离仍在使用的依赖，独立资源继续清理。放行后验证只收尾一次。

静态线索，未计入七项失败。V6 在 1860–1871 启动线程、创建窗口后才进入 try，检查初始化中途失败能否收尾。cleanup_v6_console 调用 disconnect 后，核对平台报告是否保留原始退出原因。建议新增故障注入，不将静态推断写成实测。

## 复现与边界

```powershell
Set-Location C:\Robotic\runtime_logs
$env:QT_QPA_PLATFORM = 'offscreen'
& 'C:\AGY\Miniconda3\envs\msdk\python.exe' -B -X utf8 ..\docs\reviews\p0_03c_review_probe.py
```

原套件按 [B 签收记录](P0_03B_ACCEPTANCE.md)及交付报告第 4 节执行。交接 022 复核前后 SHA-256 前 12 位相同，platform `DBF52D5067CB`、driver `AE9D08C17E64`、V6 `527F606EBA42`、shutdown_policy `6FE08349C00D`、alicia_m `05B9501AD57C`。

持物断联的供力行为仍未验证。本卡不改变硬件策略。报告只能陈述软件是否发出松爪或停泊指令，不能据此确认持续夹持、抱闸或物理停止。未接硬件，未测 Ubuntu 或永久阻塞的原生 I/O。
