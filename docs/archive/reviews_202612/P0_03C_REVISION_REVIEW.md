# P0-03C 第二轮独立复核

2026-12-19 · Codex · 交接 025 · **退回两处修复，暂缓 P0-03D**

[开发报告第 6 节](P0_03C_DEVELOPMENT_REPORT.md)中的首轮七个反例均已转绿。剩余问题对应[原任务书第 2 节](P0_03C_TASK.md)的两项要求，即退出先停止接收业务动作，停泊前确认无在途动作。本轮只复核平台软件行为。

## 可转发给 Antigravity

> 接手 025，继续 P0-03C。先读本报告并运行增补探针，仅修复 R1 和 R2。优先修改 platform.py，追加平台回归，保持 A/B、既有 API 和单次下发。不要改 Codex 探针，不改硬件策略和控制参数，不接设备、不训练、不提交、不启动 D。复跑原 176 项、增补 7 项和触觉 Mock 自检，另列新测试。更新开发报告和交接板后交 Codex。若中断，请按[接管说明](ROBOTIC_DEVELOPMENT_HANDOVER.md)保留断点。

## R1 · 开始清理后仍接受业务动作

[platform.py 第 623 行](../../packages/robot_core/robot_core/platform.py#L623)设置 `_shutting_down=True`，但[运动入口](../../packages/robot_core/robot_core/platform.py#L1032)未使用该标志。两项测试通过相机断开回调，在异常退出已开始、机械臂还未断开的时刻提交动作。

- `test_legacy_entry_during_shutdown` 调用 `move_joints`。
- `test_result_entry_during_shutdown` 调用 `move_joints_result`。

两条路径均将 MockArm 第一轴从 0 改成 4 度。预期在调用适配器之前拒绝，模拟状态不变。应统一检查关节、笛卡尔、手动夹爪、抓取、释放、业务停泊等入口，保留急停、取消和清理能力。正常退出前的成功动作仍须可用。

## R2 · 未结束动作没有持续阻止停泊

[动作记录](../../packages/robot_core/robot_core/platform.py#L961)在适配器返回后才写入单个原因，部分旧接口直接绕过记录。下面三项均实测 `arm.disconnect(park_first=True)`，预期 False。

| 用例 | 时序与问题 |
|---|---|
| test_in_flight_before_result | 通过事件暂停已进入适配器的运动调用，反馈仍显示空闲。另一线程请求退出时还没有返回结果，平台未登记该在途调用。 |
| test_legacy_submission_inhibits_park | 对同一 MockArm 使用 wait=False。结构化入口会阻止停泊，旧布尔入口只表示已提交，却允许停泊。 |
| test_gripper_cannot_confirm_timed_out_arm | 关节超时且停止未知，随后独立夹爪动作成功。夹爪的停止证据清除了关节未决状态。测试显式确认空手以隔离动作归属问题。 |

建议在同一短临界区内完成业务准入和在途登记，清理启动时原子关闭入口并保留未决证据。外部设备调用与回调不持有清理锁。按会话和具体请求或执行资源关联结果，不能用无关成功覆盖未知状态。旧接口与结构化接口共享一次执行，保留返回类型。未确认完成时保守禁止停泊，不能依靠无限等待解决。复查异常路径、重复清理、重连及迟到回调。不要通过禁用所有正常停泊来绕过反例。

## 复跑记录

Windows msdk、Qt offscreen，模块抓取使用 CPU。A 85、B 61、C 专项 21（平台 9、驱动 6、V6 6）、[首轮探针](p0_03c_review_probe.py) 9，合计 **176/176**。触觉 Mock 自检另计 5 个临时样本。命令见 [B 签收报告](P0_03B_ACCEPTANCE.md)和[首轮复核](P0_03C_ENGINEERING_REVIEW.md)。

[增补探针](p0_03c_revision_probe.py)连续三次均为 2/7 通过，5 项失败，退出码 1。两个对照是正常同步运动后允许明确请求的停泊，以及结构化异步提交后禁止停泊。未连接硬件，未验证物理运动、Ubuntu 或永久阻塞的原生 I/O。

```powershell
Set-Location C:\Robotic\runtime_logs
$env:QT_QPA_PLATFORM = 'offscreen'
& 'C:\AGY\Miniconda3\envs\msdk\python.exe' -B -X utf8 ..\docs\reviews\p0_03c_revision_probe.py
```

复测前后 SHA-256 前 12 位一致。platform `5115422B46CF`、driver `6A56C263B004`、V6 `BB8F1EBE22BB`、shutdown_policy `6FE08349C00D`、alicia_m `05B9501AD57C`。
