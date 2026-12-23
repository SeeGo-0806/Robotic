# P0-03A 动作结果契约独立复核

2026-12-18 · Codex · 交接 009 · **退回修复，暂缓 P0-03B**

复核对象为 `C:\Robotic` 工作树（HEAD `ba76d19`，含未提交改动）、[开发报告](P0_03A_DEVELOPMENT_REPORT.md)及 [robot_core 说明](../../packages/robot_core/README.md)。只做 Windows / msdk 离线验证。未连接硬件，未验证 Ubuntu、其他型号或真实驱动时序。

## 可直接转发给 Antigravity

> 请接手交接 009，继续 P0-03A。先读本报告和交接板，限原卡范围。请修复下列 R1–R3，分别新增回归测试，保持旧 API 和每个动作最多下发一次。对 H1–H3 逐项说明处理或延期依据，勿改 Codex 独立探针。复跑原 7 组及探针，报告各项前后结果、剩余失败和文件清单，更新开发报告与交接板后交 Codex 复核。保留已有改动，不接设备、不改参数、不训练、不提交、不启动 B/C/D。

## 为什么暂缓队列接入

后续队列必须能判断能否继续派发。调用者等不到结果时，先前动作仍可能在执行。统一接口应让新项目和不同型号的适配器都能表达这种不确定性，无需上层猜测某个驱动的布尔值。

以下源码行号相对 `packages/robot_core/robot_core/`，对应本轮工作树。

### R1 · 等待超时被判为执行终态

- `adapters/alicia_m.py:131–150` 忽略 `done.wait` 的返回值，无回调时返回默认 False。`interfaces.py:91–102` 和 `action_result.py:565–574` 将其映射为 FAILED，按 `action_result.py:112–117,365` 得到 `is_execution_terminal=True`。此时 `execution_stopped` 仍为 UNKNOWN。
- 最小复现为假控制器收到一次关节目标后不回调，`wait=True, timeout_s=0.001`。见 `test_missing_callback_does_not_prove_execution_ended`。笛卡尔路径 `alicia_m.py:182–190` 静态检查有同类风险。
- 验收要求为保留等待结果，已知超时返回 TIMED_OUT，执行终态为假，停止状态未知。旧布尔接口仍可返回 False。未知原因的 False 不能单独证明执行结束。覆盖关节和笛卡尔、明确失败、无回调及迟到回调，不靠解析错误文字区分。

### R2 · 提交被明确拒绝，夹爪仍报告成功

- `adapters/alicia_m.py:347–380,434`、`action_result.py:492`。假驱动在提交函数内先调用 `on_done(True)` 再返回 False，首次结算先占用结果。`test_submission_rejection_cannot_turn_into_success` 实测旧接口返回 True，预期 False。这是模拟矛盾信号的兼容性测试，未观察到真实 SDK 发生该时序。
- 验收要求为提交返回前暂存回调，明确拒绝时不得报成功，兼容原驱动返回 None。覆盖提交前后回调、拒绝后迟到回调、新旧接口各一次下发。另请核查 `alicia_m.py:396–418` 超时与回调竞争时同一 ID 能否产生两份不同结果，此项为静态疑点。

### R3 · 参数被拒绝前已有副作用

- `interfaces.py:91–102`。`test_nonfinite_timeout_never_dispatched` 传 `wait=False, timeout_s=inf`，构造结果报错前假控制器已收到 1 次调用，预期 0 次。调用方看到异常后重试可能重复下发。
- `adapters/mock_sim.py:431–435`。`test_mock_invalid_speed_preserves_state` 传 `speed=NaN`，报错时模拟夹爪已从 950 移到 123，预期保持 950。
- 在任何下发或状态变更前验证目标、速度、超时及需要写入结果的输入字段。按既有约定返回拒绝或参数异常，断言零下发、状态不变。检查同类动作入口。

## 加固建议，另计 6 项

这些是新增契约建议，未全部列入原卡验收标准。复核时分别记录采纳情况。

| 项目 | 实测与建议 |
|---|---|
| H1 停止证据（1 项） | 未连接的夹爪未发指令却返回 `execution_stopped=true`。开发报告允许拒绝时为 TRUE 或 UNKNOWN，但 `action_result.py:87` 将字段定义为物理停止。建议无证据时用 UNKNOWN，将本次未发送单独表示。同步检查 `adapters/alicia_m.py:297–307` 与 `platform.py:455–469`，在 P0-03C 清理逻辑使用前统一定义。 |
| H2 换臂维度（1 项） | `adapters/mock_sim.py:144–158` 默认六轴接收七个目标时截断并报告成功。建议按设备声明的自由度校验，覆盖多一轴、少一轴，避免模拟环境掩盖配置错误。 |
| H3 证据和回放（4 项） | `action_result.py:172–178,229–244,307–324,375–429`。直接清空反馈字典后仍显示已验证，且无法回读自身 JSON。起止时间 1 和 2 却接受时长 99，字符串 `"false"` 被当作真，缺失 ID 时回读自动新建。建议优先保护嵌套证据，严格区分新建和回放，校验字段类型、ID 及同一时基下的时间一致性。 |

## 复测记录

按[开发报告](P0_03A_DEVELOPMENT_REPORT.md)复跑 7 组全部通过。动作结果 21、夹爪 12、设备声明 11、架构边界 7、核心 3、任务准入 7、模块抓取 4，共 65 项。模块抓取使用 CPU。触觉采集 Mock 自检通过，5 个样本。

[独立探针](p0_03a_review_probe.py) 两次均为 11 项中 1 通过、10 失败，退出码 1。正例验证平台夹爪一次下发、仅驱动确认、JSON 往返。阻断项对应 4 个失败，其余 6 个对应 H1–H3。可在 PowerShell 复现全部检查。

```powershell
Set-Location C:\Robotic\runtime_logs
& 'C:\AGY\Miniconda3\envs\msdk\python.exe' -B -X utf8 ..\docs\reviews\p0_03a_review_probe.py
```

复核基线 SHA-256 前 12 位依次为 `action_result.py 0E5274DAC12D`、`interfaces.py C31E682D09A9`、`adapters/alicia_m.py 00E0C9A41BB7`、`adapters/mock_sim.py 79BD03C82854`、`platform.py B48511E728C4`。
