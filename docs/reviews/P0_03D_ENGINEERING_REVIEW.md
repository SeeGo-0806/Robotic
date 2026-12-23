# P0-03D 第一轮独立复核

2026-12-19 · Codex · 030 → 031 · **退回修订，未签收**。按[任务书](P0_03D_TASK.md)核对[开发报告](P0_03D_DEVELOPMENT_REPORT.md)。本轮仅新增独立探针及复核、交接记录。

## 离线结果

Windows msdk，使用 Mock 档案和模拟视觉输入，未接硬件、未验证 Ubuntu。按 [C 基线](P0_03C_ACCEPTANCE.md)及 D 交付脚本复跑，190 + 8 = 198 项通过，触觉自检 5 条另计。新增[独立探针](p0_03d_review_probe.py)连续两次均为 1/5 通过，4 项断言失败，退出码 1。通过项包含下降、转移、放置下降、撤离、返回五个取消注入子场景，均能阻断本次 pick 的后继步骤。

复核前后 SHA-256 前 12 位一致。交互入口 `DCE17C97E7D0`、任务记录模块 `EF5978B86304`、D 交付测试 `C18C274BC72F`。

## 031 必修项

以下位置均指 [interactive_hover_console.py](../../projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py)。行号对应交接 030。

1. **执行中输入急停仍完成抓放**（1586–1595、1638–1673）。`test_stdin_estop_during_pre_grasp` 使用真实输入线程和命令线程，假输入在第一次移动进入后提供 estop，确认输入循环已接收后才返回动作成功。实测第一次移动 → 输入 estop → 另 6 次移动、1 抓、1 放，打印全流程完成，最后才调用底层 estop。现有 test_06 仅覆盖急停已在队首。输入线程将急停排在同步业务之后，命令线程无法及时消费。让 stop、estop、急停走独立于业务队列的中断路径，先锁存、使旧命令失效并抑制退出运动，及时请求底层急停。保留队列入口防护及 Esc、信号、关闭路径。用阻塞假动作验证无需等待动作返回即可触发急停，迟到成功不得覆盖中断状态或产生后继动作。避免重复急停和线程互等。
2. **超时后旧队列可恢复运动**（1439–1463、1638–1678）。`test_timeout_queued_scan` 预排 pick、scan、quit，首步 timed_out 后 scan 仍成功，共两次移动。预期仅首次下发。未确认停止时锁存业务禁行，拒绝残留和后续业务运动，不用新动作试探恢复，保留退出和急停通道。补未知状态、未决异常对照。区分零下发拒绝与执行状态未明，保留可选设备缺失时的独立预览。
3. **空抓失败后退出仍请求停泊**（1439–1463、1655–1661、176–199）。`test_empty_quit` 在下降后返回 EMPTY，确实未抬升，但 quit 使假臂收到 disconnect(park_first=True)。应为 False。业务失败时将禁止退出运动的决定传至 C 清理路径，避免失败后自动停泊或松爪。正常完成、确认空载退出仍按 C 策略处理。此处证明的是调用参数，未测物理动作。
4. **异常丢失任务上下文**（1596–1637、2149）。`test_exception_context` 在预抓取、下降成功后令抓取抛出 RuntimeError。记录变为 command_exception / command_exec / []，起始时间也在捕获时重建。应保留 pick:block#1、adaptive_grasp、已完成的 pre_grasp 与 grasp_descend、原始开始时间、原因和可用反馈。同步检查 TaskUnavailable 路径。单次任务仅生成一份终态记录，不虚构动作 ID。

## 复现与交付

```powershell
Set-Location C:\Robotic\runtime_logs
$env:QT_QPA_PLATFORM='offscreen'
& 'C:\AGY\Miniconda3\envs\msdk\python.exe' -B -X utf8 (Resolve-Path ..\docs\reviews\p0_03d_review_probe.py).Path
if ($LASTEXITCODE -ne 0) { throw 'P0-03D review failed' }
```

保持交接板写入范围。不得修改独立探针或弱化既有测试。补开发侧回归，复测 198 项、独立探针 5 项与触觉自检，分别报告新增测试、调用序列、任务记录和退出参数。更新开发报告与接口文档，交接 032 待 Codex 复核。未签收前不转 P1。
