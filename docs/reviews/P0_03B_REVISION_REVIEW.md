# P0-03B 第二轮独立复核

2026-12-19 · Codex · 交接 017 · **退回三处修复，暂缓 P0-03C**

对照[任务书第 2 节](P0_03B_TASK.md)、[开发报告第 9 节](P0_03B_DEVELOPMENT_REPORT.md)、[README](../../packages/robot_core/README.md) 与[首轮意见](P0_03B_ENGINEERING_REVIEW.md)。上轮九个失败用例全部转绿。以下问题仍涉及原卡的取消、唯一通知及必要发送失败处理。

## 可直接转发给 Antigravity

> 接手 017，继续 P0-03B。读本报告和原任务书。只修复 R1–R3，优先处理回调中取消后仍发出释放目标。保留双通道队列、A 契约、既有改动与测试，在原 B 测试中追加生产循环回归。不要修改 Codex 探针。复跑原 132 项（已含首轮 10 项）、本轮 5 项和触觉 Mock 自检，分列新增测试。更新开发报告、对应说明和交接板，交 Codex 复核。禁止连接硬件、修改控制参数、训练、提交或进入 C/D。

## 复现与验收

以下行号对应 016 工作树的 [real_robot_worker.py](../../apps/studio/drivers/real_robot_worker.py)。[增补探针](p0_03b_revision_probe.py)通过内存 SDK、假时钟和模拟反馈运行生产 `_worker_loop`。每项独立创建控制器。

### R1 · 释放准备期间取消，仍下发并报告成功

`test_cancel_from_superseded_grasp_callback`，W 708–722、1316–1346。先排入抓取再排入释放。释放出队通过取消检查后，驱动调用旧抓取的结束回调。回调内调用 `cancel_motion()` 并返回，此时 SDK 发送次数为 0。随后驱动仍发送夹爪目标 506，释放回调为 True。无取消对照正常发送一次。

取消发生在旧回调执行期间，新释放已经出队但尚未登记为活动释放。应在外部回调返回后、登记和执行前检查当前命令是否失效，确保取消与接管之间没有遗漏。不能持锁执行外部回调。验收要求该请求零发送、唯一失败通知、无残留。核查同类回调重入边界。

### R2 · 手动夹爪接管后，旧释放请求直到线程退出才得到通知

`test_manual_takeover_settles_release_before_exit`，W 1452–1461、1545。先提交释放至 900，再经适配器异步提交手动目标 400。生产循环已发送 400，进入退出清理时旧释放回调仍为 `[]`，清理后才为 `[False]`。手动分支停止力控时只结算了抓取，遗漏活动释放。

验收要求接管时按请求身份结算被取代的释放，旧等待方及时收到唯一失败通知，后续退出不能重复通知。保留手动目标正常执行和满队列拒绝时零部分操作。

### R3 · MIT 路径末端必要夹爪帧被拒绝，路径仍回调成功

`test_stream_end_rejected`，W 1154–1172、1474–1489。假 SDK 接受 MIT 路径帧，最终 `gripper_end=650` 的 `set_robot_state` 返回 False。末端调用恰好一次，路径回调却为 True。仅将返回值改为 True 的对照正常通过。

长路径分支忽略 `_send_latched_gripper_only` 的返回值。必要帧明确失败时组合动作必须失败一次，不重发已完成的路径，不推断物理停止。检查最终保持帧的失败处理，保持现有控制算法和参数。

## 离线验证记录

Windows / msdk / Qt offscreen。原 A 套件 85、B 驱动 14、桥接 7、Studio 16、[首轮独立探针](p0_03b_review_probe.py) 10，合计 **132/132**，各脚本退出码 0。触觉 Mock 自检另计 5 条临时样本。新增 5 项连续两次均为 2 个正例通过、3 个反例失败，退出码 1。未验证真机、Ubuntu、物理停止或原生阻塞 I/O。抓取回归使用 CPU。

原套件见 [A 复跑命令](P0_03A_ACCEPTANCE.md)、[B 报告第 5 节](P0_03B_DEVELOPMENT_REPORT.md)及首轮复核。两份 B 探针分别运行。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -X utf8 ..\docs\reviews\p0_03b_review_probe.py
& $py -B -X utf8 ..\docs\reviews\p0_03b_revision_probe.py
```

复核 SHA-256 前 12 位为 command_queue `8ACB2AD7FF7B`、real_robot_worker `9B4638A539F1`、alicia_m `B2407D89A7CB`、驱动测试 `4453EA77E519`、桥接测试 `64AB7507F6DF`。
