# P0-03B 驱动队列与动作生命周期 · 第四轮签收

**2026-12-19 · Codex · 交接 021 · 离线软件验收通过**

按[任务书](P0_03B_TASK.md)复核[交付 020 第 11 节](P0_03B_DEVELOPMENT_REPORT.md)。[首轮](P0_03B_ENGINEERING_REVIEW.md)、[第二轮](P0_03B_REVISION_REVIEW.md)、[第三轮](P0_03B_THIRD_REVIEW.md)的独立反例均已通过。签收主仓 HEAD `ba76d19` 上含未提交修改的工作树。

## 019 两项阻断关闭

| 生产循环故障注入 | 本次结果 |
|---|---|
| 先释放到 900，再提交保持原关节角并显式设置夹爪到 400 的组合命令 | 假 SDK 只收到 400。旧释放回调一次 False，新命令一次 True。旧目标没有继续下发。 |
| 读取夹爪缓存时由另一线程完成取消，再放行读取 | 未发送 506，只收到一次 False。无取消对照发送一次 506 并回调 True。 |

核查 [接管方法](../../apps/studio/drivers/real_robot_worker.py#L318)、[固件分支](../../apps/studio/drivers/real_robot_worker.py#L996)与[释放激活](../../apps/studio/drivers/real_robot_worker.py#L1430)。显式夹爪指令共用接管逻辑。读取状态后在控制器锁内复查取消、停止代际和就绪状态，再激活请求。新增回归覆盖短路径、前置拒绝、纯关节持物及抓取准备期停止。

## 复测结果

Windows msdk、Qt offscreen、模拟设备。所有脚本退出码为 0。P0-03A 85，驱动 19，桥接 7，Studio 3+13，独立探针 10+5+4，合计 **146/146**。最后 4 项连续复跑 4 次，计数只算一次。另计触觉 Mock 自检 5 条临时样本。抓取回归使用 CPU。

先按 [A 验收命令](P0_03A_ACCEPTANCE.md)运行 85 项与触觉自检，再运行以下 61 项。

```powershell
Set-Location C:\Robotic\runtime_logs
$env:QT_QPA_PLATFORM = 'offscreen'
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
foreach ($file in @(
    '..\apps\studio\tests\test_driver_queue_lifecycle.py',
    '..\packages\robot_core\tests\test_alicia_queue_bridge.py',
    '..\apps\studio\tests\test_grasp_and_safety.py',
    '..\apps\studio\tests\test_v4_modules.py',
    '..\docs\reviews\p0_03b_review_probe.py',
    '..\docs\reviews\p0_03b_revision_probe.py',
    '..\docs\reviews\p0_03b_handoff_probe.py'
)) {
    & $py -B -X utf8 (Resolve-Path $file).Path
    if ($LASTEXITCODE -ne 0) { throw $file }
}
```

复核前后 SHA-256 前 12 位一致。command_queue `8ACB2AD7FF7B`、real_robot_worker `5852045180E8`、alicia_m `B2407D89A7CB`、驱动测试 `1ACC3610D7A6`、桥接测试 `64AB7507F6DF`。

仅验证上述软件路径。未接硬件，未验证 Ubuntu、真实物理停止、阻塞中原生 I/O 的抢占或全部并发交错。退出清理转 [P0-03C](P0_03C_TASK.md)，应用业务动作失败传播留给 P0-03D。P0-03 总卡未结案。
