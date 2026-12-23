# P2-02 第 4 项 · 指令队列独立化

2026-12-20 · 交接 043 → 044 · Codex · **仅通过队列源码离线验收**。RealRobotController 留在 Studio，最后一处反向依赖仍存在，第 4 项未签收。

## 变动和可逆性

主仓 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，起始状态与 043 结束时一致。使用本地工作树，包括原先未跟踪的队列和 [043 修复](P2_02_04_CANCEL_PARK_FIX.md)。没有从 HEAD 还原文件。

- [新核心队列](../../packages/robot_core/robot_core/command_queue.py) 与迁移前的 Studio 实现 SHA-256 同为 `32AFD6443F9D1623899069D19416FD91F7A2933811D725EB328CAEF3F840C423`。没有改取消代际、优先级、锁或结算逻辑。
- [原入口](../../apps/studio/drivers/command_queue.py) 转发 DriverCommandQueue、QueuedCommand 和 MOTION_COMMAND_TYPES。测试断言旧入口和核心符号对象相同，控制器使用同一类。未新增控制器实例。旧模块名仍可导入，类的 `__module__` 已改变，跨版本序列化未验。
- [控制器](../../apps/studio/drivers/real_robot_worker.py) 只改一行导入。内存中反向替换该行后，文件摘要与迁移前相同。若需撤回接线，可仅恢复该行使用 Studio 兼容入口。若还需撤回实现位置，可将本轮核心文件按上述摘要核对后恢复到原路径，避免用旧提交覆盖 043 的更改。
- [隔离测试入口](../../packages/robot_core/tests/controller_baseline.py) 以 `--queue-only` 替代历史测试选项 `--preview-queue`。现在验证磁盘上的模块，旧报告的预演仅为历史证据。

## 验收对照

| 检查 | 迁移前 | 迁移后 |
|---|---|---|
| all，原控制器矩阵 | 18/18 | 18/18 |
| edges，并发与停泊边界 | 12/12 | 12/12 |
| regression，相关回归 | 44/44 | 44/44 |
| 无 Studio 的核心队列 | 原路径依赖 Studio 目录 | 单独进程通过 |

三组存在重叠。逐组用例名及结果一致，结构化数据只归一化 `queue_module`。三种发帧前取消场景均为 0 次发送、cancelled，两个有回调场景均仅一次 False。停泊失读不确认，正常新鲜反馈可确认，夹爪仍为模拟值 420。两轮失读轮询次数恰好相同，其他机器复跑时次数可能随调度变化。独立队列检查覆盖容量 1、队满拒绝、急停优先、清退后迟到成功无效、活动指令取消和重置。两个终态回调均为 False。

证据目录 `C:\Robotic\runtime_logs\p202_043\`。`before.txt`、`after.txt` 为状态，`inputs.json`、`final_hashes.json` 为摘要。`before_*`、`after_*` 分别保留三组 .txt、.json，`results.txt` 有退出码，`comparison.txt` 有比较结果，`queue_only.txt` 为独立探针，`audit.txt` 为保护核查。旧日志未覆盖。

## 复现命令

每条 Python 指令独立运行，禁用 site、用户路径与字节码。沿用原 msdk 及隔离器，禁止真实设备模块与实际 I/O。现场复跑使用新日志目录。迁移前当时运行相同的三组命令，`$phase` 取 before，没有使用新加的独立探针。

```powershell
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
Set-Location C:\Robotic\runtime_logs
$zl = (New-Item -ItemType Directory -Path ("p202_043_" + [guid]::NewGuid())).FullName
$phase = 'after'
$test = '../packages/robot_core/tests/controller_baseline.py'
Set-Location C:\Robotic\runtime_logs
foreach ($group in 'all','edges','regression') {
    $file = "$zl/${phase}_$group"
    & $py -I -S -B -X utf8 $test --group $group 2>&1 | Tee-Object "$file.txt" | Out-Null
    $rc = $LASTEXITCODE
    $json = Get-Content "$file.txt" -Tail 1
    $j = $json | ConvertFrom-Json -ErrorAction Stop
    "$phase $group rc=$rc tests=$($j.tests) passed=$($j.passed) module=$($j.queue_module)" | Tee-Object "$zl/results.txt" -Append
    if ($rc -or !$j.passed -or $j.blocked.Count -or $j.loaded.Count) { throw $file }
    $json | Set-Content "$file.json" -Encoding utf8
}
& $py -I -S -B -X utf8 $test --queue-only 2>&1 | Tee-Object "$zl/queue_only.txt"
if ($LASTEXITCODE) { throw 'queue-only' }
```

只读复核本次留存的前后结果，无需切换工作树。

```powershell
$zl = 'C:\Robotic\runtime_logs\p202_043'
$ErrorActionPreference = 'Stop'
foreach ($group in 'all','edges','regression') {
    $a = Get-Content "$zl/before_$group.json" -Raw | ConvertFrom-Json
    $b = Get-Content "$zl/after_$group.json" -Raw | ConvertFrom-Json
    $count = @{all=18; edges=12; regression=44}[$group]
    if ($a.queue_module -ne 'studio.drivers.command_queue' -or $b.queue_module -ne 'robot_core.command_queue') { throw 'module' }
    if (!$a.passed -or $a.tests -ne $count -or $a.loaded.Count -or $a.blocked.Count) { throw 'baseline' }
    $b.queue_module = $a.queue_module
    if (($a | ConvertTo-Json -Depth 15 -Compress) -cne ($b | ConvertTo-Json -Depth 15 -Compress)) { throw "samples $group" }
    $x = @(Get-Content "$zl/before_$group.txt" | Where-Object { $_ -match '^test_' })
    $y = @(Get-Content "$zl/after_$group.txt" | Where-Object { $_ -match '^test_' })
    if ($x.Count -ne $count -or ($x -join '|') -cne ($y -join '|')) { throw "cases $group" }
    "$group MATCH $count cases and structured results excluding queue_module"
}
```

## 限制和下一步

只验证 Windows 本地源码和 Mock，未构建新 wheel、未验证 Ubuntu、完整 UI、设备时间域、实际制动、夹持和停泊。无设备连接或真实 SDK 调用。现役安全参数、标定、硬件档案未变。下一步先核对控制器对动力学档案与 FK 场景构造的依赖，独立确定注入边界。没有迁移真实控制器、修改旧业务脚本或推送。
