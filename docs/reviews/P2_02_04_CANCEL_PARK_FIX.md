# P2-02 第 4 项 · 取消与停泊故障修复复核

2026-12-20 · 交接 042 → 043 · Codex 开发与离线复核

**仅关闭本轮两类离线阻塞。** [原基线](P2_02_04_CONTROLLER_BASELINE.md)的 4 个反例全部转绿。控制器没有迁移，Studio 依赖仍保留，第 4 项及整套控制器未签收。全程只运行隔离进程和假设备，没有连接硬件、修改现役配置或执行真实控制。

## 对照证据

取 `C:\Robotic` 未提交工作树，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。接手时 186 行状态与上一轮结束一致，包括此前已修改控制器及未跟踪队列。未用 Git HEAD 代替本地版本。证据目录在本地 `runtime_logs`，不入库。

| 输入与注入时机 | 修复前 | 修复后 |
|---|---|---|
| 夹爪 420，前馈期间另一线程取消，确认后恢复计算 | 1 帧，False 一次 | 0 帧，False 一次，cancelled |
| 同上，无回调 | 1 帧，completed | 0 帧，cancelled |
| 力控释放到 900，同一时间窗 | 1 帧，False 一次 | 0 帧，False 一次，cancelled |
| POS 发送前已在目标，发送后所有 all 读取均失读 | 4 次失读仍确认 | 本次 33 次失读，0 个新读数，清理完成，停泊未确认 |
| 对照，正常连续新反馈 | 可确认 | 可确认，夹爪仍为 420 |

失读次数随调度变化，断言针对确认位、有效读数和发送结果。模拟发送数以假 SDK 方法调用计。控制器退出完成与停泊成功分别记录。

1. `p202_041` 旧证据 41 个文件原样保留。`p202_042/before18.json` 与 `p202_041/all_v2.json` 的 SHA-256 同为 `074F7564208EBE480216994ED3664B1A3A53D4CA5BDF716E9EA5CDE75F522465`。生产代码修改前实测 14/18。
2. `p202_042` 存有 `inputs.json`、`extra.json`、`old_logs.json`、`before.txt`、`after.txt` 及候选补丁与各轮输出。`controlAll` 仅升级正例假数据时间戳、保留旧控制逻辑，仍失败 4 项。`controlEdges` 也失败，`controlReg` 通过 44 项。`v3all/edges/reg` 记录首次隔离候选通过结果。`v4all/edges/reg` 在内存中验证阻塞时明确返回 False、正常返回 True 的调整。候选加载器依赖各阶段源文件，只作历史证据，当前代码请使用下方命令。
3. 首次扩展回归拦截了旧用例未替换的 MuJoCo 调用，并发现普通关节回归用例的假轮询没有返回样本。扩展组改用前馈替身，限制新鲜度判定在停泊目标，保留普通动作既有到位语义。初版阻塞取消抛异常，复核发现三个旧业务脚本在信号处理函数直接调用取消，最终改为布尔反馈，避免额外异常中断清理。未改旧业务入口。
4. 最终磁盘版本的独立输出在 `runtime_logs/p202_042_b7ece6ec-cd84-4b8c-ab5e-ebee80442ffd/`，含 `exitcodes.txt` 及每组的 .txt、.json。6 个新进程退出码均为 0。`p202_042/final_path.txt` 指向该目录，`audit.txt` 和 `final_hashes.json` 用于复核。

| 组别 | 结果 | 边界 |
|---|---|---|
| all、all_repeat | 各 18/18 | 原矩阵。成功假读数模拟每次实际收到新帧，取消测试额外要求确认返回 True |
| gate | 4/4 | 单独重跑原失败项，已包含在 all |
| edges、edges_repeat | 各 12/12 | [新增边界测试](../../packages/robot_core/tests/controller_fault_cases.py)，含子用例 |
| regression | 44/44 | 队列生命周期、退出、适配器桥接、平台退出策略。与 all 部分重叠，未重跑全部 P0 |

## 修改与约束

- [RealRobotController](../../apps/studio/drivers/real_robot_worker.py) 在夹爪、关节、MIT 流式帧与力控发送边界复查命令。取消先使旧代际失效，再等待单次已进入发送的调用退出。前馈计算、结算回调在发送锁外进行。`cancel_motion()` 原返回 None，现返回 bool。True 表示本次软件取消已确认，False 表示等待发送锁 0.5 秒仍未确认，已有取消请求保持有效。该等待上限仅约束发送锁。旧调用点忽略返回值，不能据此宣称已物理停止。已交给 SDK 的帧无法撤回。保留已有 HOLDING 的持物策略。
- [命令队列](../../apps/studio/drivers/command_queue.py) 在锁内落定终态时，过代运动命令不能按迟到成功结算。保留原类型的取消返回值、锁外唯一回调和新代际接收。未测试任意自定义任务绕过控制器自行调用 SDK 的行为。
- 停泊只接受发帧后连续 3 个严格递增的新样本。普通 POS 与 MIT 流式停泊都检查。按本机只读 SDK 源码，`api/synria_robot_api.py` 的 all 读取返回缓存，`hardware/device.py` 创建 JointState 时写入 `time.time()`。这与 `types/state.py` 的 perf_counter 注释不一致。用主机墙钟判定收包时间、单调时钟限定等待，不能推断设备采样时刻。不同 SDK 时钟域需独立确认。
- 本轮采用保守的软件确认条件。帧龄上限 100 ms，时间戳不得早于或等于确认起点，不得在未来。检查六轴有限角度、速度，最大误差 ≤ 2.2° 且最大速度 ≤ 2°/s。失读、重复、过期、无速度、非有限或越界不能累计连续次数。MIT 发送完成后额外等待最多 1.5 秒进行到位检查，读取阻塞本身无法由 Python 截断。未调整现役安全限位、速度表或标定。
- 额外测试覆盖发送中取消、阻塞与重入、结算前取消、旧命令和新一代交错、无主释放、MIT 取消及拒绝、读数恢复和最终读取期间取消或过期。隔离器禁止原生设备模块、串口、子进程及网络连接，输出要求 `blocked=[]`、`loaded=[]`。模拟不提供真实总线延迟、机械停止距离、夹持效果或物理停泊精度证据。

## 完整复现命令

Windows PowerShell，在主仓现有 msdk 上运行 [隔离入口](../../packages/robot_core/tests/controller_baseline.py)。每个组独立启动，使用新证据目录，保留旧记录。输出为正式 Studio 入口，不启用预演。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$test = '..\packages\robot_core\tests\controller_baseline.py'
$dir = (New-Item -ItemType Directory -Path ("p202_042_" + [guid]::NewGuid())).FullName
$expected = @{all=18; gate=4; edges=12; regression=44}
"evidence=$dir"
foreach ($name in 'all','gate','edges','regression','all_repeat','edges_repeat') {
    $group = $name.Split('_')[0]
    & $py -I -S -B -X utf8 $test --group $group 2>&1 |
        Tee-Object "$dir/$name.txt" | Out-Null
    $code = $LASTEXITCODE
    "$name=$code" | Add-Content "$dir/exitcodes.txt"
    $json = Get-Content "$dir/$name.txt" -Tail 1
    $result = $json | ConvertFrom-Json -ErrorAction Stop
    $json | Set-Content "$dir/$name.json" -Encoding utf8
    "$name rc=$code tests=$($result.tests) passed=$($result.passed)"
    if ($code -or !$result.passed -or $result.failed.Count -or $result.loaded.Count -or
        $result.blocked.Count -or $result.tests -ne $expected[$group] -or
        $result.queue_module -ne 'studio.drivers.command_queue') { throw "$name failed in $dir" }
}
```

下一卡仍为第 4 项。先独立评审接口与未覆盖的传递依赖，再决定迁移范围。没有实际硬件、跨平台或跨批完整回归证据前不签收整项。
