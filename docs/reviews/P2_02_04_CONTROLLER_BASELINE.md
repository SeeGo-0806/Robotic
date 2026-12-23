# P2-02 第 4 项 · 控制器离线基线与迁移阻塞

2026-12-20 · Codex · 交接 041 → 042 · **未签收，暂停生产迁移**

共 18 项，14 项基础检查通过，4 项故障断言失败。两类阻塞均可在本机隔离进程复现。取消返回后仍向假设备发帧，停泊后无新遥测仍确认到位。旧控制器和队列、适配器、配置、旧调用入口均未修改。没有迁移后发布物，静态例外仍为 1 项。

## 现场与证据

- 主仓 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。起始状态与 040 的 `after.txt` 一致，184 行，无未合并索引。控制器、Alicia-M 适配器已有修改，队列和部分测试未跟踪。复现使用这些工作树文件，单独检出 HEAD 不等价。
- 本地证据 `C:\Robotic\runtime_logs\p202_041\`。`before.txt`、`after.txt`、`inputs.json`、`queue_inputs.json`、`audit.txt`、`final_hashes.json` 分别用于核对状态与文件摘要。控制器输入 SHA-256 为 `B20AF360C2E39E007FB83B3FB1E57E7320ABF9E1000CB8E1E048C06F2BA914B2`，队列为 `8ACB2AD7FF7B91A713A23BC4BA31019CC3A8FD986162E3851AF75FE7078DB470`。
- [专项入口](../../packages/robot_core/tests/controller_baseline.py) 要求全新 msdk 进程、`-I -S -B`、启用断言、从 runtime_logs 运行。手动添加依赖路径，不执行 .pth。导入前拦截真实 SDK、serial、USB、HID、MuJoCo 和 Qt，审计串口路径、网络连接和子进程。假 SDK 只在测试上下文注入，使用假状态和模拟发帧，FK 与前馈用替身。生产线程逻辑仍来自本机源码。日志中的 `release io err` 是故意注入的释放异常。
- 早期 `first.txt` 等试跑的审计器拦住 NumPy 调用 Windows 版本查询的子进程，`ver.txt` 有堆栈。最终隔离进程使用 `sys.getwindowsversion()` 提供版本，保留拦截器。以下最终记录均为 `blocked=[]`、`loaded=[]`，不跳过测试。未接入任何真实设备。

| 最终日志名（同名 .txt 和 .json） | 退出码 | 结果 |
|---|---|---|
| baseline_v2 | 0 | 14/14，4 个新增基础用例，10 个相关既有用例 |
| gate_v2 | 1 | 0/4，三个发帧反例与一个停泊反例 |
| all_v2、all_recheck | 各 1 | 原入口各 14/18，结构化记录相同 |
| baseline_preview | 0 | 仅队列在内存中换导入名，14/14 |
| all_preview、all_preview2 | 各 1 | 同一份队列源码通过临时别名加载，各 14/18，四个失败完全保留 |

`exitcodes.txt` 记录退出码，`comparison.txt` 记录逐字段对照。两个原入口进程及两个预演进程独立运行。只归一化 `queue_module` 后，全部结构化观测、失败名称、数量和隔离字段相同。次数不叠加。内存预演在禁止导入 Studio、apps、projects 的阶段加载原队列，随后把旧模块名绑定到同一对象供 Studio worker 使用。**只证明这些用例下队列可以独立加载和转发**。它没有消除最后一处实际依赖，也不能证明 wheel 已可独立运行控制器。

## 通过的范围

| 领域 | 输入、断言和可观测结果 |
|---|---|
| 队列与回调 | 容量 2，第三项明确拒绝。急停先清退两项，抛错和重入回调不阻塞后续回调。活动项失联结算后迟到成功无效。重置后无旧命令 |
| 正常及故障下发 | 先取消两次，再投递成功、拒绝、异常三项。四个回调依次为 False、True、False、False，只有后三项调用模拟发送。桥接测试覆盖队满拒绝和等待超时不沿用旧 HOLDING |
| 停泊与退出 | POS 模式，保持模拟夹爪 420。成功、拒绝、异常、跳过四种情况分别确认 True、False、False、False。阻塞超时保留句柄，回调内断开不自等待，满队列退出不下发。异常、急停、疑似持物及过期证据按退出策略不自动停泊 |
| 力控 | 触觉无效或取值抛错，均得到唯一 SAFETY_STOP，轨迹 failed，模拟发送 0 次。覆盖释放发帧失败、读状态期间取消、取消释放与已有 HOLDING 保留。该结果只适用于已测时点 |

## 未通过的四个故障用例

### A · 取消完成后仍下发（3 项）

在生产 `_worker_loop` 进入重力前馈计算时停住替身，另一线程记录发送次数为 0 并调用 `cancel_motion()`。必须等该调用返回后才恢复计算。事件确定先后顺序，超时、线程未退出、未进入注入点均导致测试失败。发帧数指 `Mock.set_robot_state` 调用次数。

| 输入 | 预期 | 实际 |
|---|---|---|
| 手动夹爪 420，带回调 | 0 帧，False 一次，cancelled | **1 帧**，False 一次，cancelled |
| 手动夹爪 420，无回调 | 0 帧，cancelled | **1 帧，completed** |
| 力控释放，目标 900 | 0 帧，False 一次，cancelled | **1 帧**，False 一次，cancelled |

[控制器](../../apps/studio/drivers/real_robot_worker.py) 的 `_send_latched_gripper_only` 和 `_step_adaptive_gripper_once` 在计算前检查取消，前馈返回至发送之间未重新核对本次命令。传入回调会开启等待，后续等待能发现取消，但先前发送已经发生。无回调立即返回的分支还会把成功受理记录成完成。对照正常关节路径 `_execute_firmware_move` 在计算后有中止检查。

后续修复应覆盖发送前的取消代际、停止和力控所有权变化，并定义取消与已进入发送的竞态边界。避免在持锁时执行外部回调或无限等待 SDK。验收需同时检查发送次数、状态轨迹和唯一回调，保留正常持物语义。

### B · 没有新遥测仍确认停泊（1 项）

模拟 POS 连接时角度已在停泊目标，夹爪 420。只在首个发送后将所有 `get_robot_state("all")` 改为返回 None。4 次读取中有效返回 0 次，`park_executed=True`、`park_confirmed=True`、`completed=True`。期望资源清理可完成，但 `park_confirmed=False`。

`_poll_once` 失读直接返回，`_execute_firmware_move` 继续检查旧缓存，连续满足到位条件，`_safe_park` 记录确认。[平台清理](../../packages/robot_core/robot_core/platform.py) 依赖该确认位。后续应让等待逻辑区分本次有效更新与缓存，缺失帧不得累计到位次数。增加连续失读、间断恢复、异常、过期和超时对照，分别检查清理和到位。当前模拟只区分有无有效返回，未证明设备时间戳新鲜度。

## 完整复现命令

Windows PowerShell，沿用现有 msdk。每次创建独立目录保留旧证据。无参数组时默认执行 all。仅基础组成功不能作为签收依据。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$test = '..\packages\robot_core\tests\controller_baseline.py'
$cl = (New-Item -ItemType Directory -Path ("p202_041_" + [guid]::NewGuid())).FullName
foreach ($name in 'baseline_v2','gate_v2','all_v2','all_recheck','baseline_preview','all_preview','all_preview2') {
    $group = $name.Split('_')[0]
    [string[]]$extra = @()
    if ($name -like '*preview*') { $extra = @('--preview-queue') }
    & $py -I -S -B -X utf8 $test --group $group @extra 2>&1 |
        Tee-Object "$cl/$name.txt" | Out-Null
    $code = $LASTEXITCODE
    "$name=$code" | Add-Content "$cl/exitcodes.txt"
    $json = Get-Content "$cl/$name.txt" -Tail 1
    $obj = $json | ConvertFrom-Json -ErrorAction Stop
    if ($obj.loaded.Count -or $obj.blocked.Count) { throw "isolation $name" }
    $json | Set-Content "$cl/$name.json" -Encoding utf8
    "$name rc=$code tests=$($obj.tests) failed=$($obj.failed.Count)"
}
$ErrorActionPreference = "Stop"
function Compare-QueueRuns($name1, $name2) {
    $a = Get-Content "$cl/$name1.json" -Raw | ConvertFrom-Json
    $b = Get-Content "$cl/$name2.json" -Raw | ConvertFrom-Json
    if ($a.queue_module -ne 'studio.drivers.command_queue') { throw $name1 }
    $expected = if ($name2 -like '*preview*') { 'robot_core.command_queue' } else { 'studio.drivers.command_queue' }
    if ($b.queue_module -ne $expected) { throw $name2 }
    if ($a.loaded.Count -or $a.blocked.Count) { throw 'isolation' }
    $b.queue_module = $a.queue_module
    if (($a | ConvertTo-Json -Depth 12 -Compress) -cne ($b | ConvertTo-Json -Depth 12 -Compress)) { throw 'different behavior' }
    "$name1 = $name2 except queue module. tests=$($a.tests) failures=$($a.failed.Count)"
}
Compare-QueueRuns baseline_v2 baseline_preview
Compare-QueueRuns all_v2 all_recheck
Compare-QueueRuns all_v2 all_preview
Compare-QueueRuns all_v2 all_preview2
Get-Content "$cl/exitcodes.txt"
if (Select-String -Path "$cl/exitcodes.txt" -Pattern '=[^0]') { throw "Controller gate failed. Logs $cl" }
```

当前末行应明确失败。单独复现四个阻塞项用 `& $py -I -S -B -X utf8 $test --group gate`。修复后基础组、故障组、全部组都应退出 0。将来模块真正落盘时预演保护会主动拒绝覆盖，届时另用实际新旧导入、安装包和原始日志比较。

## 交接与当日索引

直接链路为 `AliciaMArmAdapter → studio.drivers.real_robot_worker → command_queue / safety_guard / smooth_motion / gripper_force_ctrl`。构造阶段还涉及动力学档案与触觉配置，运行时涉及场景 FK、MuJoCo、设备 SDK。Studio 的 robot_pack、主窗口、标定代码以及 grasp 的 hover_above_target、run_mit_sysid_and_tune、verify_scurve_soft_start 均需保留兼容。下一卡先处理 A、B 两类阻塞，修复单独评审，全部通过后再迁移。真实制动、夹爪执行、停泊、触觉性能、同步和 Ubuntu 安装均待独立验证。

以下为 2026-12-20 已有报告及各自命令，仅索引，未重跑整套历史验收。

- [P0-03D 完整回归](P0_03D_ACCEPTANCE.md) 和 [P2-01 Windows 安装](P2_01_ACCEPTANCE.md)
- [P1-01 标定与 P1-02 合成记录](P1_OFFLINE_034.md) 和 [P1-03 只读回放及合成误差](P1_03_REPLAY_BASELINE.md)
- [P2-02 第 1 项 M2](P2_02_01_M2_ACCEPTANCE.md) 和 [第 2 项安全与规划](P2_02_02_PLANNING_ACCEPTANCE.md)
- [第 3 项 D405](P2_02_03_D405_ACCEPTANCE.md) 和 [Synria](P2_02_03_SYNRIA_ACCEPTANCE.md)
