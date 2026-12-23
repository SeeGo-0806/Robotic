# 055 · R06-A 第二轮独立核实

2026-12-22 · **B，有条件通过，暂不正式签收。R06-B 未启动。** [054 交叉审查](R06_A_ANTIGRAVITY_REVIEW_054.md)中 01B、05A 需收口。未修改代码、现役参数、标定或版本。本轮只做离线复核。

## 复核判断

**NEW-54-01B 部分成立，阻断签收。** [规划起点](../../packages/robot_core/robot_core/trajectory_planner.py#L173)拒绝任何正向超出，严格零位到 ready 可规划，J2 +0.0005°、+0.04° 均在第 0 点拒绝。前者旧检查返回 ok，但已经把 J2 裁到 0°。这不能证明原始正角合法。[现役文件](../../hardware/configs/safety_limits.yaml#L17)和冻结模型档案中 J2、J3 的软限、硬限上界均为 0°。不采纳直接加 0.1° 容差或把测量值裁成零后继续运动的建议。

从六轴各 −0.05 rad 开始，零目标，冻结模型同一初态、不同步进方式。数值是反馈角度，单位为度。

| 方法 | 250 步 J2 / J3 | 2000 步 J2 / J3 | 250、500、1000、2000 步分别规划至 ready |
|---|---|---|---|
| 原报告普通 mj_step | +0.03037 / +0.03849 | +0.03043 / +0.03842 | 均拒绝 |
| Studio 默认 step_with_gravity_comp，开启补偿 | −0.01226 / −0.01591 | 负值趋近 0 | 均通过 |

可复现未补偿模型中持续无法从该起点规划。默认补偿对照未复现，真机静差和设备读数准确性未验证。建议单独区分测量越界与正常回零，先检查仿真回零命令、稳态与反馈有效性。如保留硬限拒绝，应提供明确的故障原因及可验证的恢复条件。测试应包含精确零、微正角、补偿开关、重新获得合法反馈后恢复、46°→44° 仍拒。任何跨硬限的自动恢复策略需另行评估，不纳入一般规划豁免。

**NEW-54-05A 成立，建议同批修复再签。** [界面](../../apps/studio/ui_qt/main_window.py#L1686)和 [目标检查](../../packages/robot_core/robot_core/safety_guard.py#L277)接受四维末项 NaN、整数键字典，以及仅在合成实例禁用普通拦截时的低于桌面目标。三者界面均返回 True 并入仿真队列，工作进程使用的核心规划器均拒绝。未证实违规运动。入口复用严格三维有限数值校验，同时将 TABLE_Z_FLOOR 和 invalid_input 作为硬拒绝，验收应断言队列不变、缓存不变、合法输入仍能提交。

## 运行期风险与其余观察

**NEW-54-02 成立，建议作为 R06-B 首个阻断用例。** [工作区分支](../../apps/studio/sim/sim_workers.py#L674)改变约束但未撤销旧轨迹，[活动轨迹分支](../../apps/studio/sim/sim_workers.py#L848)仍输出关节参考。原探针使用 MiniRunner，9 个规划点加一次返回 None 的尾循环，10 次循环不等于 10 个新指令。独立测试改用项目 _SyncTrajectoryRunner、真实 S 曲线与原分支，运行一步后调用切换分支，只有 UI 覆盖层用 Mock。

| 纯内存合成切换 | 切换时最小余量 | 余下模型指令违规数 | 最小余量 |
|---|---:|---:|---:|
| 原组 01 起始姿态，J1 增加 0.25 rad，桌高 0 → 0.18 m | −176.46 mm | 605/605 | −176.46 mm |
| 追加 ready → Home，桌高 0 → 0.1908560374 m | +33.14 mm | 328/1188 | −33.14 mm |

追加组将桌高设在两端相对原桌面的最低安全余量中间。即使切换瞬间仍合规，也会在后续越界。应在切换时使旧计划失效，核对当前状态，要求按新约束重规划。若当前点已经违规，单纯清空轨迹不能恢复净空。此处复算的是指令姿态，没有发生实机接触，也没有证明动力学跟踪。

| 编号 | 复核结果及处置 |
|---|---|
| NEW-54-01A | 六轴各自上下界共 12 次单位往返无误拒。仅验证起点限位判断 |
| NEW-54-03 | 静态确认 [778 行](../../apps/studio/sim/sim_workers.py#L778) 在接受拖动之前释放面板控制权。应成功后切换，未运行完整 GUI |
| NEW-54-04 | 预热 50 次，2000 次 CPU FK。源码均值 117.49 μs，P95 134.10，P99 158.61。安装核心均值 116.87 μs，P95 138.33，P99 159.21。八次约占 16 ms 的 5.9%。仅作本机微基准，不保证实时性 |
| NEW-54-05B | 假时钟推进 120 ms，笛卡尔请求拒绝，未发送且无提示。建议与关节入口统一显示反馈过期 |
| NEW-54-05C | 假队列拒绝两次，步进和夹爪仍各显示一次目标提示。应按分发结果更新提示。未证明动作发生 |
| OBS-54-01 | 无 MuJoCo 的干净消费环境对空关节调用 FK，先报 ModuleNotFoundError。建议先校验输入并说明可选依赖 |
| OBS-54-02 | 旧限幅函数对 NaN 返回 ok，保留 NaN。sanitize_real_command 拦截 NaN，但七维全零截为六维且返回一个路点。建议在后续执行层统一轴数和有限值校验。未调用驱动 |

## 证据与复现

HEAD ba76d199bdb30798d84eef0a91ed869ebe8d0c7d。接手 248 条 Git 状态，较 054 仅新增审查报告。054 manifest 一致。原桌高 11、恢复 15、架构 7、Studio 调度 3 项均过，另复跑 054 Studio 冻结路径及 052 原反例，仍在第 119 个候选和第 4 段拦截。原专项通过不覆盖本次新增情形。

[独立探针](../../runtime_logs/r06a_audit_055/check.py) · [源码输出](../../runtime_logs/r06a_audit_055/run_source.txt) · [安装核心输出](../../runtime_logs/r06a_audit_055/run_wheel.txt) · [无 MuJoCo 探针](../../runtime_logs/r06a_audit_055/clean.py) · [干净环境结果](../../runtime_logs/r06a_audit_055/clean.txt) · [回归日志目录](../../runtime_logs/r06a_audit_055)。复用冻结输入，自写探针，未执行 Antigravity 脚本。1.0.2+review.54 摘要 80a26c232f7e49dc07686f165768bae6111846cd89187a6130b42693cfacbecd，28 个 Python 文件与工作树和已装文件一致。两次 CPU 运行使用 msdk 依赖和工作树 Studio 提取分支，clean.py 独用 054 干净 venv。PASS 表示复现观察，包含缺陷。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:CHECK_WHEEL=$null
$env:TEMP=$env:TMP=(New-Item -ItemType Directory ('runtime_logs/a055_'+[guid]::NewGuid().ToString('N'))).FullName
Set-Location runtime_logs
$consumer='a54_mlhmhi4d/runtime_logs/p201_ulkyxp8a/consumer/Scripts/python.exe'
& $consumer -I -B -X utf8 r06a_audit_055/clean.py 2>&1|Tee-Object "$env:TMP/clean.txt"
if($LASTEXITCODE){throw 'consumer'}
foreach($case in 'packages/robot_core/tests/test_table_guard.py','packages/robot_core/tests/test_table_recovery.py','packages/robot_core/tests/test_architecture_boundaries.py','apps/studio/tests/test_studio_motion_gate.py','runtime_logs/r06a_054/studio.py','runtime_logs/r06a_052/numeric.py'){
$log=Join-Path $env:TMP ((Split-Path $case -Leaf)+'.txt')
& $py -I -S -B -X utf8 p202_045/matrix.py $case 2>&1|Set-Content $log
if($LASTEXITCODE -or (Get-Content $log) -notcontains 'BLOCKED []'){Get-Content $log -Tail 6;throw $case}
Get-Content $log|Select-String '^Ran |^PASS|^servo held'}
foreach ($side in 'source','wheel') {
    if ($side -eq 'wheel') {$env:CHECK_WHEEL='1'}
    & $py -I -S -B -X utf8 p202_045/matrix.py runtime_logs/r06a_audit_055/check.py
    if ($LASTEXITCODE) {throw $side}
}
$env:CHECK_WHEEL=$null
~~~

下一卡先处理 01B 和 05A，补齐正反例及提示一致性，再决定签收。R06-B 的执行期约束变更、MIT 与 POS 仍开放。Ubuntu 和 P3 保留。
