# 053 · R06-A 独立核实与签收决定

2026-12-22 · **暂不签收，不启动 R06-B**。原 CR-01 与 CR-15 双指修复有效。[Antigravity 报告](R06_A_ANTIGRAVITY_REVIEW.md)给出 B，新增缺陷影响规划输入与 Studio 直控。不改写 052 历史证据。本轮仅核实，未修改业务代码或现役配置。

## 决定性证据

读 [独立输入](../../runtime_logs/antigravity_r06a_review_052/mujoco_compare_source.json) 的两组 qa、qb，未执行对方脚本。CPU MuJoCo 加载 p2044_before 冻结模型、qpos 和安全档案，合成零桌面。普通拦截开关开、关各一次。第一组第 2/6 段 link5 为 42.37 mm，第二组第 7/80 段右指为 −4.86 mm，均拒绝且关节路径为空。052 原反例仍第 4 段拦截。原专项 11/11、新增专项 12/12 通过。

**NE-10 成立，S1 阻断。** [sim_workers.py](../../apps/studio/sim/sim_workers.py) 482–501 只查两端。第二组起终最低腕点 87.44、141.94 mm，直控接受，中点 −59.93 mm。进一步抽取 832–837 行实际指令更新分支，以 cmd_joints=qa、速度设置 30、非 mocap、模型时间步长复算至 qb。1,486 个指令样本中 1,102 个最低腕点低于 45 mm，最低 −61.31 mm。这里计算指令对应的几何参考点，不包含动力学跟随或实物接触。简单限制步长或增加提示无法保证边界附近的安全。

## 逐项判断

| 编号 | 独立核实 | 处理决定 |
|---|---|---|
| NE-09 | 成立。提取 set_state 分支，关节拒绝后仍停力控 1 次，夹爪目标从 123 变为 900，panel_owns_pose 也被置真 | 阻断。组合命令先检查再一起更新，拒绝不改变控制权、夹爪、力控和原轨迹 |
| NE-11 | 成立。[main_window.py](../../apps/studio/ui_qt/main_window.py) 1609–1649 原函数搭配 Mock。FK 拒绝时未发指令但缓存已改。FK 通过、假队列返回 False 时界面仍报 True。sync_plan=True 仍走单点，未读取起点 | 阻断。核对新鲜起点、按请求规划，缺证据拒绝。仅成功入队后更新缓存，入队和到位分开。未运行真实控制器 |
| NE-04A / 04B | 成立且范围扩大。合成软限 ±45°，关节路径前两点 46°、44°，首点未经限位拒绝。57° 到 0° 被跳变检查挡住，但 46° 到 44° 的受控 IK 在 MoveL、Arch 均成功，首点仍 46° | 阻断。所有规划入口统一检查真实起点，禁止用裁剪替换真实起点 |
| NE-08 | 成立。34.4° 跳变默认 14° 拒绝，NaN 和正无穷均成功 | 阻断。前置校验有限正数，覆盖步长和抬升参数 |
| NE-02 | 成立。空、三维、字符串分别 ValueError、ValueError、TypeError。另测一维 IndexError，七维全零被截为六维并通过 | 收口前统一六轴形状、类型、有限性检查，失败返回结构化拒绝 |
| NE-01 | 成立。派生报告与调用方共享 alerts，原报告出现 danger 但 blocked 仍为 False | 隔离可变字段，补调用方不变断言 |
| NE-05 | 复现。余量 −0.20 到 +0.05 mm 仅改善 0.25 mm，按现有规则拒绝 | 符合严格大于 0.3 mm 的契约，保留 |
| NE-07 | 成立。非法模式 bad 被当成 MoveL 且成功 | 明确拒绝未知模式，避免替用户选择轨迹 |
| NE-NOTE-1 | 有条件成立。桌高 −0.0104 m，直接米制相加余量为 0，通过。先转毫米再加再转回产生 −1.73×10⁻¹⁵ mm，拒绝 | 记录换算顺序，保留保守拒绝，不调安全参数 |
| NE-03 / 06 | 对方探针中的保护正例。关闭普通开关仍拦截腕部，10 mm 目标低于合成 15 mm 围栏也被拒绝 | 保留，非新增缺陷 |

审查报告中沿用的 CR-02 至 CR-14 等后续风险仍依[上轮逐项核实](R06_CODEX_CROSS_REVIEW_RESPONSE.md)跟踪。本轮没有重新认证旧包、执行层、原生 SDK、Ubuntu 或 P3。读取对方干净环境结果，仅作旁证。

## 复现与复核边界

HEAD ba76d199bdb30798d84eef0a91ed869ebe8d0c7d。接手 243 条状态，相比 052 只新增审查报告。接手时 052 manifest 逐项一致。独立脚本提取当前源码函数及分支，在假上下文执行，无 Qt 桌面、设备或 SDK I/O。脚本 PASS 表示复现当前观察，修复时须反转缺陷断言。保留最初两次探针失败记录，分别为一维 IndexError 和换算顺序差异。以最终重跑为准。

[脚本](../../runtime_logs/r06a_audit_053/audit.py) · [完整输出](../../runtime_logs/r06a_audit_053/audit.py.txt) · [原反例](../../runtime_logs/r06a_audit_053/numeric.py.txt) · [原专项](../../runtime_logs/r06a_audit_053/test_table_guard.py.txt) · [新增专项](../../runtime_logs/r06a_audit_053/test_table_recovery.py.txt)

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:TEMP=$env:TMP=(New-Item -ItemType Directory ('runtime_logs/a053_'+[guid]::NewGuid().ToString('N'))).FullName
Set-Location runtime_logs
foreach($case in 'packages/robot_core/tests/test_table_guard.py','packages/robot_core/tests/test_table_recovery.py','runtime_logs/r06a_052/numeric.py','runtime_logs/r06a_audit_053/audit.py'){
    $log=Join-Path $env:TMP ((Split-Path $case -Leaf)+'.txt')
    & $py -I -S -B -X utf8 p202_045/matrix.py $case 2>&1 | Set-Content $log
    if($LASTEXITCODE -or (Get-Content $log -Tail 1) -ne 'BLOCKED []'){throw $case}
    Get-Content $log|Select-String '^Ran |^PASS|^NE10 command'
}
~~~

## 下一张卡

先做 R06-A 补修。复用核心规划器，检查实际起点与待执行的指令路径，避免另写一套 Studio 安全逻辑。无法验证的直控请求应拒绝。补拒绝后零副作用、队列拒绝、普通安全路径可执行及本轮反例测试。将修复后的源码和临时包交叉复核后再决定签收。R06-B 流式与 POS 仍未开启。
