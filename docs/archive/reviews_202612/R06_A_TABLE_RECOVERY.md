# 052 · R06-A 规划阶段桌面净空整改

2026-12-22 · Codex 开发及 Windows 离线自测通过 · **待 [Antigravity 独立复核](R06_A_ANTIGRAVITY_BRIEF.md)**

[原审查](R06_ANTIGRAVITY_CROSS_REVIEW.md) 的 CR-01 和 CR-15 双指部分已在工作树整改。[逐项复核](R06_CODEX_CROSS_REVIEW_RESPONSE.md)的其余问题保持开放。保留 050/051 的历史安装和测试结果，暂停采信原安全结论。正式 1.0.2 仍可复现问题，仅作离线对照。没有发布、替换开发环境或进入 P3。

## 首要反例

冻结 CPU MuJoCo 模型 `runtime_logs/p2044_before/{model.mjb,guard.json,qpos.npy}`，合成桌高 0 m。NumPy 默认随机生成器种子 20261222，第 7163 号候选（从零计）。以下为模型关节弧度，仅供离线复算。

~~~text
q0 = [-1.6587089203049032, -2.999508025352655, -0.08129343602972217, 0.8721799037763773, -1.1909459646452416, 0.7276978949084802]
q1 = [-1.205280274699828, -3.001966313430247, -0.18539133182614875, 0.7568873416231904, -1.3569687271028552, 0.8490020355278585]
~~~

用 q0 + k/13 × (q1 − q0) 复算 k=0…13。最低指尖由 124.89 升至 130.00 mm，但最低腕点由 50.48 降至 27.70 mm。k=3 时最低腕点 45.14 mm，k=4 时 link5 为 43.37 mm，低于 45 mm。原路径 14 点中 10 点越界。指尖抬高无法证明腕部安全。

| 输入实现 | 开启拦截 | 关闭普通拦截 | 证据 |
|---|---|---|---|
| 改前工作树 | 意外成功，14 点 | 首次断言失败后中止 | [红测](../../runtime_logs/r06a_052/before_numeric.txt) |
| 051 原包 1.0.2 | 成功，14 点 | 成功，14 点 | [原包对照](../../runtime_logs/r06a_052/old.txt) |
| 改后工作树 | 第 4 段拒绝，0 点 | 同左 | [最终复算](../../runtime_logs/r06a_052/final_numeric.txt) |
| 临时安装 1.0.2+review.52 | 第 4 段拒绝，关节和 XYZ 均空 | 同左 | [临时包对照](../../runtime_logs/r06a_052/review.txt) |

两次包对照分别使用新进程，从原 wheel 和临时安装目录导入核心，复用 msdk 的数值依赖，核验路径与包摘要。临时安装的 Python 源文件逐一与 wheel 及最终源码比对。这里验证模型阈值和离散采样，不能由此断言实机接触、采样间连续轨迹安全或实测精度。

## 实现与取舍

- [safety_guard.py](../../packages/robot_core/robot_core/safety_guard.py) 从同一姿态读两个指尖 site 与 link4、5、6 的 body 原点。所有有效部件分别报告距桌高度和扣除下限的余量，单位 mm。等于下限允许。旧 min_clearance_mm 取双指真实最小值。任一缺失或非有限则整次无效，禁止部分放行。FK 和运行时共用判定。模型参考点不代表整个实体包络。
- [trajectory_planner.py](../../packages/robot_core/robot_core/trajectory_planner.py) 同时保护关节插补、MoveJ、MoveL、Arch。普通路径检查起点和每个采样点，取消指尖抬高例外及 999 兜底。普通拦截开关无法放行桌面违规。关节插补若待输出值与实际限幅检查姿态不符则拒绝。失败不返回可执行前缀。
- 新增仅限关键字的 table_recovery，默认 False。显式 True 要求检查开启、起点已有桌面越界。仍违规的每一项每步须改善超过 0.3 mm，保留 1e-12 mm 数值保护。上一点尚有违规时，其余点不能退化。全程不得新增或重新越界，最终全部合规。恢复净空后，正常区内移动不要求持续增高。没有生产调用启用该选项。此选项只约束规划采样，无权绕过执行保护。
- [Studio 直控](../../apps/studio/sim/sim_workers.py) 取消指尖上升 0.5 mm 的特例，检查当前和目标，拒绝时不更新目标或清空轨迹。未增加直接控制的连续插值证明。
- [抓取仿真](../../apps/studio/tests/test_grasp_and_safety.py) 夹紧后双指约 0.19 mm，低于 2 mm。[直接搬运](../../runtime_logs/r06a_052/grasp.txt)被拒绝，[直接以恢复模式横移](../../runtime_logs/r06a_052/grasp2.txt)又因 link4 余量下降被拒绝。仅仿真测试显式请求 12 mm 竖直脱离，核对规划终点和仿真状态合规后再按原目标搬运。搬运下沉和最低指尖统计包含脱离段，未降低阈值。低位起点依旧存在，不声称全过程均满足 2 mm。

## 自测清单

| 范围 | 实际结果 |
|---|---|
| [新增专项](../../packages/robot_core/tests/test_table_recovery.py) | [工作树 12/12](../../runtime_logs/r06a_052/recovery4.txt)，[临时安装 12/12](../../runtime_logs/r06a_052/installed.txt)。合成位置，受控 FK/IK。含五点、失读、两指异向、迟发错误、阈值、恢复正反例、关节限幅，以及三种模式各三类拒绝。假控制器零路径提交，SAFETY_REJECTED 且 dispatched=False |
| [Studio 直控](../../runtime_logs/r06a_052/direct.txt) | 4/4。提取实际嵌套函数放入假闭包，腕低、失读、起点低拒绝，正常输入通过。未启动 GUI |
| [既有源码回归](../../runtime_logs/r06a_052/source.txt) | [原桌高 11/11](../../runtime_logs/r06_06ef123d96234859808f9f78019c7489/test_table_guard.txt)，核心 3、架构 7、动作 26、设备 11、退出 12、夹爪 12、队列桥 7 均通过。旧测试和 wheel 探针使用完整起点替代单个高度，保证实际到达无效 FK 分支。无 Studio 导入、规划和正常摘要对照通过 |
| [运动与抓取](../../runtime_logs/r06_06ef123d96234859808f9f78019c7489/test_grasp_and_safety.txt) | 3 组通过。红方块 X 从 0.280 到 0.399 m，再经 Arch 到 0.221 m。下沉 0.02 mm，最低指尖约 0.2 mm。三物体提升 13.1、13.6、13.4 cm。另有 11 项 V4 模块通过，排除 Qt 全窗口及原厂 SDK 对照 |
| [控制器与动力学](../../runtime_logs/r06_06ef123d96234859808f9f78019c7489/dynamics.txt) | Mock 基线 18/18、边界 12/12、回归 44/44。1501 帧、10 数组和合成档案一致。正常规划摘要 48132a0c047804888b72adf1eeb74e04ccdee17d6c0590bdabb8751d339cf966 |
| [Windows 普通安装](../../runtime_logs/a52_nwj7inan/runtime_logs/p201_evidence_vdscpfhe/evidence.json) | [构建日志](../../runtime_logs/r06a_052/build.txt)。临时副本仅调整构建版本，离线新 venv，pip check 通过。基础 13、D405 11、Synria 10、桌高 8 均通过。额外 12 项由父进程提取合成配置与测试类，经 stdin 执行，未装 Studio、MuJoCo 或设备 SDK。未验升级、正式重发或 Ubuntu |

原件 SHA-256 为 `11e5cbccb8e1e4c106f668e5b8339b466af04d96ef99011ef0d427c679cf7980`。临时包为 `5eeb7dea2b968a47f173f0515a7326962bfc85b9a7d083d2551ff9d01b0aa9a3`，只用于本轮复核。正式 pyproject 仍为 1.0.2，切勿以该版本覆盖旧包。

## 本机复现

PowerShell 7。使用本机保留的日志、探针、冻结模型和离线依赖缓存。隔离矩阵关闭 .pth，阻断设备导入、端口、网络连接和子进程。矩阵成功需退出码 0 且末行 BLOCKED []。旧包对照 PASS 表示成功重现缺陷。新建目录存放临时文件。

~~~powershell
Set-Location C:/Robotic
$py = 'C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:PYTHONUTF8 = '1'
$env:TMP = $env:TEMP = (New-Item -ItemType Directory ("runtime_logs/a52_" + [guid]::NewGuid().ToString('N'))).FullName
Set-Location runtime_logs
foreach ($case in 'packages/robot_core/tests/test_table_recovery.py','runtime_logs/r06a_052/numeric.py','runtime_logs/r06a_052/direct.py') {
    & $py -I -S -B -X utf8 p202_045/matrix.py $case
    if ($LASTEXITCODE) { throw $case }
}
foreach ($env:R06_ARTIFACT in 'old','review') {
    & $py -I -S -B -X utf8 p202_045/matrix.py runtime_logs/r06a_052/compare.py
    if ($LASTEXITCODE) { throw $env:R06_ARTIFACT }
}
Set-Location C:/Robotic
pwsh -NoProfile -File runtime_logs/r06_050/retest.ps1
if ($LASTEXITCODE) { throw 'source' }
& $py -I -B -X utf8 runtime_logs/r06a_052/installed.py runtime_logs/a52_nwj7inan/runtime_logs/p201_evidence_vdscpfhe/evidence.json
if ($LASTEXITCODE) { throw 'installed' }
& $py -I -B -X utf8 runtime_logs/r06a_052/check_build.py
if ($LASTEXITCODE) { throw 'build' }
~~~

最后一条会创建新临时副本和独立环境。可将 installed.py 的参数换成新输出 Evidence 目录中的 evidence.json。compare.py 固定指向本轮两个原件。源码回归脚本自动生成新日志目录。

## 交接边界

HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，工作树已有 237 条状态，未重置或提交。[接手状态](../../runtime_logs/r06a_052/before.txt) · [完成状态](../../runtime_logs/r06a_052/after.txt) · [本轮文件摘要](../../runtime_logs/r06a_052/manifest.json) · [硬件输入摘要](../../runtime_logs/r06a_052/hardware.json)。现役配置与标定 11 文件逐一比对。日志仅本机保留。

本轮验证规划返回和经适配器的拒绝。**直接提交流式路径、MIT 参考帧、POS 降级及其执行期复检仍开放**，下一项优先 R06-B。其他增益、反馈、配置、退出旁路与正式打包问题另立验收。未连接或驱动设备，未运行原生 SDK I/O，未更改现役参数，未验证实机响应或 Ubuntu。
