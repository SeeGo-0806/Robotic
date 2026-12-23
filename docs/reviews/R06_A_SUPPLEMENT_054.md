# 054 · R06-A 补充整改与离线复测

2026-12-22 · Codex 开发及 Windows 离线自测通过。等待 [Antigravity 独立复核](R06_A_REVIEW_BRIEF_054.md)。未正式签收，未启动 R06-B、Ubuntu 或 P3。

对应 [053 逐项核实](R06_A_CODEX_AUDIT_053.md) 和 [052 交叉审查](R06_A_ANTIGRAVITY_REVIEW.md)。HEAD 为 ba76d199bdb30798d84eef0a91ed869ebe8d0c7d，接手 244 条 Git 状态。保留已有改动、原件和历史日志。未提交、推送或替换开发环境。

## 最重要的前后对照

冻结 p2044_before 模型、qpos 和 guard，合成桌高 0 m，取 [原两组输入](../../runtime_logs/antigravity_r06a_review_052/mujoco_compare_source.json) 的 qa、qb，在独立进程用 CPU MuJoCo 复算。两组各验证普通与同步请求，以及实测姿态和当前指令不同的情形。

| 反例 | 053 | 本轮复测 |
|---|---|---|
| 01 腕部降低 | 原规划器拒绝，直控只查两端 | 第 2/6 段 link5 为 42.37 mm，拒绝，返回空路径 |
| 02 两端安全、途中越界 | 直控接受，1486 个指令样本中 1102 个腕点低于 45 mm，最低 −61.31 mm | 规划第 7/80 段右指为 −4.86 mm，普通及同步入口均拒绝，原目标、力控、夹爪、控制权和轨迹保持 |
| 02 单独检验直控插值 | 原更新分支连续写入 | 测试绕过入口，直接调用更新分支，默认速度 30，右指预计仅 1.58 mm，在第 119 个候选写入前保持上一指令。前 118 个样本逐点复算合规 |
| 052 原 14 点 | 旧正式 1.0.2 放行 10 个违规点 | [本轮源码](../../runtime_logs/r06a_054/numeric.py.txt) 两种开关均第 4 段拒绝，空路径 |

[源码实测](../../runtime_logs/r06a_054/final_source.txt) · [安装包核心实测](../../runtime_logs/r06a_054/final_wheel.txt) · [复算脚本](../../runtime_logs/r06a_054/studio.py)。两次均用工作树 Studio 函数和 msdk 数值库。第二次从临时安装位置导入 robot_core，并验证全部包内 Python 文件与安装及工作树逐字节一致。不是独立安装整个 Studio 的测试。

## 逐项处理

- NE-10 / 09 · [sim_workers.py](../../apps/studio/sim/sim_workers.py) 的直接关节目标和同步请求共用核心规划器。实测与指令起点不同就分别检查。直接插值写入前额外检查候选关节的 FK。组合 set_state 先验证夹爪与关节，关节拒绝不停止力控、不改目标、不抢控制权。仿真状态回传已接受的目标。
- NE-11 · [main_window.py](../../apps/studio/ui_qt/main_window.py) 将所有关节请求统一升级为同步 MoveJ 路径预检，包括 sync_plan=False。真机界面的 MoveJ 仍使用原固件单点通道，sync_plan=True 不表示逐帧发送规划序列。关节与笛卡尔请求用已连接的主机遥测，规划前后验证同一时间戳，年龄需在 0 至 100 ms 之间，沿用现有确认逻辑的时间尺度。反馈失读、未来时间、过期或断开拒绝。处理入队返回值，成功后才更新缓存。仿真运动指令满队列直接拒绝，UI 的发送成功仅指入队，目标缓存由工作进程状态更新。
- NE-04A / 04B、07、08 · [trajectory_planner.py](../../packages/robot_core/robot_core/trajectory_planner.py) 在插补前检查起始六轴软限，失败序号 0。未知模式拒绝。关节步长、笛卡尔步长、拱高和跳变阈值须为有限正数。保留已有目标角软限裁剪。调用者原先传 0 拱高或无效模式的请求现在会失败。
- NE-02 / 01 · [safety_guard.py](../../packages/robot_core/robot_core/safety_guard.py) 在 FK 和规划入口校验精确维度及有限数值，不截断七轴、不把字符串或布尔当做角度。错误 FK 返回结构化无效输入。新报告单独复制告警列表和关节列表。
- NE-05、03、06、NOTE-1 · 保留每步严格超过 0.3 mm 的恢复门槛、桌面硬拦截及保守浮点边界。负桌高换算在精确下限附近仍可能偏严，未增加容差或调整现役参数。

## Windows 离线复测

| 项目 | 结果 |
|---|---|
| [核心专项](../../runtime_logs/r06a_054/test_table_recovery.py.txt) 与 [Studio 调度](../../runtime_logs/r06a_054/test_studio_motion_gate.py.txt) | 15/15、3/3。原越限起点断言从第 1 点提前至第 0 点，新增 46° 起点、非法维度、非有限参数、报告隔离、队列拒绝和成功路径 |
| [完整回归汇总](../../runtime_logs/r06a_054/final_regress.txt) | 原桌高 11/11，核心、架构、动作、设备、退出、夹爪、队列桥共 78 项，无 Studio 导入、正常规划摘要通过 |
| [抓取仿真](../../runtime_logs/r06_4c770dc64b85439a8b46802f1ced04e0/test_grasp_and_safety.txt) 与 V4 | 3 组和 11 个离线模块通过，未运行 Qt 全窗口或厂商 SDK 对照 |
| 控制器与 [动力学](../../runtime_logs/r06_4c770dc64b85439a8b46802f1ced04e0/dynamics.txt) | Mock 18/18、12/12、44/44。1501 帧、10 数组与合成档案匹配 |
| [新 Windows venv](../../runtime_logs/a54_mlhmhi4d/runtime_logs/p201_evidence_jq21exvb/evidence.json) | [构建与普通安装](../../runtime_logs/r06a_054/build.txt) 基础 13、D405 11、Synria 10、桌高 8 项通过，另 [15/15 合成专项](../../runtime_logs/r06a_054/installed.txt)。独立安装不依赖 Studio，未安装真实设备 SDK |
| 完整性 | [接手状态](../../runtime_logs/r06a_054/before.txt) · [完成状态](../../runtime_logs/r06a_054/after.txt) · [改动文件摘要](../../runtime_logs/r06a_054/manifest.json) · [11 份现役输入](../../runtime_logs/r06a_054/hardware.json) SHA-256 不变 |

仅临时构建副本使用 1.0.2+review.54，SHA-256 为 `80a26c232f7e49dc07686f165768bae6111846cd89187a6130b42693cfacbecd`。未覆盖正式版本、未验证升级，1.0.2 仍只作历史离线对照。

## 复现

PowerShell 7，依赖本机保留的日志与离线缓存。053 的 audit.py 断言缺陷存在，仅供阅读。以下命令创建独立日志，不覆盖原始证据。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:TEMP=$env:TMP=(New-Item -ItemType Directory ('runtime_logs/r054_'+[guid]::NewGuid().ToString('N'))).FullName
$env:R054_WHEEL=$null
Set-Location runtime_logs
function Invoke-OfflineCase054($case,$name) {
    $log=Join-Path $env:TEMP "$name.txt"
    & $py -I -S -B -X utf8 p202_045/matrix.py $case 2>&1 | Set-Content $log
    if ($LASTEXITCODE -or (Get-Content $log) -notcontains 'BLOCKED []') {throw $case}
    Get-Content $log -Tail 5
}
Invoke-OfflineCase054 packages/robot_core/tests/test_table_recovery.py core
Invoke-OfflineCase054 apps/studio/tests/test_studio_motion_gate.py dispatch
Invoke-OfflineCase054 runtime_logs/r06a_052/numeric.py numeric
Invoke-OfflineCase054 runtime_logs/r06a_054/studio.py source
$env:R054_WHEEL='a54_mlhmhi4d/runtime_logs/p201_evidence_jq21exvb/evidence.json'
Invoke-OfflineCase054 runtime_logs/r06a_054/studio.py wheel
& $py -I -B -X utf8 r06a_052/installed.py $env:R054_WHEEL
if ($LASTEXITCODE) {throw 'installed'}
$env:R054_WHEEL=$null
Set-Location C:/Robotic
pwsh -NoProfile -File runtime_logs/r06_050/retest.ps1
if ($LASTEXITCODE) {throw 'regression'}
& $py -I -B -X utf8 runtime_logs/r06a_054/build.py
if ($LASTEXITCODE) {throw 'build'}
~~~

最后一步创建新副本，复验新包时使用新 Evidence 路径。所有 BLOCKED [] 表示隔离器无触发记录。Studio 测试抽取实际函数与分支，配合 Mock 和冻结模型，不模拟完整事件循环。主机时间不能证明设备采样新鲜度，预检不能消除排队期间起点漂移。检查的是模型离散参考点，未证明连续实体包络、实际夹爪随动、实时性能或实机安全。R06-B 的执行期流式与 POS 检查仍开放，未接设备或运行原生 SDK I/O。
