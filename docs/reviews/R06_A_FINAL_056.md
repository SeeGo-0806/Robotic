# 056 · R06-A 最终补修与离线复测

2026-12-22 · Codex 已完成 Windows 离线开发与自测，待 [Antigravity 独立复核](R06_A_REVIEW_BRIEF_056.md)。未正式签收，未发布，未开始 R06-B、Ubuntu 或 P3。

## 055 问题的处理

**01B 的恢复条件是重新获得合法的起点反馈并发起新请求。** J2、J3 的硬限和软限上界均为 0°。没有采用微正角容差，没有将实测正角裁成 0° 再继续规划，没有自动重试、移动或重放。反馈持续越硬限时会持续拒绝，需排查反馈与回零状态。此卡不提供越硬限自动脱困功能。

- [SafetyGuard](../../packages/robot_core/robot_core/safety_guard.py) 先判原始起点硬限再判软限，报告轴号和角度。合法零位直接通过，软限内侧反馈允许新请求。旧限幅接口保留用于诊断的裁剪值，硬越界明确 blocked，使用方必须以 blocked 为准。FK 与指令清洗拒绝异常关节向量，错误 FK 输入在导入可选 MuJoCo 前返回结构化错误。未改变硬限内原有软限目标裁剪。
- [规划器](../../packages/robot_core/robot_core/trajectory_planner.py) 在第 0 点对所有模式共用起点规则，目标硬越界不再继续关节插补。[仿真](../../apps/studio/sim/sim_workers.py) 的笛卡尔入口检查实测起点，再对指令起点执行规划预检。03 拖动被拒保留面板控制权，成功后才交接。
- 05A [界面](../../apps/studio/ui_qt/main_window.py) 和核心共用三维有限数值校验，排除字典、额外分量、布尔和非有限值。界面传递独立副本。TABLE_Z_FLOOR 强制拒绝，普通围栏关闭也不能覆盖该拒绝。05B 规划过期显示提示。05C 步进仅在分发成功后提示，仍然只代表入队。
- OBS-54-01/02 在无 MuJoCo 的独立环境复测。NEW-54-02 工作区变更后的在途轨迹仍开放，归 R06-B 首项。此卡未触碰工作区切换策略、真实控制器流式或 POS 执行。

## 回零对照

冻结 p2044_before 的 model.mjb、qpos.npy 和 guard.json，内存桌高 0 m，六轴初始 −0.05 rad，控制目标为零。仅在 CPU 模型对照两种步进。分别在 250、500、1000、2000 步读取反馈并请求 ready。没有改写现役配置。

| 测试 | 观测与断言 |
|---|---|
| 精确零、边界单位转换 | 零位到 ready 通过，六轴上下界单位往返 12/12 |
| J2/J3 +0.0005°、+0.04° | 第 0 点拒绝，报告硬限、轴号和角度。合成 45° 软限的 46°→44° 仍拒绝 |
| 普通 mj_step | 250 步 J2 +0.03037°、J3 +0.03849°，四次均拒绝，2000 步仍超限 |
| Studio 默认补偿 | 250 步 J2 −0.01226°、J3 −0.01591°，四次均通过 |
| 同一规划器重新请求 | 先拒绝超限，再使用合法反馈发起新请求成功。两组仿真为独立初态实验，不证明实机可自行回到限内 |

[源码对照](../../runtime_logs/r06a_056/source.txt) · [临时安装对照](../../runtime_logs/r06a_056/wheel.txt) · [数值与界面探针](../../runtime_logs/r06a_056/audit.py)。两次均使用 msdk CPU 依赖和抽取的 Studio 代码，后者只替换核心导入路径。两个执行环境均验证 05A 三例未入队、合法请求入队、05B 提示、05C 队列拒绝不误报及 03 接受与拒绝分支。未启动完整 GUI。

## 回归结果与摘要变化

[050 原脚本](../../runtime_logs/r06_050/retest.ps1) 首次运行在 [旧摘要处停止](../../runtime_logs/r06a_056/regression.txt)。保留原脚本与日志。[056 复测](../../runtime_logs/r06a_056/retest.ps1) 用 [逐项对照](../../runtime_logs/r06a_056/compat.py) 替换单一旧摘要门槛。先在 054 安装核心断言冻结摘要 48132a0c…，再比对当前源码。仅允许 j1_4、j2_4 两个样例改变，且要求硬限拦截、裁剪值一致。两例分别是 J2、J3 输入 +1°，旧返回 SOFT_JOINT_LIMIT 且未阻断，新返回 HARD_JOINT_LIMIT 并阻断。其余 32 份报告、5 份规划、46 档速度一致。[差异证据](../../runtime_logs/r06a_056/new.txt)。原脚本若原样执行仍会因旧预期失败。

| 范围 | 离线结果 |
|---|---|
| [源码回归](../../runtime_logs/r06a_056/final.txt) | 原桌高 11/11；核心、架构、动作、设备、退出、夹爪和队列桥共 78 项；无 Studio 导入与规划对照通过 |
| [核心专项](../../packages/robot_core/tests/test_table_recovery.py) 与 [Studio 调度](../../apps/studio/tests/test_studio_motion_gate.py) | 18/18、6/6。原 14 点第 4 段拒绝，原危险直控第 119 个候选拦截 |
| [抓取仿真](../../runtime_logs/r06_1806c78f72bc4fb2a26cf01895bea6d6/test_grasp_and_safety.txt)、V4 和控制器 | 抓取 3 组、V4 离线 11 项、Mock 18/18、12/12、44/44；[动力学及 FK](../../runtime_logs/r06_1806c78f72bc4fb2a26cf01895bea6d6/dynamics.txt) 1501 帧、10 数组及合成档案一致 |
| [新 Windows venv](../../runtime_logs/a56_qdgeywdo/runtime_logs/p201_evidence_m934kild/evidence.json) | [安装](../../runtime_logs/r06a_056/build.txt) 13/13、D405 11/11、Synria 10/10、桌高 8/8，另 [18/18](../../runtime_logs/r06a_056/installed.txt)、[无 MuJoCo 边界](../../runtime_logs/r06a_056/clean.txt) 通过 |
| [安装核心与 Studio](../../runtime_logs/r06a_056/installed_studio.txt) | 旧两组危险路径第 2/6 与 7/80 段拒绝，滞后姿态、正常路径、组合提交与拒绝通过。28 个核心 Python 文件和源码、wheel、安装位置逐字节一致 |

临时包 1.0.2+review.56，SHA-256 为 `9e33147637ca53b05487e70bef602c376c169813196d323d9546aa45b6ecc89a`。只修改构建副本版本。未覆盖旧包、升级安装或替换开发环境。

## 本机复现

PowerShell 7，使用本机已保留的 054 和 056 安装、依赖缓存及冻结模型。日志仅在主仓本地。需退出码 0，隔离矩阵应出现 BLOCKED []。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:TEMP=$env:TMP=(New-Item -ItemType Directory ('runtime_logs/r056_'+[guid]::NewGuid().ToString('N'))).FullName
$env:CHECK_WHEEL=$env:R054_WHEEL=$env:OLD054=$null
pwsh -NoProfile -File runtime_logs/r06a_056/retest.ps1
if ($LASTEXITCODE) {throw 'regression'}
Set-Location runtime_logs
$env:EV056='a56_qdgeywdo/runtime_logs/p201_evidence_m934kild/evidence.json'
foreach ($side in 'source','wheel') {
    if ($side -eq 'wheel') {$env:CHECK_WHEEL='1'}
    & $py -I -S -B -X utf8 p202_045/matrix.py runtime_logs/r06a_056/audit.py
    if ($LASTEXITCODE) {throw $side}
}
$env:R054_WHEEL=$env:EV056
& $py -I -S -B -X utf8 p202_045/matrix.py runtime_logs/r06a_054/studio.py
if ($LASTEXITCODE) {throw 'studio'}
$env:CHECK_WHEEL=$env:R054_WHEEL=$null
& $py -I -B -X utf8 r06a_052/installed.py $env:EV056
if ($LASTEXITCODE) {throw 'installed'}
& a56_qdgeywdo/runtime_logs/p201_k8o5rgtd/consumer/Scripts/python.exe -I -B -X utf8 r06a_056/clean.py
if ($LASTEXITCODE) {throw 'clean'}
& $py -I -B -X utf8 r06a_056/build.py
if ($LASTEXITCODE) {throw 'rebuild'}
~~~

末行构建新副本，复验新包需采用新 Evidence 路径和对应 consumer。HEAD ba76d199bdb30798d84eef0a91ed869ebe8d0c7d，保留已有工作树。[接手状态](../../runtime_logs/r06a_056/before.txt) · [完成状态](../../runtime_logs/r06a_056/after.txt) · [文件清单](../../runtime_logs/r06a_056/manifest.json) · [11 份现役输入摘要](../../runtime_logs/r06a_056/hardware.json) 不变。未驱动设备，未验证真实回零静差、实时性、完整 UI 或物理安全。
