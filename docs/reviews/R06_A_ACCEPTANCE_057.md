# 057 · R06-A 正式离线签收

2026-12-23 · Codex 独立复核结论 **A，正式签收 R06-A 的 Windows 离线规划与入口防护范围**。依据 [第三轮报告](R06_A_ANTIGRAVITY_REVIEW_056.md)、[056 交付](R06_A_FINAL_056.md)及本轮独立断言。此结论不覆盖在途执行、真机、Ubuntu 或正式发布。

## 逐项结论

| 发现 | 独立核实 |
|---|---|
| NEW-56-01 | 合法起点到 J2 +0.5°、J1 +160° 均拒绝。J2 +0.04° 起点下组合请求拒绝，关节目标、夹爪和力控不变。仅夹爪请求未改变关节目标。这是模拟入口行为，不代表真机夹爪许可 |
| NEW-56-02 | MoveJ、MoveL、Arch 分别测实测越界、指令越界、均合法。9/9 结果符合预期。拒绝无载入、无停止力控、无夹爪改写，正常组通过 |
| NEW-56-03 | 10 的 400 次方作为坐标时，核心结构化拒绝，两个界面分支均拒绝且不进入下游 |
| OBS-56-01 | 用冻结模型实际调用 Studio MIT 刚度配置 150/2，开启重力补偿。从 −0.05 rad 静置至 250、500、1000 步能规划，2000 步 J2 约 +3.77×10⁻¹⁶° 被拒绝。与未重设增益的 056 对照不同。保留严格硬限；未证实真实编码器误差，也不能单凭量级判定误差来源 |
| OBS-56-02 | 教程步进被拒时仍提示一次，已改为仅分发成功才显示。修复后拒绝 0 次，接受 1 次 |
| 01B、03、05A/B/C、OBS-54-01/02 | 原有回零、重新请求、控制权、坐标与队列、提示、可选依赖与异常维度证据保留。重跑核心和界面、056 探针及独立安装专项通过 |
| NEW-54-02 | 复现旧工作区轨迹未失效，按既定分工进入 [R06-B1](R06_B_WORKSPACE_057.md)，不计作 A 已修复能力 |

[源码交叉探针](../../runtime_logs/r06_057/cross.py) · [原源码](../../runtime_logs/r06_057/cross.txt) · [安装核心](../../runtime_logs/r06_057/cross_wheel.txt) · [教程修复后](../../runtime_logs/r06_057/cross_fixed.txt) · [056 复跑](../../runtime_logs/r06_057/audit.txt) · [独立安装 18/18](../../runtime_logs/r06_057/installed.txt)。探针抽取实际函数，在独立进程使用 Mock 和 CPU MuJoCo，未执行 Antigravity 脚本。两次 CPU 对照都使用 msdk 数值库及工作树 Studio。原始 OBS-56-02 结果属于修复前。

## 签收基线及重复验证

HEAD ba76d199bdb30798d84eef0a91ed869ebe8d0c7d，[接手工作树](../../runtime_logs/r06_057/start.txt) 252 条状态。接手时相对 056 仅新增第三轮报告，056 清单一致。1.0.2+review.56 的 SHA-256 为 9e33147637ca53b05487e70bef602c376c169813196d323d9546aa45b6ecc89a，核心 28 个 Python 文件逐字节匹配源码、安装及原 wheel。未覆盖正式包。复核 054 与 056 的 [摘要差异](../../runtime_logs/r06_057/compat.txt) 仅两处硬限拒绝，原规划与速度一致。

[完整回归输出](../../runtime_logs/r06_057/regress.txt) 包含原桌高 11、相关底层 78、核心专项 18、Studio 调度 8、原危险路径、抓取仿真、V4、控制器 18/12/44、动力学及 11 份现役文件核对。首次尝试直接复用 055 的旧探针因其绑定 054 包而中止，见 [旧版保护](../../runtime_logs/r06_057/check.txt)。后续明确绑定 056 包并核对全部文件，未修改旧证据。

本机 PowerShell 7 复验命令如下。完整回归依赖保留的 054、056 安装及冻结模型。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:TEMP=$env:TMP=(New-Item -ItemType Directory ('runtime_logs/check057_'+[guid]::NewGuid().ToString('N'))).FullName
$env:EV056=(Get-Content runtime_logs/r06a_056/build.txt | Where-Object {$_ -like 'Evidence:*'}).Substring(10)+'/evidence.json'
$env:FIXED='1'
$env:CHECK_WHEEL=$env:R054_WHEEL=$null
pwsh -NoProfile -File runtime_logs/r06a_056/retest.ps1
if ($LASTEXITCODE) {throw 'regression'}
Set-Location runtime_logs
& $py -I -B -X utf8 r06a_052/installed.py $env:EV056
if ($LASTEXITCODE) {throw 'consumer'}
foreach ($side in 'source','wheel') {
    if ($side -eq 'wheel') {$env:CHECK_WHEEL='1'}
    & $py -I -S -B -X utf8 p202_045/matrix.py runtime_logs/r06_057/cross.py
    if ($LASTEXITCODE) {throw $side}
}
$env:CHECK_WHEEL=$null
~~~

签收针对离线软件行为，不包含授权启动实验。完整 Qt 事件循环、信号调度时序、硬件跟踪误差和设备时间同步未验证。
