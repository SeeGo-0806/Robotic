# 069 夹稳与只读准入整改 · Windows 独立复核

**当前不放行联机、试抓、抬升、自动采集。** 保留 064 基线及既有标定。未调用设备、枚举真实端口、启动 Studio 或运行实际 SDK。此处的零动作指 Mock 命令阶段观察到的调用次数，不能证明机械停稳。

## 第一项检查

仅在 PowerShell 运行这个离线检查。返回 1、L1 BLOCKED 表示流程止于此处。它检查本地代码风险，不连接设备，也不能阻止其他进程独立访问设备。

~~~powershell
Set-Location C:/Robotic
& C:/AGY/Miniconda3/envs/msdk/python.exe -I -S -B -X utf8 shared/check_readonly_admission.py
$LASTEXITCODE
~~~

不要用 07 启动器做只读核验。其旧菜单选项 3 仍称只读，实际脚本已拒绝。默认和显式实时模式仍有设备连接能力。相机体检脚本仍可访问相机和枚举本机端口。Studio、手动夹爪、旧悬停脚本显式执行入口、标定及采集脚本均未获准，不受本次检查工具统一拦截。

## 夹稳证据与边界

Antigravity 修改 V6 任务判据和控制台。当前缺少独立传感通道、与本次任务绑定的记录、能证明持物持续且新鲜的观测。pick、grasp、抓、抓取 在非预演分支先报 grip_unverified，拒绝记录不采集新反馈。若已执行夹持，connected 加 HOLDING 也无法授权抬升。测试里的模拟许可仅用于下游故障注入。生产代码无正向准入路径。

- 独立回放沿用 [067 的 27 条曲线](R06_067_CODEX.md)，仅提取曾进入的 HOLDING 状态，给判定器构造在线且时间戳为当前的反馈。旧版对未稳放行 8/9、过紧 7/7、夹稳 11/11。新版三组均为零。不能据此宣称分类准确或已经识别出夹稳。
- 每个别名旧版 Mock 各触发关节 7、抓取 1、释放 1、停泊 1、定位 1。新版五类调用均为 0，退出 park_first=False。命令拒绝不等于已阻止控制台在接收命令前的实时连接。
- 另行验收正向判据前，先定义独立传感来源、当前任务起止、样本时钟与有效期、滑移及过载否决条件。在有独立结果标签的留出数据上评价误放与误拒，验证证据缺失、跨任务、失效或中途丢失时禁止抬升。历史标签不得当作在线输入。

## 只读边界

check_readonly_admission.py 先验 L0 代码摘要，静态分析 SDK 和控制器。L0 对 064 的 137 项清单有 8 项差异，见 drift.txt。SDK 连接时的轮询、主动版本请求、可选模式切换、主机解码时间戳、默认停泊路径都不能支持被动无写声明。现场签批及设备固件绑定未在本轮核验。工具固定拒绝，不接受命令行放行参数。正向准入需另验被动接收通道、硬件固件绑定、无写收发证据和异常退出，取得现场授权。

V6 非 Mock 预演、旧 hover_above_target 默认入口在解析参数后即拒绝。端口清单、相机能力与机器人准入分开记录。模拟端口有候选、为空、缺少模块均显示机器人 BLOCKED。模拟 L0 成功、SDK 缺失、模式消失也均阻断。

## 复现与归档

日志位于 runtime_logs/r06_069/。old.log、replay_before.log 是修前反例。v6_one.log 记录首轮下游模拟准入后的失败阶段误报，要求保留原断言并修正生产步骤记录。验证脚本在主仓 PowerShell 下逐条运行，完整回归请用独立 PowerShell 进程。每个子进程必须检查退出码，V4 排除实际 SDK 与 Qt 实窗测试。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
& $py -I -S -B -X utf8 runtime_logs/r06_069/admit.py
& $py -I -S -B -X utf8 runtime_logs/r06_069/health_test.py
& ./runtime_logs/r06_069/test.ps1 runtime_logs/r06_069/early.py repeat_early
& ./runtime_logs/r06_069/test.ps1 runtime_logs/r06_069/nr.py repeat_nr
& ./runtime_logs/r06_069/test.ps1 runtime_logs/r06_069/replay.py repeat_replay
& ./runtime_logs/r06_069/verify.ps1
~~~
