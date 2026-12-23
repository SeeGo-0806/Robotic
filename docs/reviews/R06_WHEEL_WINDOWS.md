# 051 · robot-core 1.0.2 Windows 离线安装签收

2026-12-21 东京 · Codex 直接开发与自复核。**签收包含 [050 桌高修复](R06_TABLE_GUARD.md) 的 Windows 离线 wheel**。保留 046 原件。未发布到包索引，未覆盖开发环境，未放行真机。Ubuntu 与 Antigravity 独立复核待安排。

## 本次交付

[下载本机 wheel](../../runtime_logs/p201_evidence_s6c0fu3v/robot_core-1.0.2-py3-none-any.whl) · [构建及消费环境证据](../../runtime_logs/p201_evidence_s6c0fu3v/evidence.json) · [逐项测试](../../runtime_logs/r06_051/build.txt)

- 文件 `robot_core-1.0.2-py3-none-any.whl`，136227 字节。SHA-256 为 `11e5cbccb8e1e4c106f668e5b8339b466af04d96ef99011ef0d427c679cf7980`。
- [版本元数据](../../packages/robot_core/pyproject.toml) 由 1.0.1 调到 1.0.2，便于普通安装升级。**兼容性提示**　旧代码直接调用 `SafetyGuard(cfg)` 需要改为 `SafetyGuard(cfg, table_z_m=已校验高度)`。不得在现场补零。工作区文件装配要求显式有效的工作台和安全参数。旧 wheel 和已经运行的进程不会自动更新。
- 046 原件 SHA-256 仍为 `c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909`。原 Ubuntu 预检脚本仍固定 046。未来若要验 051，须单列新包摘要和 Linux 依赖证据，不能直接沿用 046 结论。
- HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，含本机未提交改动。接手时 050 归档的 18 项摘要全部一致。[接手状态](../../runtime_logs/r06_051/before.txt) 233 条 · [构建前摘要](../../runtime_logs/r06_051/before.json) · [收尾状态](../../runtime_logs/r06_051/after.txt) · [本轮摘要](../../runtime_logs/r06_051/final_hashes.json)。本轮未改 robot_core 运行逻辑，只调整版本、验证工具和说明。未提交 Git。

## 验收证据

[verify_wheel.py](../../packages/robot_core/tests/verify_wheel.py) 从主仓复制包到临时目录，加入不应打包的测试档案。构建环境与消费环境分离。Windows x64 build 22000，Python 3.11.18。仅使用本地二进制依赖。构建使用 setuptools 84.2.1、wheel 0.48.0，消费端 NumPy 2.4.6、SciPy 1.17.1、PyYAML 6.0.5。pip check 通过。

| 项目 | 实测结果 |
|---|---|
| [内容和二次构建](../../runtime_logs/r06_051/audit.txt) | 同一构建环境、同一暂存源码、固定时间戳、禁用缓存再次构建，逐字节相同。ZIP 33 项，RECORD 清单、摘要和长度正确。28 个 Python 文件和唯一 Mock YAML 与当前源码及安装目录一致，未打包现场配置。相对 046 仅变化 alicia_scene、alicia_workspace、safety_guard、trajectory_planner 和新增 safety_config |
| 新环境普通安装 | 13/13 基础契约，含 Mock 六七轴、外部档案、显式控制器和可选依赖。`-I -B` 从无关目录执行，包来自 `p201_gud8wplz/consumer/Lib/site-packages`，无开发 .pth、Studio、shared、设备 SDK 或 MuJoCo |
| 同一安装的设备边界 | D405 11/11、Synria 10/10。仅假采集和缺依赖路径。两组各含一个基础组已测的缺 SDK 用例，不累加为独立总数 |
| [安装版 R06](../../packages/robot_core/tests/wheel_table_guard.py) | 8/8。合成文件读回及字节不变、损坏和缺失标定、非法安全配置、显式桌高、局部工位、运行时无效数、无隐式硬件目录及 SDK 零调用、FK 与规划拒绝。含低位首指与另一读数 NaN 组合。使用无动作的假 mj_forward，仅验证判定分支 |
| [另一全新 .venv](../../runtime_logs/r06_051/clean_9a12c6765b9b45e5ae68d96e497c57f5/templates.txt) | 直接安装 1.0.2，pip check 正常，真实 CLI 模板与 Replay 25/25 |
| [独立升级](../../runtime_logs/r06_051/upgrade.txt) | 全新临时 .venv 中先装 046。空安全配置加损坏工作台复现 0.03 m 目标未拦截。安装 1.0.2 后同一输入在 workspace_fence 处被拒绝。另用完整合成配置独立检验工作台错误。两次均确认唯一分发版本与导入目录。[升级后模板回归](../../runtime_logs/r06_051/upgrade_ab891b8c3c464aa9a3e1343158fba9b3/templates.txt) 25/25 |
| [050 源码复测](../../runtime_logs/r06_051/source.txt) | 单独用隔离 msdk 运行，R06 11/11，核心与接口 78 项，控制器 18/12/44，规划及 Studio 离线选项通过，[1,501 帧数值对照](../../runtime_logs/r06_629d7f8a341448ab945ce68bbf3e786b/dynamics.txt)一致。此组包含真实 MuJoCo CPU 仿真，不计入纯 wheel 环境成绩 |

## 本机复现

从主仓启动 PowerShell 7。默认完整构建会同时运行三组额外检查，原 046 消费脚本保持不变。新建证据目录，完整输出可从终端的 Evidence 路径定位。归档在 runtime_logs 下，仅本机留存。

```powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$env:TEMP=$env:TMP=(Resolve-Path runtime_logs/r06_051).Path
$env:PYTHONPATH=$null
$env:PIP_CONFIG_FILE='nul'
$env:SOURCE_DATE_EPOCH='1797811200'
& $py -I -B -X utf8 -m packages.robot_core.tests.verify_wheel --wheelhouse runtime_logs/p201/deps --keep-work
if($LASTEXITCODE){throw 'build or consumer tests'}
foreach($f in 'r06_051/audit','r06_051/clean','r06_051/upgrade','r06_050/retest'){
    pwsh -NoProfile -File "runtime_logs/$f.ps1"
    if($LASTEXITCODE){throw $f}
}
```

后四个脚本复核本次归档或源码，分别为[清单与复建](../../runtime_logs/r06_051/audit.ps1)、[干净安装](../../runtime_logs/r06_051/clean.ps1)、[升级](../../runtime_logs/r06_051/upgrade.ps1)、[源码回归](../../runtime_logs/r06_050/retest.ps1)。依赖本机保留的 046、051、构建目录、050 夹具和依赖缓存。换机器时先核对 wheel 摘要及 Python 版本，另备目标系统依赖。

## 给 Antigravity 的独立复核入口

请从 050 和 051 对照，先核对摘要与实际导入路径，再自建完整合成配置分别破坏工作台和安全文件。检查原默认零值能否复现、无效数据能否经工作区或上移例外绕过、错误是否先于 SDK 调用。核对省略桌高的外部调用迁移。只读审查，报告具体文件、行号、反例和预期。暂不连接设备或改变现场配置。

本轮 [硬件文件摘要](../../runtime_logs/r06_051/hardware.json) 共 11 份一致。未验证物理标定真实性、SDK I/O、现场制动和传感器同步。通用 wheel 文件名不构成跨系统验收。
