# P2-03 · 标准实验模板与一键入口 · 交接 048

2026-12-20，Codex。**签收 Windows 离线 Mock 范围**。按路线图选择 CLI 入口与 Mock 后端。Ubuntu 按负责人指示保留待验，P3 未启动。

## 如何使用

[使用说明](../../apps/experiments/README.md) · [生成器](../../apps/experiments/create.py) · [运行器模板](../../apps/experiments/templates/run.py) · [测试](../../apps/experiments/tests/test_experiments.py)

```powershell
Set-Location C:\Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
& $py -I -B -X utf8 apps/experiments/create.py projects/my_joint
& $py -I -B -X utf8 projects/my_joint/run.py --profile mock7
& $py -I -B -X utf8 projects/my_joint/test_task.py
```

第一条 Python 命令已完成生成、校验、执行与报告。后两条分别用于换臂和测试。专用任务用 `--template pinch` 和新目录。已有非空项目、同名文件、并发重复生成均拒绝覆盖。首次任务失败保留项目供排查。

## 设计与判定

1. 应用层保存生成器与模板。每个新项目有自己的实验配置、两份逻辑档案、任务、运行器、环境守卫、离线测试、说明和忽略规则。产物可以连同配置整体复制，独立安装 robot-core 后运行。没有修改底层、Studio 或既有项目的入口。
2. 档案通过受限映射装配 MockArmAdapter 和七轴子类 SevenAxisMock。后者更换自由度与初始关节姿态，复用核心模拟逻辑。使用 RobotPlatform、TaskDeviceRequirements 及结构化动作结果。夹具只验证约定的模拟标识。设备档案不能导入 Python 模块或传入串口。任务是用户可修改的可信 Python 源码，无代码沙箱。
3. joint 根据反馈轴数构造关节目标，pinch 要求六轴指定模型与并联夹具。先核对档案，再核对连接与实际状态维度。专用任务在关节动作成功与反馈匹配后才执行夹爪动作。失败不降级，不支持 real 或 replay。CLI 不含 Studio 按钮。
4. 每次独立 ID，项目内 `runtime_logs/runs/<run_id>/` 写入 inputs.json、task.py.txt、events.jsonl、metrics.json、report.md，最后发布 manifest.json。无有效清单的运行不能计入成功。动作记录包含来源、目标、完成层级、错误及动作 ID。中断返回 130。普通任务失败返回 1。生成冲突及比较输入错误返回 2。
5. `--compare` 只读两份成功归档，核验任务快照、输入、事件和指标摘要。逐项比较任务、运行器、输入、档案、动作语义及结果，排除耗时、平台和随机 ID。摘要用于检测内容变化，不构成可信签名。使用字节相同的项目副本和相同参数进行跨机复算。

## 验收记录

主仓 HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，开工时 209 条工作树状态与 047 一致。本机证据根目录 E 为 `C:\Robotic\runtime_logs\p203_047`。保留 before.txt、after.txt、final_hashes.json 及各批原始结果。以下以 final 日志为准。

| 验收项 | 结果 | 证据 |
|---|---|---|
| 全新 Windows .venv | Python 3.11.18，普通安装 046 原始 wheel，pip check 通过。没有源码 .pth、Studio、shared、PySide6、MuJoCo、机械臂、相机或触觉 SDK | E 下 install.txt、pip_check.txt、origin.json、environment.json |
| 新环境及主仓 | 同一组 15 项各通过 15 项，含任务生成、重复保护、故障注入和比较。两个环境的用例不相加 | E 下 final_clean.txt 和 final_workspace.txt。详细命令与各次项目在 runtime_logs/p203_gv2m5xwc、runtime_logs/p203_li5geeuw |
| 回归 | 核心 Mock 3、架构 7、动作结果 26、设备要求 11、关闭策略 12，共 59/59。隔离器无违规记录 | E 下 test_*.txt |
| 迁移 | 两个模板从 ZIP 解压后在干净环境复跑，另用 msdk 复跑，四次与原始成功归档的差异均为空 | E 下 match_joint.txt、match_pinch.txt、pair_joint.txt、pair_pinch.txt |
| 换臂 | 同一 joint 任务的源码摘要未变，六轴和七轴均返回每轴 5 度。pinch 六轴完成两步，夹爪反馈 500。七轴专用任务在连接之前拒绝，0 次动作 | E 下 demo_joint.txt、demo_pinch.txt、seven.txt、rejected.txt |
| 异常 | 缺臂、缺夹具、错误夹具、非 Mock、错误档案、非法配置、虚报轴数、连接失败、关节拒绝、模拟中断、关闭不完整、写盘失败和损坏归档均有反例 | 两套 15 项套件和各自的 commands.jsonl |

示例包 `E/P2_03_examples.zip`，SHA-256 `2283384fe76dcd71a5f56f3da3a28b9de8f8e78a904ff36716cd59eeb3ec93b0`。共 18 个项目文件，包含 joint_demo 和 pinch_demo，不含环境或日志。原始参考分别为 `E/joint_demo/runtime_logs/runs/777e155c64ef4d00aefcc6cb5c597729` 和 `E/pinch_demo/runtime_logs/runs/75f2f0cbdb2c4553b4b40d5f2f62dc42`。

## 复现

完整本地命令保存在 `E/commands.ps1.txt`，包括本地依赖安装、两套测试、打包、解压、对照、反例和回归。执行时使用新的证据目录。以下简版在 PowerShell 的主仓根目录运行。使用本机已有依赖，不修改 msdk。

```powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$d='runtime_logs/p203_check_'+[guid]::NewGuid().ToString('N')
$w=(Get-ChildItem runtime_logs/p201_evidence_xzz1bo3u/*.whl).FullName
if ((Get-FileHash $w).Hash -ne 'c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909') {throw 'wheel'}
& $py -I -B -m venv "$d/.venv"
if ($LASTEXITCODE) {throw 'venv'}
$v=(Resolve-Path "$d/.venv/Scripts/python.exe").Path
& $v -I -B -m pip --isolated --disable-pip-version-check --no-cache-dir install --no-index --only-binary=:all: --find-links runtime_logs/p201/deps $w
if ($LASTEXITCODE) {throw 'install'}
foreach ($exe in $v,$py) {
    & $exe -I -B -X utf8 -m unittest discover -s apps/experiments/tests -p test_experiments.py -v
    if ($LASTEXITCODE) {throw $exe}
}
& $v -I -B -X utf8 apps/experiments/create.py "$d/demo" --template joint
if ($LASTEXITCODE) {throw 'generate'}
& $v -I -B -X utf8 "$d/demo/run.py" --profile mock7
if ($LASTEXITCODE) {throw 'swap'}
$env:TEMP=$env:TMP=(Resolve-Path $d).Path
Set-Location runtime_logs
foreach ($case in 'test_robot_core','test_architecture_boundaries','test_action_result','test_device_requirements','test_shutdown_policy') {
    & $py -I -S -B -X utf8 p202_045/matrix.py "packages/robot_core/tests/$case.py"
    if ($LASTEXITCODE) {throw $case}
}
```

后续具备条件时，先完成 [047 原生 Ubuntu 核验](P2_01_UBUNTU_PREFLIGHT.md)。在安装了同一 wheel 的 Ubuntu 环境中解压已有示例，使用 `python -I -B -X utf8 joint_demo/run.py` 和 `python -I -B -X utf8 pinch_demo/run.py`。分别把 Windows 原始成功目录与新运行目录交给 `run.py --compare DIR_A DIR_B`。另核实两边宿主与安装来源，单凭比较相等不能证明跨系统已验。

本轮仅验收模拟接口、动作语义和模板可移植性。未证明真实动力学、夹持、传感器同步、第二台机械臂或定位精度。未进入 P3，未调整现役参数。
