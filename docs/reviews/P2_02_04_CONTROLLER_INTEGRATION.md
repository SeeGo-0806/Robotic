# P2-02 第 4 项与离线总验收 · 046

2026-12-20，Codex。**签收 Windows 离线范围**。核心包的 Studio 静态导入例外已清空，控制器可由外部调用者装配。保留主仓默认行为、Studio 原入口与已有未提交工作。当前不启动 P3。

## 交付与边界

- [场景](../../packages/robot_core/robot_core/alicia_scene.py) 接受 XML 路径和场景参数。[主仓装配](../../packages/robot_core/robot_core/alicia_workspace.py) 只读现有路径，沿用原安全配置解析规则。wheel 不附带现役配置，需提供 SafetyGuard 和 scene_factory，可选 dynamics_manager。Studio 保留配置保存、默认模型和历史端口。控制器接口见[包说明](../../packages/robot_core/README.md)。
- [控制器](../../packages/robot_core/robot_core/alicia_controller.py) 使用工厂延迟初始化，校验模型和数据、六个自由度列及所需命名对象后再发布，设备创建在场景初始化之后。单个适配器锁内构造，平台夹爪复用机械臂实例。未保证跨进程设备互斥。旧 [Studio 入口](../../apps/studio/drivers/real_robot_worker.py) 提供兼容子类。历史探针仍经旧入口创建对象，时钟替身移到实际执行模块。
- V6 与旧悬停入口使用共享安全读取和场景。悬停、S 曲线及辨识入口改用核心控制器装配。扫频评分迁到 `robot_core.sweep_metrics`。辨识运行器、调参器和配置保存接口留在 Studio，实际激励与写回缺少可独立验收的真机证据。旧 dry-run 可能打开设备，本轮不执行这些脚本的现场入口。
- 前三批沿用 [M2](P2_02_01_M2_ACCEPTANCE.md)、[规划](P2_02_02_PLANNING_ACCEPTANCE.md)、[D405](P2_02_03_D405_ACCEPTANCE.md)、[Synria](P2_02_03_SYNRIA_ACCEPTANCE.md) 的独立证据。保留 [取消和停泊修复](P2_02_04_CANCEL_PARK_FIX.md)、[队列](P2_02_04_QUEUE_SLICE.md)、[动力学与 FK](P2_02_04_DYNAMICS_FK.md)。离线验收无需另拆驱动包。

## 证据

本机主仓 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。`runtime_logs/p202_045/` 以下简称 E。`before.txt` 为开工时 196 条状态，`inputs.json` 为输入摘要，`after.txt` 和 `final_hashes.json` 记录交付树。`audit.txt` 核验原辨识模块、队列、动力学、FK、安全 YAML、工作台标定、动力学档案和现役设备档案共八项未变。

| 检查 | 观察结果 | 本机证据 |
|---|---|---|
| 队列、取消、停泊、力控、回调 | 迁移前、迁出后和最终 18/18、12/12、44/44。失读时两次各轮询 33 次，零新鲜帧，未确认停泊 | E 下 results.txt、before_*、moved_*、final_*、compared_ok.txt |
| 场景与 FK | 4 个线程共 12 次调用只创建一次。空对象、缺少关节、模型数据不匹配均拒绝，第四次成功。主仓装配、外部场景和 Studio 每帧相等 | E 下 default.txt、final.txt、standalone.txt |
| 冻结输入 | 1,501 帧、10 个数组及合成档案一致。输出 SHA-256 `C925488ACAC1D3CC1E87A8391B1CACBA20066A89DC4E4CE020A54E71D1650609` | runtime_logs 下 p2044_before、p2045_scene2、p2045_moved、p2045_default、p2045_final、p2045_standalone |
| 四个旧入口 | 仅还原列明的导入与构造差异后 AST 相同。S 曲线和辨识仅构造，未启动线程。24 组合成扫频覆盖短序列、缺速度及纹波，旧版、核心和旧路径转发输出相同 | E 下 *.before、imports.txt、sweep_*.txt、audit.txt |
| P0 | 原 210 项中 208 项通过，A 85、B 59、C 44、D 20。24 个脚本进程退出码均为 0。含架构边界 7 项、Studio 模块 11 项、V6 故障 15 项。与控制器专项有重叠 | E 下 old.txt、accept.txt、accept_*、sfinal_* |
| P1 | 坐标 5、记录 7、回放 6 全过。两算法各两次，每次 18 条逐条等于历史同算法结果，重复差为 0，四次设备调用计数均为 0 | E 下 p1_*.txt、location_replay.txt，runtime_logs/replay/run_2d3c53cdd5c9/summary.json |
| Windows Python 3.11.18 | 干净 venv 安装 13/13，pip check 通过。未装 Studio、共享工作区包、MuJoCo、Qt 和设备 SDK。外部模型替身可复用，场景错误时未创建设备，假 SDK 拒绝发送仅回调一次 False。相同安装 D405 11/11，Synria 10/10，含重叠缺依赖用例 | E 下 wheel_final.txt、d405.txt、synria.txt；runtime_logs/p201_evidence_xzz1bo3u/evidence.json |
| 补充安装版计算 | 另一个隔离进程从已安装 wheel 加载核心，额外提供 msdk 的 MuJoCo 4.1.0，阻断 Studio、设备 SDK 和工作区导入。1,501 帧 FK 和前馈力矩逐值一致 | E 下 final_fk.txt |

最终 `robot_core-1.0.1-py3-none-any.whl` 的 SHA-256 为 `c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909`。先前 wheel1 为提取评分前的中间版本。未发布。

初测中场景漏导入 ARM_JOINTS 已修复。首版隔离器误拦 CPU MuJoCo 和临时目录探测，V6 也确实仍依赖 Studio。最终显式使用日志目录、CPU 模型与路径替身，V6 禁用 Studio 后通过。回放启动器先加载 asyncio 后再包装独立子进程，解决 Windows Popen 继承冲突。t1 和首版日志只供排查。

## PowerShell 复现

保留 E 中本机验证辅助文件及冻结输入。下列命令从主仓执行，写入新目录。隔离器使用 Python 导入与审计钩子，未做物理总线监测。

```powershell
Set-Location C:/Robotic/runtime_logs
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
$e=(Resolve-Path p202_045).Path
$tag='check_'+[guid]::NewGuid().ToString('N')
$out=(New-Item -ItemType Directory $tag).FullName
$env:TEMP=$env:TMP=$out
$env:QT_QPA_PLATFORM='offscreen'
$env:PYTHONUTF8='1'
$env:PYTHONDONTWRITEBYTECODE='1'
$tests='../packages/robot_core/tests'
$ct="$tests/controller_baseline.py"
function Invoke-RoboticCheck {
    & $py -I -S -B -X utf8 @args
    if ($LASTEXITCODE) { throw "$args" }
}
foreach ($g in 'all','edges','regression') {
    Invoke-RoboticCheck $ct --group $g
}
Invoke-RoboticCheck $ct --dynamics "${tag}_scene"
Invoke-RoboticCheck $ct --dynamics "${tag}_core" --core-fixture p2044_before
Get-FileHash "p2044_before/outputs.npz","${tag}_scene/outputs.npz","${tag}_core/outputs.npz"
Invoke-RoboticCheck "$e/audit.py"
Invoke-RoboticCheck "$e/matrix.py" runtime_logs/p202_045/imports.py
foreach ($mode in '','1') {
    $env:CORE_SWEEP=$mode
    Invoke-RoboticCheck "$e/matrix.py" runtime_logs/p202_045/sweep.py
}
$env:NO_STUDIO='1'
foreach ($line in Get-Content "$e/accept.txt") {
    $file=($line -split ' ')[1]
    Invoke-RoboticCheck "$e/matrix.py" $file
}
foreach ($file in 'test_offline_location','test_location_record','test_location_replay') {
    Invoke-RoboticCheck "$e/replay.py" "$file.py"
}
Invoke-RoboticCheck "$e/replay.py" location_replay.py --batch replay/run_b1ce3d55c006/frozen
Invoke-RoboticCheck -c "import sys,runpy;sys.path.append('C:/Robotic');sys.argv=sys.argv[1:];runpy.run_path(sys.argv[0],run_name='__main__')" "$tests/verify_wheel.py" --wheelhouse p201/deps --keep-work
$ev=Get-ChildItem -Directory p201_evidence_* | Where-Object {Test-Path "$($_.FullName)/evidence.json"} | Sort-Object LastWriteTime -Descending | Select-Object -First 1
Invoke-RoboticCheck "$e/installed_fk.py" $ev.FullName
$meta=Get-Content "$($ev.FullName)/evidence.json" -Raw | ConvertFrom-Json
$consumer=Split-Path $meta.import_path -Parent
$cp=(Resolve-Path "$consumer/../../../Scripts/python.exe").Path
$env:PYTHONPATH=$null
$fixture=(Resolve-Path $tests).Path
Push-Location $out
try {
    foreach ($dev in 'd405','synria') {
        Copy-Item "$fixture/test_${dev}_boundary.py" -Destination .
        & $cp -I -B -X utf8 -c "import sys;exec(compile(open(sys.argv.pop(1),encoding='utf-8').read(),'wheel_contract.py','exec'))" "$fixture/wheel_contract.py" "--$dev-only"
        if ($LASTEXITCODE) { throw $dev }
    }
} finally { Pop-Location }
```

`audit.py` 检查本轮留存的对照组。新回放目录由程序打印。扫频迁移前输入来自 E 下 mit.before，摘要 `EBE8A2D1BE2956388A27A18D46BAA579DAEE73DF2FE04A65095D240654EB09BD`。批次摘要 `9e00b566cccf19bfc8168f73dbd3462555978c4bcc02ba2768cc621bdcaf0601`。合成参考点误差见 [P1 报告](P1_03_REPLAY_BASELINE.md)。

## 待验与恢复点

1. 本轮跳过 Studio 的 `test_kinematics_verifier_sdk_vs_mujoco` 和 `test_qt_v4_window_keyboard_and_full_replay`，分别需要原厂运动学模块、触觉 SDK 可用及完整窗口路径。不可把历史 210/210 当作本轮结果。
2. Windows 独立安装已验，Ubuntu 原生安装、第二型号真机仍待验。未验证真实控制频率、停止响应、夹持力、定位精度、辨识激励与写回。设备时钟和相机、触觉同步待验，280 对缺时序历史帧不能补证。
3. 若出现偏差，按 E 内摘要和旧脚本快照定位，在旧入口隔离回退相应装配或评分改动，保留既有取消、停泊保护。后续先核验独立 Ubuntu 环境和 SDK 条件。现场、重新标定和 P3 由负责人决定。
