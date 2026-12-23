# P2-02 第 2 项 · Alicia-M 安全判定和轨迹规划

2026-12-20 · 038 → 039 · Codex 直接开发及自复核 · **离线签收**。前一批见 [M2 数值依赖](P2_02_01_M2_ACCEPTANCE.md)。下一批为 D405 和触觉采集，分设备推进。

## 边界与实现

- 工作树 `C:\Robotic`，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。开工前 165 行状态，见本地 `runtime_logs/p202_038/before.txt` 与 `before.json`。保留原有未提交的控制器、适配器和测试改动。原 Studio 两个核心模块与 HEAD 一致，已用原逻辑冻结基线。
- [安全判定](../../packages/robot_core/robot_core/safety_guard.py) 接收调用者传入的完整配置字典和桌面高度。无默认工作区路径、YAML 读写或 UI。上层仍通过 [Studio 兼容类](../../apps/studio/core/safety_guard.py) 选取配置、合并原默认项和持久化调参结果。两个路径按仓库位置解析，`samefile` 验证仍指向现役文件，未写回。保留旧缺档回退行为，缺失配置的物理准入未在本卡验证。
- [规划器](../../packages/robot_core/robot_core/trajectory_planner.py) 使用传入的模型和安全对象。旧模块继续转发。基础包不要求 MuJoCo，导入规划模块需要该依赖，缺失时返回明确异常。FK 及碰撞检查也需要 MuJoCo。代码仍为 Alicia-M 六轴模型，未宣称任意机械臂即用。
- [Alicia-M 适配器](../../packages/robot_core/robot_core/adapters/alicia_m.py) 延迟导入底座规划器。Studio 的 `RealRobotController.from_workspace()` 负责创建带现役安全对象的控制器，适配器复用同一控制器和安全对象。旧构造函数不变。静态依赖例外由 6 项收紧到 4 项，剩余控制器 1 项、D405 1 项和触觉 2 项。未调整命令处理、标定、安全参数、模型和速度表。

## 独立复核

| 输入与检查 | 实测结果 |
|---|---|
| [边界脚本](../../packages/robot_core/tests/test_alicia_planning_boundary.py) 对六轴分别输入下界外 1°、下界、中点、上界、上界外 1°，加桌面阈值上 10 mm、等于阈值、低 1 mm 和超界 X | 34 份报告含限幅、等级、阻断位及告警，迁移前后完全相同。关节超界保持限幅语义，桌面下方和超围栏目标阻断 |
| 速度参数 5 至 50，逐整数核对增益、重力缩放、标志及分数 | 46 份查询相同 |
| MuJoCo 工作台同一初态，MoveJ 第一轴增加 1°，MoveL 低于下限，Arch 超围栏，MoveL 和 Arch 目标 (0.28,0,0.14) m | 成功、拒绝、拒绝、成功、成功。三条有效路径 5、25、35 点。完整关节、笛卡尔路点及失败原因相同 |
| 原 HEAD 的函数和方法语法树与迁移后两层合并结果 | 安全模块 19、规划模块 6，逐个相同。见 `ast.txt` |
| 禁止 Studio、SDK、串口和 Qt 导入的新进程 | 合成六轴 MuJoCo 模型与假控制器规划成功，未连接，重复访问复用同一规划器。旧入口构造测试阻断 connect，未启动工作线程 |

`baseline.json` 和 `migrated.json` 使用相同 JSON 序列化和 ASCII 输出。两份 SHA-256 均为 `907825C2D1BFF32AAB70CF57593685FB5540DC0A8ED5E8EB8A014EDE4F4CC3D3`。具体参数保留在本地日志，不把活动配置打入 wheel。

## 回归与安装

- Windows msdk，Python 3.11.18。`runtime_logs/p202_038/` 中 11 个 unittest 脚本 **123/123**。规划边界 3、架构 7、队列桥接 7、夹爪 12、动作结果 26、退出 12、设备要求 11、V6 失败传播 15、复核探针 5、驱动队列 19、驱动退出 6。无跳过。另有底座 3 组、模块化抓取 4 组、Studio 抓取与安全仿真 3 组和 V4 动态围栏 1 组。ONNX Runtime 未提供 CUDA，GPU 未验证。
- 本机离线 wheelhouse `runtime_logs/p201/deps/`，临时干净环境普通安装 **9/9**，`pip check` 通过。安装证据 `runtime_logs/p201_evidence_ph0p_6m8/evidence.json`。测试 wheel 沿用项目版本 1.0.1，SHA-256 `525caea114d73c34d582a65479fd68dcd07ddd495bf0125d3acccb6453325b33`。与 P2-01 历史包以摘要区分，未覆盖或发布。无 Studio、主仓 .pth、MuJoCo 或硬件 SDK 时确认基础导入、Mock 和可选依赖错误。
- 59 个受保护输入复核未变。沿用第一批的冻结回放证据，不重跑已签收 P1-03。回放只证明固定输入下的复现性。Ubuntu 安装、真实传感器时间配对、真实定位与运动安全均未验证。未连接设备、推送或新建计划任务。

## 复现

从含有原记录和本地依赖的主仓运行。基线为迁移前同一脚本 `--dump` 的输出，复查不覆盖原文件。安装验证器在独立临时环境运行，无需联网。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$env:TEMP = $env:TMP = 'C:\Robotic\runtime_logs\p202_038'
$env:PYTHONUTF8 = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:QT_QPA_PLATFORM = 'offscreen'
$t = '../packages/robot_core/tests'
$d = '../projects/grasp/03_inference_deploy/scripts'
$s = '../apps/studio/tests'
$current = & $py -B -X utf8 "$t/test_alicia_planning_boundary.py" --dump
if ($LASTEXITCODE -or $current -cne (Get-Content p202_038/baseline.json -Raw).Trim()) { throw 'planning' }
foreach ($file in @(
    "$t/test_alicia_planning_boundary","$t/test_architecture_boundaries","$t/test_robot_core",
    "$t/test_alicia_queue_bridge","$t/test_alicia_gripper_semantics","$t/test_action_result",
    "$t/test_shutdown_policy","$t/test_device_requirements","$d/test_modular_grasp_stack",
    "$d/test_v6_failure_propagation","../docs/reviews/p0_03d_review_probe",
    "$s/test_driver_queue_lifecycle","$s/test_driver_shutdown_lifecycle","$s/test_grasp_and_safety"
)) {
    & $py -B -X utf8 "$file.py" -v
    if ($LASTEXITCODE) { throw $file }
}
& $py -B -X utf8 -c "from studio.tests.test_v4_modules import test_safety_per_joint_mit_and_workspace_fence as run; run()"
if ($LASTEXITCODE) { throw 'V4' }
& $py -B -X utf8 "$t/verify_wheel.py" --wheelhouse p201/deps
if ($LASTEXITCODE) { throw 'wheel' }
```

回退边界为本批安全和规划模块、Studio 转发及控制器工厂、适配器的两处延迟导入和对应测试。回退时按本批改动块处理，保留更早的队列和动作逻辑。无需修改安全或标定文件。
