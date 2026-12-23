# P2-02 第 1 项 · M2 数值依赖离线签收

2026-12-20 · 037 → 038 · Codex 开发、自复核并回读最终证据 · **通过，限 M2 离线轨迹与清单校验**。旧清单继续拒绝。未启动真机，未调整现役安全、标定或模型，未重建 Ubuntu 环境。

## 范围与输入

HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`，工作树已有修改。`runtime_logs/p103_036/before.txt` 与 `after_037.txt` 分别为接续 036 时 154 行和第 1 项复核时 163 行的 `git status --short -uall`。59 份受保护输入与 `protected.json` 相符。Windows msdk。原先 M2 目标文件无未提交差异。

- [motion_backend.py](../../projects/auto_real2sim/02_safe_auto_capture/capture_core/motion_backend.py) 和 [manifest_io.py](../../projects/auto_real2sim/02_safe_auto_capture/capture_core/manifest_io.py) 改从 `robot_core.motion` 导入七段 S 曲线、速率映射和默认加速度、加加速度。旧接口仍可导入，控制器实例、硬件流控及速度参数未动。保留 v1 兼容字段 `controller_source` 与既有 backend 名称，表示兼容的控制器。
- [边界测试](../../projects/auto_real2sim/02_safe_auto_capture/tests/test_m2_motion_boundary.py) 冻结起点 [0,−50,−50,0,−45,0] 度。终点分别为原地、[1.5,−50.2,−49.8,0,−45.1,0] 和 [85,−45,−80,25,−35,40]。速度参数 5、18、35、50。单步上限 20°，请求采样 5°，有效上限 2°。
- 12 组、530 个采样点，含规划摘要、完整关节数组、持续时间和插值元数据。`m2_before.json` 与 `m2_after.json` 原始字节 SHA-256 同为 `31F4071ACB6377956592B000C99460A54B8C2CD0B7818BCEFC6AB656984BB359`。迁移前屏蔽 Studio 时退出 1，见 `m2_expected_fail.txt`。迁移后隔离进程通过。静态检查含函数内导入。伪控制器检验默认拒绝、成功及失败回调、路径与速度转发。

## 归档差异与现役对照

[历史终审](../../projects/auto_real2sim/docs/M2_3_ENGINEERING_REVIEW.md) 中两个旧清单绑定 `974F9C580BE5C6976D50A41D240513675484BC135AFE455A9770E3D370DB1FF1`。开工前及验后现役 `hardware/configs/safety_limits.yaml` 均为 `48E097333AA0816970CE97E6B29EBE6291D39F05C8AACAFD1673838B17E789D1`。原始探针 `m2_offline_review_probe.py:64` 仍因两次配置字节不同退出 1。另三个历史探针退出 0，但原始正例均已失效，不能据此判定其变异用例通过。轨迹扫描 552 + 598 段次峰值 1.999108°、1.948712°，终点和步长符合断言。

[新增对照探针](../../projects/auto_real2sim/docs/m2_motion_migration_probe.py) 独立指定 `configs/default_safe_capture.yaml` 和 `workspace_runs/m2_synth_profile/camera_profile.yaml`。保留原清单，分别生成 orbit_3d、recognition 合成预演。两份旧记录均只报权威安全摘要不符，两份新记录的离线计划均通过。两模式的新旧规划摘要、候选视角、过渡段和相机档案摘要全部相同。每模式 9 项变异均按指定原因拒绝，包括缺步长、缺速度、零速度、采样不足、超时差、自放宽时差、桌距不足、自放宽桌距和错误安全摘要。结果见 `runtime_logs/m2_motion/1d301393b263/comparison.json`。保留旧清单失效状态，不以新记录覆盖历史证据。该结果未验证现役控制参数的物理效果。

## 回归

`runtime_logs/p103_036/` 中 `m2_final.txt` 为最后一次对照。`m2_discovery.txt` 为 12/12（原 9 + 新 3），架构边界 7/7、底座 3 组、模块化抓取 4 组、V6 失败传播 15/15、复核探针 5/5。未重复计算分开跑的 M2 套件。`post_m2.txt` 和 `runtime_logs/replay/run_aa2363f22e08/summary.json` 显示迁移后 [P1 批次](P1_03_REPLAY_BASELINE.md) 摘要和两种预测器逐点误差未变。复核直接读取现存证据。真机同步、真机精度、真机停泊与 Ubuntu wheel 待验。

## 复查命令

```powershell
$root = 'C:\Robotic'
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$log = "$root\runtime_logs\p103_036"
$env:TEMP = $env:TMP = $log
$env:PYTHONIOENCODING = 'utf-8'
$env:PYTHONUTF8 = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:QT_QPA_PLATFORM = 'offscreen'
Set-Location "$root\projects\auto_real2sim\02_safe_auto_capture"
& $py -B -X utf8 -m unittest discover -s tests -v
if ($LASTEXITCODE) { throw 'M2' }
& $py -B -X utf8 tests/test_m2_motion_boundary.py --isolated
if ($LASTEXITCODE) { throw 'isolation' }
$plans = & $py -B -X utf8 tests/test_m2_motion_boundary.py --dump
if ($LASTEXITCODE -or $plans -cne (Get-Content "$log/m2_before.json" -Raw).Trim()) { throw 'plans' }
& $py -B -X utf8 ../docs/m2_motion_migration_probe.py
if ($LASTEXITCODE) { throw 'binding' }
foreach ($n in 'm2_offline_review_probe','m2_1_review_probe','m2_2_review_probe','m2_3_review_probe') {
    & $py -B -X utf8 "../docs/$n.py"
    Write-Output "$n exit=$LASTEXITCODE"
}
Set-Location "$root\runtime_logs"
foreach ($f in 'packages/robot_core/tests/test_robot_core','packages/robot_core/tests/test_architecture_boundaries','projects/grasp/03_inference_deploy/scripts/test_modular_grasp_stack','projects/grasp/03_inference_deploy/scripts/test_v6_failure_propagation','docs/reviews/p0_03d_review_probe') {
    & $py -B -X utf8 "../$f.py" -v
    if ($LASTEXITCODE) { throw $f }
}
```

需要单独撤回本批时只回退两个数值导入和原测试中的同一导入，保留现役配置、历史记录和其他工作。下一批为 SafetyGuard 与 TrajectoryPlanner 的离线判定和旧导入兼容。
