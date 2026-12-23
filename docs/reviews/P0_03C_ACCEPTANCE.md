# P0-03C 第四轮独立复核与离线签收

2026-12-19 · Codex · 交接 028 → 029 · **通过**。签收范围为退出策略、驱动清理与 V6 退出路径。P0-03 总卡保持开放，下一步为 [P0-03D](P0_03D_TASK.md)。

## 复核结论

对照[开发报告](P0_03C_DEVELOPMENT_REPORT.md)、[首轮](P0_03C_ENGINEERING_REVIEW.md)、[第二轮](P0_03C_REVISION_REVIEW.md)和[第三轮](P0_03C_THIRD_REVIEW.md)复核记录检查现有工作树。未修改业务代码或既有测试。

- 027 的反例已关闭。旧同步关节、笛卡尔与手动夹爪入口对支持结构化结果的适配器只调用一次，平台保留未确认结果，再向调用方返回兼容值。回调丢失时，超时不能证明已停止，退出禁止停泊。第三轮原探针连续三轮均为 4/4。
- 反向验证覆盖正常完成、NaN 零下发拒绝和只提供旧接口的第三方适配器。零下发拒绝不会单独导致正常空载退出失去停泊资格。复查退出期间业务准入、资源间未决状态隔离、驱动清理与 V6 异常退出，既有探针均通过。
- 另用 AliciaM 实际适配器配假控制器、规划与反馈，对旧笛卡尔和手动夹爪分别模拟成功与丢回调。四组均只下发一次，空载对照中成功允许停泊，超时禁止停泊。临时检查不计入回归总数。

## 离线复现

先运行 [A 签收命令](P0_03A_ACCEPTANCE.md) 与 [B 签收命令](P0_03B_ACCEPTANCE.md)，再执行下列脚本。A 85、B 61、C 专项 12 + 6 + 6、独立探针 9 + 7 + 4，共 **190/190**，重复运行不重复计数。触觉 Mock 自检 5 条另计，所有脚本退出码均为 0。

```powershell
Set-Location C:\Robotic\runtime_logs
$env:QT_QPA_PLATFORM = 'offscreen'
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
foreach ($file in @(
    '..\packages\robot_core\tests\test_shutdown_policy.py',
    '..\apps\studio\tests\test_driver_shutdown_lifecycle.py',
    '..\projects\grasp\03_inference_deploy\scripts\test_v6_exit_cleanup.py',
    '..\docs\reviews\p0_03c_review_probe.py',
    '..\docs\reviews\p0_03c_revision_probe.py',
    '..\docs\reviews\p0_03c_timeout_probe.py'
)) {
    & $py -B -X utf8 (Resolve-Path $file).Path
    if ($LASTEXITCODE -ne 0) { throw $file }
}
```

复核前后 SHA-256 前 12 位一致。platform.py `6979498ECD52`、shutdown_policy.py `6FE08349C00D`、alicia_m.py `05B9501AD57C`、robot_core/__init__.py `7032AC1F1EE5`、real_robot_worker.py `6A56C263B004`、interactive_hover_console.py `BB8F1EBE22BB`。上列前三份专项测试依次为 `1A65C0A74878`、`017657C71C98`、`CAC9BC38D5E2`。

Windows 离线验证。ONNX Runtime 提示 CUDA provider 不可用，未验证 GPU。未接设备，未验证 Ubuntu、原生 I/O 永久阻塞、物理停止或断联后夹持供力。软件禁止发送停泊指令不能证明机械臂已经停止。
