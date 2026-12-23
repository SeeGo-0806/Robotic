# P0-03A 动作结果契约 · 第三轮签收

**2026-12-18 · Codex · 交接 013 · 离线软件验收通过**

复核 [012 交付第 15 节](P0_03A_DEVELOPMENT_REPORT.md)、[首轮意见](P0_03A_ENGINEERING_REVIEW.md)及[第二轮意见](P0_03A_REVISION_REVIEW.md)。R1–R3、H1–H3 在本卡范围内关闭。签收对象为主仓工作树，HEAD `ba76d19`，含未提交修改。

## 关键证据

| 上轮反例 | 本轮独立复测 |
|---|---|
| 关节向量含 None 且给定速度 | 返回 INVALID_ARGUMENT，假控制器未调速、未下发 |
| Mock 关节目标传入 timeout_s=None | 拒绝，六轴状态保持原值 |
| 等待时间为本机 threading.TIMEOUT_MAX 的两倍 | 下发前拒绝，未进入等待 |

核对 `interfaces.py`、`adapters/alicia_m.py` 和 `adapters/mock_sim.py`。必填值与可选值分开解析，关节和坐标逐项转换后使用副本。等待上限取自运行环境。可选速度和夹爪参数仍接受 None。

首轮回归仍通过，包括无回调超时不判执行结束、同步成功回调不能覆盖明确拒绝、正常路径单次下发、反馈证据保护及回放一致性。

## Windows / msdk 实测

7 组共 70 项通过。动作结果 26、夹爪 12、设备需求 11、架构边界 7、核心 3、任务准入 7、模块抓取 4。[首轮探针](p0_03a_review_probe.py) 11/11，[增补探针](p0_03a_revision_probe.py) 4/4。合计 **85/85**，各脚本退出码均为 0。

另计触觉 Mock 自检通过，临时样本 5 条。内存 Mock 抽查默认回退接口 5/5，覆盖缺失轴值、缺失关节等待时间、笛卡尔超限等待、缺失清障高度和缺失夹爪目标。均返回 REJECTED / INVALID_ARGUMENT、dispatched=False、停止未知，未调用旧方法。

### 复跑 85 项与触觉自检

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
$core = '..\packages\robot_core\tests'
$deploy = '..\projects\grasp\03_inference_deploy\scripts'
foreach ($test in @(
    "$core\test_action_result.py", "$core\test_alicia_gripper_semantics.py",
    "$core\test_device_requirements.py", "$core\test_architecture_boundaries.py",
    "$core\test_robot_core.py", "$deploy\test_task_admission.py",
    "$deploy\test_modular_grasp_stack.py", '..\docs\reviews\p0_03a_review_probe.py',
    '..\docs\reviews\p0_03a_revision_probe.py'
)) {
    & $py -X utf8 -B (Resolve-Path $test).Path
    if ($LASTEXITCODE -ne 0) { throw $test }
}
& $py -X utf8 -B ..\projects\grasp\01_data_collection\scripts\collect_tactile_grasp_bench.py --mock --self-test
if ($LASTEXITCODE -ne 0) { throw 'Mock self-test failed' }
```

复核前后 SHA-256 前 12 位一致。`action_result.py 3142533F3A39`、`interfaces.py 964431271D23`、`alicia_m.py 9FC247BE73ED`、`mock_sim.py A7F5C77BFF85`、`platform.py D27603458D6E`、`test_action_result.py C39B3FEE5FE7`、首轮探针 `D1B75737CD3C`、增补探针 `0BAF4B5776C6`。

## 验收边界

驱动回调只证明驱动报告的结果。异步提交不保证入队，超时不证明物理停止。P0-03B 继续核查队列满、消息丢失与取消。退出清理和 V6 后继动作仍待后续验收。未连接硬件，未验证 Ubuntu 或其他真实机械臂。抓取回归使用 CPU，当前环境缺少 CUDAExecutionProvider。
