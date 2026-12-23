# P0-03C 第三轮独立复核

2026-12-19 · Codex · 交接 027 · **暂不签收，仅退回同步旧接口超时后的停泊判定**

[交付 026](P0_03C_DEVELOPMENT_REPORT.md)已修复[第二轮](P0_03C_REVISION_REVIEW.md)五个具体反例。本次核对[任务书第 2 节](P0_03C_TASK.md)中超时及执行状态未知时禁止自动停泊的要求，发现同一个动作经两个入口返回后，退出策略仍不一致。

## 可直接转发

> 接手 027，继续 P0-03C。请读本报告，复现并修复旧同步接口丢失超时证据的问题，核查关节、笛卡尔和手动夹爪的同类入口。保持旧返回类型、兼容旧适配器、每个动作只下发一次。补回归，不能修改 Codex 探针或用一律禁止正常停泊来通过。复跑原 185 项、本文 4 项及触觉 Mock 自检，另列新增测试。沿用原卡范围，只做离线修订，不改控制参数和供力策略、不连接设备、不提交、不进入 D。更新开发报告与交接板后交 Codex。若中途暂停按接管说明保留断点。

## 最小反例

[独立探针](p0_03c_timeout_probe.py)使用真实 RobotPlatform 和 AliciaMArmAdapter，替换底层控制器与状态读取。无夹爪、模拟在线使能、反馈新鲜且 busy=False。每条路径均只调用一次 send_joint_target，等待 1 ms 后显式请求退出停泊。无回调时控制器已接受提交，不能确认物理停止。

| 接口 | 假控制器结果 | 业务返回 | 实际传给控制器的 park_first | 预期 |
|---|---|---|---|---|
| move_joints_result | 成功回调 | SUCCEEDED | True | True |
| move_joints | 成功回调 | True | True | True |
| move_joints_result | 无回调 | TIMED_OUT | False | False |
| move_joints | 无回调 | False | True | **False** |

[V6 第 1285 行](../../projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py#L1285)使用旧入口。[Alicia-M 第 364 行](../../packages/robot_core/robot_core/adapters/alicia_m.py#L364)将结构化结果折叠为布尔值。[平台旧入口](../../packages/robot_core/robot_core/platform.py#L1177)随后只看到 False。[旧接口结算](../../packages/robot_core/robot_core/platform.py#L1022)移除了在途令牌，对同步 False 未登记未决状态。可复用结构化单次执行再映射旧返回，或对无法证明停止的旧失败保守处理。不要用 False 猜测具体错误，也不要二次下发。明确区分已知零下发拒绝与提交后的超时。仅修改 V6 调用方不能修复平台公共接口。

## 复测记录

Windows msdk、Qt offscreen，A 85、B 61、C 专项 23、首轮探针 9、二轮探针 7，共 185/185。触觉 Mock 自检另计 5 条样本。二轮探针 3 次均通过。新增 4 项连续 3 次均 3/4，退出码 1。未接设备，未观察物理停泊，未测 Ubuntu 和原生阻塞 I/O。

```powershell
Set-Location C:\Robotic\runtime_logs
& 'C:\AGY\Miniconda3\envs\msdk\python.exe' -B -X utf8 ..\docs\reviews\p0_03c_timeout_probe.py
```

本轮工作树复核前后 SHA-256 前 12 位一致。platform `30212131851C`、Alicia-M `05B9501AD57C`、driver `6A56C263B004`、V6 `BB8F1EBE22BB`、shutdown_policy `6FE08349C00D`、平台专项测试 `4653C80334F0`。
