# P0-03A 二次复核 · 交接 011

2026-12-18 · Codex · **R3 仍有缺口，暂缓 P0-03B**。对照[开发报告第 14 节](P0_03A_DEVELOPMENT_REPORT.md)与[首轮复核](P0_03A_ENGINEERING_REVIEW.md)，原失败用例均已修复。此次只退回输入校验。

## 可转发给 Antigravity

> 请接手 011，仅完善 P0-03A 的 R3。阅读本报告。区分必填和可选数值，校验每个关节和坐标值，在调用控制器或改变状态前完成参数转换与等待范围检查。保留可选参数的 None 语义。检查默认接口、Alicia-M 和 Mock 的同类入口，补回归。限交接板范围，保留已有工作，不修改两份独立探针，不接设备、不训练、不提交、不启动 B/C/D。复跑原 7 组、两份探针并更新开发报告与交接板，交 Codex 复核。

## 复测依据

Windows 本机 msdk 离线运行。动作结果 25、核心 3、架构边界 7、夹爪 12、设备 11、任务准入 7、抓取 4，共 69/69。抓取用 CPU。首轮独立探针 11/11。触觉 Mock 自检 5 个样本通过。R1、R2 和 H1–H3 在原复核范围内通过。新增 4 项中 NaN 对照通过，以下 3 项失败。未测真机、Ubuntu 或物理停止。

源码行号相对 `packages/robot_core/robot_core/`。`interfaces.py` 中 `_validate_finite_opt` 接受 None，`_validate_finite_seq` 对每个元素也使用它。超时仅检查有限且非负，未检查等待原语的上限。

| 最小输入 | 实际行为 | 预期 |
|---|---|---|
| Alicia-M 关节 `[0.]*5+[None]`，`speed=12, wait=False` | `adapters/alicia_m.py:293–297` 先调用 set_speed，再调用假控制器 send_joint_target。真实驱动在 `apps/studio/drivers/real_robot_worker.py:598` 会尝试 float 转换，未证明硬件收到目标。 | 拒绝，控制器方法调用数为零 |
| 已连接 Mock 关节 `[5.]*6`，`timeout_s=None` | `adapters/mock_sim.py:165–167` 先将六轴全部写为 5，随后 float(None) 引发 TypeError | 拒绝，原状态不变 |
| Alicia-M 等待模式，`timeout_s=2*threading.TIMEOUT_MAX`，假控制器不回调 | 已调用一次 send_joint_target，随后 `adapters/alicia_m.py:129` 的 Event.wait 抛 OverflowError | 下发前拒绝超出本机等待能力的值 |

建议沿用 `REJECTED / INVALID_ARGUMENT`，`details.dispatched=False`，停止状态未知。先生成已验证的目标副本，提交时复用。同步检查笛卡尔坐标、清障高度、夹爪目标和第三方默认回退。等待上限取运行时值，避免写死 Windows 常量。

## 复现

[首轮探针](p0_03a_review_probe.py)和[增补探针](p0_03a_revision_probe.py)独立运行，后者复用前者的假控制器。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -X utf8 ..\docs\reviews\p0_03a_review_probe.py
& $py -B -X utf8 ..\docs\reviews\p0_03a_revision_probe.py
```

工作树 SHA-256 前 12 位为 `action_result.py 3142533F3A39`、`interfaces.py 2C875E24A156`、`adapters/alicia_m.py 2A7C62C91B27`、`adapters/mock_sim.py E7A675C6D4C5`、`platform.py D27603458D6E`。
