# P0-03B 第一轮独立复核

2026-12-19 · Codex · 交接 015 · **退回修复，暂缓 P0-03C**

对照[任务书](P0_03B_TASK.md)、[交付第 3–6 节](P0_03B_DEVELOPMENT_REPORT.md)和 [README](../../packages/robot_core/README.md)。普通队列容量保护、原回归及新增正常路径通过。仍有取消后继续下发、错误成功、部分提交及等待方遗漏。以下为本轮工作树的行为，不推断是哪次改动引入。

## 可直接转发给 Antigravity

> 接手 015，继续 P0-03B。先读本报告和原任务书。按 B1–B5 修复，优先消除取消后继续发送和失败目标复用。沿用原写入边界，另可在原 B 测试文件中追加回归。用假 SDK 驱动生产 _worker_loop，保留原测试，不改 Codex 探针。复跑 115 项、触觉自检和本轮 10 项，交付逐项轨迹、剩余风险和文档更正，更新交接板交 Codex。禁止真机、训练、调参、提交及 C/D 开发。若公共契约需要调整，列出最小阻塞点，先完成其余修订。

## 九个失败用例，按五组返修

行号相对 [real_robot_worker.py](../../apps/studio/drivers/real_robot_worker.py)（W）、[alicia_m.py](../../packages/robot_core/robot_core/adapters/alicia_m.py)（A）。用例名省略 test_ 前缀。

### B1 · 取消与停止没有阻止旧动作继续执行

- `cancel_during_release`（W 670–678、1436–1447）。从 500 释放至 900，首次发送 538 后调用 cancel_motion。回调收到一次 False，但随后的八个目标从 568.4 增至约 781.2。回调结算后力控仍在推进 RELEASING。验收要求取消后不再推进被取消目标，保持与继续松爪须分开验证。不能以清空回调代替停止动作。
- `stop_before_start_consumed`（W 348–351、1220–1282）。先排入抓取，再发停止，控制通道抢先消费停止，旧抓取随后仍调用 start_grasp 一次。停止应使受影响的旧请求失效，等待方只收一次失败。补测停止后的新请求和其他队列项，避免误伤。

### B2 · 发送失败、超时与锁存目标不一致

- `failed_target_not_replayed_by_gripper`（W 821–849、890–915）。原锁存六轴全零，假 SDK 明确拒绝关节目标。随后只调夹爪，发送帧仍携带被拒绝的限幅后目标 `[10,0,0,10,10,10]`。在可确认受理前不得覆盖可信锁存值。发送结果不明时禁止盲目重发。补测异常分支。
- `joint_timeout_is_not_success`（W 920–945）。假反馈一直为零，目标各 10 度，始终不满足到位条件，内部轮询自然到期仍回调 True。应仅在满足完成条件时成功，超时不能推断停止。此处是驱动内部超时，与 A 卡调用方等不到回调的场景不同。

### B3 · 释放结果未绑定必要帧发送结果

- `release_sdk_false`、`release_exception_notifies_before_shutdown`（W 400–462、1436–1447）。从 500 释放至 506，必要帧返回 False，仍收到 True。改为抛异常时，退出清理前没有回调，退出时才收到 False。当前代码先清除请求引用，再发帧，且忽略返回值。要求必要发送拒绝或异常立即失败一次，保持请求可追踪，不能只据 IDLE 报成功。正常对照 `normal_release` 一次发送、一次成功。

### B4 · 夹爪提交仍可能只执行一部分或重复提交

- `last_slot_interleaving`（A 601–623）。余一个槽位，注入另一生产者在容量检查后立即占用它。手动夹爪提交被拒，控制通道仍残留一条停止力控命令。用单个原子操作表达关联动作，或将停止与受理绑定在消费分支。拒绝不得改变力控。预检无法预留槽位。
- `no_retry_after_internal_typeerror`（A 706–713）。模拟兼容控制器已记录请求后内部抛 TypeError，同一 650 目标被调用两次。调用前判断是否支持回调，提交后不能靠捕获 TypeError 猜测签名并重试。旧接口无法确认本次完成时，不得将旧 IDLE 当作证据。这是兼容分支的故障注入，未断言真实 SDK 会抛该异常。

### B5 · 初始化失败遗漏已受理动作

- `worker_init_failure`（W 1130–1173、1465–1480）。控制器尚未连通，直接提交已受理，假 SDK 创建失败。生产循环提前返回，队列非空且回调为空。未就绪可直接拒绝，已受理则须失败通知一次、清空并关闭入口。补测创建后初始化抛错与重连。

## 验证范围与复现

原 7 组 70 项、A 两份探针 15 项、B 驱动 9 项（内含 20 轮竞态）、桥接 5 项、Studio 3+13 项，全部脚本退出码 0，共 115 项。触觉自检另计 5 条临时样本。模块抓取使用 CPU。Windows / msdk，未接硬件，未验证 Ubuntu、物理停止或原生阻塞 I/O。

原驱动测试的 `_start_fake_worker` 自行实现了消费循环（[源码](../../apps/studio/tests/test_driver_queue_lifecycle.py#L75)），不能证明生产分支全部成立。[独立探针](p0_03b_review_probe.py)用内存 SDK、假时钟与可控反馈同步驱动生产循环，另直接测试驱动辅助函数和适配器。两次 1/10 通过，9 项失败，退出码 1。模拟时间和目标值用于复现逻辑，不代表真实运动。最后槽位通过确定性插入竞争提交复现，不是概率统计。

```powershell
Set-Location C:\Robotic\runtime_logs
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -X utf8 ..\docs\reviews\p0_03b_review_probe.py
```

原套件命令见 [A 签收报告](P0_03A_ACCEPTANCE.md)和 [B 交付第 5 节](P0_03B_DEVELOPMENT_REPORT.md)。复核工作树 SHA-256 前 12 位依次为 command_queue `436334D5E45A`、real_robot_worker `39324C9A6410`、alicia_m `15529366C597`、驱动测试 `2A3DE6864F56`、桥接测试 `3F6779962283`。

**文档修订**　README 第 111 行需区分 cancel_motion 直接清退和控制通道入队，限定释放回调保证的适用边界。补充生产循环测试结果，不将替代循环的覆盖范围外推到全部驱动分支。
