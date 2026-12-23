# P0-03D 第二轮复核与正式签收

2026-12-20 · 交接 032 → 033 · **Windows 离线软件验收通过**。P0-03D 签收，P0-03 及 P0 的软件清单完成。负责人授权 Codex 直接接管开发、复测和签收。本次为 Codex 自复核，未引入第二位审查人。

对照[原任务](P0_03D_TASK.md)、[首轮反例](P0_03D_ENGINEERING_REVIEW.md)和[接管开发记录](P0_03D_DEVELOPMENT_REPORT.md)。后续开发入口见 [V6 接口约定](../../projects/grasp/03_inference_deploy/INTERFACES.md)。

## 反例与通过证据

接管前先复现 031 的 4 项失败，原探针退出码 1。修订后同一份[探针](p0_03d_review_probe.py)通过 5/5，退出码 0。第五项包含下降、转移、放置下降、撤离、返回五个取消注入子场景。

| 故障 | 接管前 | 修订后实测 |
|---|---|---|
| 预抓取中输入 estop | 输入后继续 6 移动、1 抓、1 放并报成功 | 首次移动 → 输入 estop → 底层急停。无后继动作或抓放成功提示 |
| 预抓取超时，队列已有 scan | 共 2 次运动，scan 成功 | 仅 1 次运动，旧队列无法恢复业务 |
| 抓取返回 EMPTY，随后 quit | 断开时请求停泊 | 仅预抓取与下降，失败步骤 adaptive_grasp，park_first=False |
| 自适应抓取抛异常 | 丢失任务名及完成历史 | pick:block#1 在 adaptive_grasp 失败，保留 pre_grasp、grasp_descend |

正常九步对照仍有 7 次移动、1 抓、1 放，空载正常退出允许策略判定停泊。新测试另验证释放异常时保留前六步与原开始时间，无撤离、无后续扫描。触觉启动缺失时仍可单独扫描，执行中丢失则停止后续动作。

## 完整回归

Windows、msdk、Qt offscreen，全部 25 个脚本退出码 0。沿用前期统计口径，A 85、B 61、C 44、D 原 8 + 新 7 + 首轮探针 5，共 **210/210**。触觉 Mock 自检另计 5 条。

追加检查不重复计数。阻塞假驱动等待急停和预抓取中输入急停两项各重复 5 次，共 10/10。另用内存注入检查 SUBMITTED、ACCEPTED、RUNNING、带 emergency_stop 的 CANCELLED 后均未调用排队释放。让设备检查暂停后分别模拟 Esc 和窗口关闭，恢复检查后均未发送运动，断开不请求停泊。

先按 [C 验收记录](P0_03C_ACCEPTANCE.md)复跑 A、B、C 和触觉自检，再执行以下命令。

```powershell
Set-Location C:\Robotic\runtime_logs
$env:QT_QPA_PLATFORM = 'offscreen'
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
foreach ($file in @(
    '..\projects\grasp\03_inference_deploy\scripts\test_v6_failure_propagation.py',
    '..\docs\reviews\p0_03d_review_probe.py'
)) {
    & $py -B -X utf8 (Resolve-Path $file).Path
    if ($LASTEXITCODE -ne 0) { throw $file }
}
```

最终全量回归前后 SHA-256 前 12 位一致。交互入口 `13CB27A1292C`、任务模块 `D31036C6F2B6`、V6 失败传播测试 `00A14F57B358`。原探针接管前后均为 `C128B685B146`。平台、真实驱动及 AliciaM 适配器与 C 签收摘要一致。

## 边界

未接真机、未验证 Ubuntu、物理停止、持物供力、原生 I/O 永久阻塞或所有线程交错。软件急停只证明请求路径与后续指令阻断，不能替代硬件保护。ONNX Runtime 提示 CUDA provider 不可用，未验证 GPU。第三方 URDF 解析器报告文件句柄 ResourceWarning，未改外部依赖。任务记录为会话内数据。下一卡按既定顺序进入 P2-01，现场实验仍暂缓。
