# 050 · R06 桌高防护离线签收

2026-12-21 东京 · Codex 直接开发与复测。**签收 Windows 源码离线范围**。Antigravity 独立复核待负责人安排。Ubuntu 保留，P3 与现场操作未放行。

## 故障与验收

[12 月 21 日巡查](../../architecture_reviews/2026/2026-12-21.md) 使用内存安全配置 `{}` 和目标 (0.30, 0, 0.03) m。[修复前实测](../../runtime_logs/r06_050/before_probe.txt) 中桌高 0.037 m、净空 0.015 m 时下界 0.052 m，拦截 TABLE_Z_FLOOR。损坏 YAML 退回零桌高，NaN 令比较失效，两者均未拦截。只证明判定函数失效，未证明发生过实机动作。

[修复后同探针](../../runtime_logs/r06_4b2b8928d5f446aba23d5b223f78b908/probe.txt) 三例都首先拒绝空安全配置。因此另用 [完整合成安全配置](../../packages/robot_core/tests/test_table_guard.py) 隔离变量，有效 0.037 m 仍拦截同一点，正常高点通过，0、合法负偏移与原 0.0001 m 判定容差保留。损坏、空、缺失、无权限、类型不符、重复键、布尔、数值字符串、NaN 和正负无穷等反例拒绝。通过真实适配器的 connect 调用假控制器工厂，断言返回失败、来源及字段可查，工厂、连接、SDK 和动作调用均为零。另在真实控制器工作循环入口同步注入首次 FK 前损坏的场景，假 SDK 无调用、未连通、明确报错。

## 改动与兼容边界

- [配置解析](../../packages/robot_core/robot_core/safety_config.py) 与 [主仓装配](../../packages/robot_core/robot_core/alicia_workspace.py) 在创建控制器前校验安全必需段、数值、六关节向量、围栏几何与阻断开关。文件中 `collision_monitor.block_unsafe_commands` 必须为 true。工作台 `workbench.table_z_offset_m` 必须为有限数。Studio 旧 load 复用同一入口。文件无效抛 ValueError，适配器继续返回 (False, 原因)。[场景装配](../../packages/robot_core/robot_core/alicia_scene.py) 也拒绝缺损桌高。
- [安全护栏](../../packages/robot_core/robot_core/safety_guard.py) 直接构造须显式传 `SafetyGuard(cfg, table_z_m=...)`。省略高度的外部调用需要更新。[冻结动力学夹具](../../packages/robot_core/tests/dynamics_cases.py) 显式选择仿真零点。现场不能用模拟零值代替缺失的标定。未改现役文件和数值。局部桌高与夹持中心净空均不得低于全局值，原先允许的向下 5 cm 覆盖已移除。低于全局桌面的工位可能被更保守地拒绝。切换前先校验，拒绝无效更新时保留前一围栏，复位恢复全局净空。
- 非有限目标、护栏或 FK 高度触发 `INVALID_SAFETY_INPUT`。先读完两侧指尖与三处腕部高度，再判断碰撞。[规划器](../../packages/robot_core/robot_core/trajectory_planner.py) 对无效输入禁止走向上脱离例外，关闭普通检查也不能绕过。有效配置下原有规划对照序列摘要一致，未以此推定所有轨迹等价。

## 复查

主仓 C:\Robotic，HEAD `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`。本地工作树包含未提交和未跟踪代码，不能只比较 HEAD。[接手时状态](../../runtime_logs/r06_050/before.txt) 230 条。[原文件摘要](../../runtime_logs/r06_050/before.json) 仅覆盖三份初查源码。[收尾状态](../../runtime_logs/r06_050/after.txt) · [交付摘要](../../runtime_logs/r06_050/final_hashes.json) · [硬件目录摘要](../../runtime_logs/r06_050/hardware.json)。hardware/calibration 和 hardware/configs 共 11 文件复查一致。

在本机 PowerShell 7 运行下列命令，每次生成独立日志目录。保留本地 msdk、MuJoCo CPU 资源、`runtime_logs/p202_045/matrix.py`、`runtime_logs/p2044_before` 和 `runtime_logs/r06_050`。[完整脚本](../../runtime_logs/r06_050/retest.ps1) · [本轮输出](../../runtime_logs/r06_050/run1.txt)。脚本依赖本机忽略目录，主仓 Git 单独检出不包含这些记录。

```powershell
Set-Location C:/Robotic
pwsh -NoProfile -File runtime_logs/r06_050/retest.ps1
if ($LASTEXITCODE) { throw 'R06 regression' }

# 单独复核专项
Set-Location C:/Robotic/runtime_logs
& C:/AGY/Miniconda3/envs/msdk/python.exe -I -S -B -X utf8 p202_045/matrix.py packages/robot_core/tests/test_table_guard.py
if ($LASTEXITCODE) { throw 'R06 cases' }
```

最终日志目录 `runtime_logs/r06_4b2b8928d5f446aba23d5b223f78b908/`。各组有重合，不合计为唯一用例数。

| 离线范围 | 结果 |
|---|---|
| [R06 专项](../../runtime_logs/r06_4b2b8928d5f446aba23d5b223f78b908/test_table_guard.txt) | 11/11，含组合碰撞、切换、FK、运行时和规划反例 |
| 底层、静态边界、动作结果、设备要求、关闭策略、夹爪、队列桥接 | 3、7、26、11、12、12、7 项均通过 |
| 控制器 all、edges、regression | 18/18、12/12、44/44，驱动导入及违规记录为空 |
| 规划、Studio 与仿真 | 无 Studio、旧导入一致、仅构造 3 项通过。MoveL、Arch、抓取与安全套件通过。V4 选取 11 项通过，排除 SDK 对比和完整 Qt 窗口 |
| 数值对照 | [动力学与 FK](../../runtime_logs/r06_4b2b8928d5f446aba23d5b223f78b908/dynamics.txt) 1,501 帧，10 个数组与合成档案和冻结夹具一致。合法规划 dump 修复前后 SHA256 均为 `48132a0c047804888b72adf1eeb74e04ccdee17d6c0590bdabb8751d339cf966` |

## 交叉审查委托（未发送）

请 Antigravity 独立阅读 050 和实际工作树，先只读复测。自行构造完整安全配置，分别改变工作台和安全文件，核对出错路径、SDK 零调用和合法负桌高。重点寻找局部工位降低全局底线、首次 FK 读取失败、双指或腕部一处越界且另一处 NaN、向上脱离例外与旧构造方法的遗漏。报告文件行号、最小反例、期望与实际。仅用隔离 Mock，不接设备，不改现役参数，不提交。

**未验证**　有限但物理错误的标定需要独立参考。未建立热更新或持续文件监测，已加载的有效对象不会因磁盘文件后来改变而自动失效。未重建分发 wheel，046 旧 wheel 不含本修复。未验证原生 SDK、实机传感器、制动效果、Ubuntu 或完整桌面。后续由负责人安排独立审查和部署前复核。
