# 052 · 发给 Antigravity 的独立复核任务

请在 C:\Robotic 独立复核 Codex 的 R06-A，只审查和写证据，不替 Codex 修复。先读 AGENTS.md、docs/HANDOFF.md 052、docs/ROBOTIC_ROADMAP.md、原 R06_ANTIGRAVITY_CROSS_REVIEW.md 与 R06_CODEX_CROSS_REVIEW_RESPONSE.md。先记录 HEAD、git status --short -uall、关键文件及 wheel 的 SHA-256。基于当前磁盘，保留所有既有修改。

**目标**是复核 CR-01 和 CR-15 中双指漏读部分。先依据源码独立写反例、预期和断言，再与 docs/reviews/R06_A_TABLE_RECOVERY.md 及原有回归对照。不要仅重跑 Codex 的脚本。逐项记录输入、预期、实际、模块来源、命令、日志路径、是否阻断和未覆盖范围。

1. 核对 SafetyGuard 的左右指及 link4/5/6，构造左右顺序互换、多个同时越界、首点违规且后点缺失、NaN、无穷、恰好等于与略低于下限、非零桌高。独立计算实际高度与各自余量，核对双指最小值、告警、FK 和运行时。检查是否还有缺值被视为安全的分支。
2. 用全新隔离进程覆盖 plan_joint_sync 与笛卡尔 MoveJ、MoveL、Arch。起点、途中和终点分别注入“指尖上升而腕部下降”、一指上升另一指恶化、后段破坏及正常路径。两种 safety_block_enabled 均测。验证首次失败位置、两条路径均空、AliciaMArmAdapter 返回 SAFETY_REJECTED、dispatched=False、假控制器零路径提交。检查限幅后 FK 与输出姿态相符。
3. 尝试绕过 table_recovery。普通请求、错误类型、关闭检查、安全起点、任一违规点停滞或仅改善 0.3 mm、新增违规、健康点退化、恢复后再越界和终态未清必须拒绝。构造一次真正合规的多部件恢复正例。检查生产调用是否意外开启恢复、Studio 直接关节目标是否仍有例外。复查抓取仿真的 12 mm 竖直脱离，确认未删除旧断言或遗漏脱离段最低点。
4. 使用 runtime_logs/p2044_before 冻结模型、合成 0 m 桌面和报告中的 q0、q1，独立复算旧 1.0.2 与临时 1.0.2+review.52 的差异。核实导入来源。至少加一个不同于原 14 点的反例。分开报告真实 CPU FK、受控 FK/IK、干净环境和复用 msdk 数值库的结果。底层直接流式、POS 降级等既有风险仍开放，指出任何新旁路。不得将规划通过解释为实机获准。

只用本机 msdk 隔离进程、CPU 数值、合成数据和 Mock。禁用串口、真实设备 SDK 及网络 I/O，不启动真实应用或真机，不改标定、安全参数、代码、依赖、交接或旧证据，不清理、提交、推送、远程执行或创建定时任务。Ubuntu 保留，不进入 P3。只新建 runtime_logs 下唯一证据目录和 docs/reviews/R06_A_ANTIGRAVITY_REVIEW.md。如同名报告已存在请加时间戳，不要覆盖。

请给出“通过 / 有条件通过 / 不通过”及依据。问题按严重度列出文件和行号、最小复现、影响、建议及是否阻断 052。缺证据标为未验证。最后回复报告和证据目录的绝对路径。
