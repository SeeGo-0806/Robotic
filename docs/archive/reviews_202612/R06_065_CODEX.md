# 066 · 2026-12-23 分级验证准备独立复核

**L0 BLOCKED，禁止进入 L1。** 仅交付 [现场记录卡](R06_065_LAB_PLAN.md) 与离线检查工具。没有连接设备、调用实际 SDK 或操作 Studio。用户计划抓取或自动采集，04 仍为冻结掩码离线入口，M2 仍锁定，触觉采集脚本未签收。Ubuntu 待验。

## 首步

在 Windows PowerShell 运行下列命令。保留原始输出，非零或任何未知项均停止推进。命令只读本机文件，不能检测设备是否静止或阻止其他程序运动。

~~~powershell
Set-Location C:/Robotic
& C:/AGY/Miniconda3/envs/msdk/python.exe -I -S -B -X utf8 shared/check_before_lab.py
$LASTEXITCODE
~~~

现场负责人仅凭既有记录与安全位置可见信息填写型号、固件、持物、隔离、急停验证记录及运行中的控制程序。状态不明交现场负责人按现场规程处理。即便文件一致也不自动进入下一等级。分阶段记录风险和验证证据的参考来自 [OSHA 机器人安全技术手册](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)。

## 实测与范围

- 主仓 ba76d199，含既有未提交文件。开始时快照与 064 收尾一致。Codex 从 runtime_logs/r06_061/closed.txt 提取 [137 个固定摘要](R06_065_manifest.json)，交叉核对 064 final.json 的 11 项保护基线，回填脚本清单摘要并校正记录卡的输出格式。未将新改动写入基线。
- 如实运行返回 1，首个差异为 alicia_controller.py。逐项核查另有 force_control.py、apps/studio/tests/test_v4_modules.py 和 hardware/calibration/tactile_grasp_profile.yaml。保护范围 10/11 一致。档案 calibrated 从 false 变为 true，接触阈值 220→55 mN。字段不能代替实测证据。并发改动来源未定，全部保留。064 的 44 进程结果仅对历史范围有效。
- CLI 三次退出 0。开发交付预检、现场卡及[力控退修设计](R06_065_HOLD_REVIEW.md)。Codex 复核目录 runtime_logs/r06_065/，final.txt 与 final.exit 为最终脚本实跑。probe.py 对实盘偏差、额外参数、环境跳过、清单篡改、守卫摘要不符、文件缺失均得到阻断。仅内存模拟全匹配测试成功分支。工具不覆盖新增文件、SDK、运行进程、已加载模块或检查后变动，不能提供物理联锁。

## 退修与准入

1. HOLDING 合成默认档案，未读取现役 YAML。26C4DBE9 与后续 A0054955 版本在保持时间 0.5 s 的构造状态下均给出 500→497.6。首版脚本遇版本变更按设计拒跑。第二版另从 HOLDING 连续 50 帧输入 500 mN，目标保持 500。第 51 帧有效力降至 200 mN，单点 120 mN、扭矩 0.4 Nm 同时超过默认 105 mN、0.35 Nm。滑移计数加一，目标降到 498.425，方向为继续夹紧。详见 sequence.log。仅为控制量，未测物理响应。
2. force_control.py 第 768–793 行用目标差判滑移，just_slipped 能取消禁止收紧条件。待并发写入方交付稳定版本后由 Antigravity 合并整改。饱和或堵转应优先禁止进一步闭合，验证历史力降、稳态欠目标、传感失效、多帧与恢复。不得用调阈值、自动松爪或更新摘要消除反例。设计 R4 仅要求不误判滑移，普通导纳是否保持原值须单独论证。补档案原始证据及授权、全量隔离回归，再独立复审。
3. 本机 msdk editable 映射至 tutorials/vendor_sdk/Alicia-M-SDK/alicia_m_sdk。静态阅读 hardware/device.py 第 456 行以主机解码 time.time() 标记关节状态，无法单独证明采样新鲜。_internal/connection.py 第 188–236 行启动轮询并发送版本请求，可选模式同步。Studio 控制器连接可能初始化 MIT，disconnect 默认 park_first=True。不得把连接、断开或退出当作只读测试。L1 先提交限定设备及固件的收发清单、无执行副作用和异常退出证据、时钟及缓存验证方案。L2 另验实际停稳、持物、失联与退出。L3、L4 逐级另审。

复核复现命令如下，脚本摘要不符须重新审计。probe 的模拟 PASS 不用于现场判定。

~~~powershell
Set-Location C:/Robotic
& C:/AGY/Miniconda3/envs/msdk/python.exe -I -S -B -X utf8 runtime_logs/r06_065/probe.py
& C:/AGY/Miniconda3/envs/msdk/python.exe -I -S -B -X utf8 runtime_logs/r06_065/hold2.py
~~~
