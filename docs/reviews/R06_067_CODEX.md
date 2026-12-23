# 067 力控整改独立复核 · 2026-12-23

**结论范围为 Windows 离线软件。当前 L0 BLOCKED。没有联机或操作 Studio，没有更新 064 基线、触觉档案、安全限值或动力学。** 现场首步仍为[验证卡](R06_065_LAB_PLAN.md)中的记录和离线核验。不得依据本报告开始试抓、自动采集或搬运。

## 协调及复现

负责人明确本次力控改动来源。Codex 直接在 Robotic 的「Alicia-M 上位机 V3.2 真机联调」原会话交付反例，Antigravity 撤回直接试抓建议。开发仅限 force_control.py 和 test_v4_modules.py，Codex 独立代测。证据位于 runtime_logs/r06_067/，以下从 PowerShell 运行。

~~~powershell
Set-Location C:/Robotic
$py='C:/AGY/Miniconda3/envs/msdk/python.exe'
& $py -I -S -B -X utf8 shared/check_before_lab.py
& $py -I -S -B -X utf8 runtime_logs/r06_067/data.py
& $py -I -S -B -X utf8 runtime_logs/r06_067/check.py
& ./runtime_logs/r06_067/full.ps1
~~~

full.ps1 使用 064 同组隔离脚本及 Mock。检查每个子进程的 index.txt，不能只看 PowerShell 退出码。observed.json 仅用于检查本轮 11 项测试前后不变。相对 064 有 1 项保护档案差异，即触觉 YAML。并有控制器、力控、V4 测试三个代码差异。来源确认不等于新基线批准。SDK 和 Qt 实窗用例不在矩阵范围。

## 独立反例

- [066 原反例](R06_065_CODEX.md)中夹爪目标由 500 降为 498.425。以 500 mN 稳定 50 帧后降至 200 mN，峰值 120 mN、扭矩 0.4 Nm。修复后第 51 帧为 500。峰值、扭矩、滞后分别触发或组合触发时未继续收紧。无保护的力降仍能触发补力。
- 初修 5e16565c 在锁定 1 或 2 帧后恢复至恒定 200 mN，滤波残差导致额外 180 mN。recovery1.log 与 recovery2.log 记录修前修后。1、2、3、5、10、40 帧恢复用例误计数及误补均为零。解除后普通导纳仍会调节到设定的行程下界 480，不能理解为机械静止。压力中心漂移用例初次失败见 v4pre.log，补齐进入保持时的参考坐标后通过，保留检测断言。
- 30ed1b1f 在相同正时间戳低力反馈重复输入时仍重复更新控制器，30 次后目标 480、滑移两次。duplicate_pre.log 记录了状态变化。修订后同一正时间戳只处理首帧。低力首帧可真实改变目标至 498.425，后续 29 帧重复输入不再累计，倒退输入不推进。APPROACHING、PROBING、HOLDING 分别复测，新任务重置历史。零时间戳合成输入兼容，不属于新鲜度保证。

- 65fc1d8f 对同一 6000 mN 超载样本重复 35 次，软件目标从 519 逐步达到 1000。首次修订把所有重复反馈放在超载检测前，导致同时间戳由低力变为超载时首次保护也被跳过，见 overload_pre.log、conflict.log。Codex 要求恢复原测试并独立记录超载响应。验收条件为重复样本不再累计、首次超载不丢失、下一新鲜超载仍有效，且新任务不继承历史。仅验证软件目标，不能据此认定持物可靠。

## 27 条历史记录

data.log 中两份 JSONL 的摘要与原始分类可追溯。11 条夹稳、7 条过紧、9 条未稳。两份 CAP 过紧记录前 258 帧完全相同。一条为另一条的前缀，按前缀合并后为 6 组。十个分类中位数取整与现有档案一致。不能据此认定 27 次独立试验或 100% 物理拦截。

check.py 对每条记录重新初始化，按 closing_curve 的历史位置、间隔、受力、温度与扭矩输入，假设双侧读数有效。历史输入不随新控制量变化。有的曲线截断或跨越先前接触，第一帧就有保护条件。这是开环回放。7 条过紧记录均在尾帧前出现保护条件，但 9 条未稳记录也有 8 条进入 HOLDING。该现象不能估算真实误判率。

## 真机前仍需解决

1. alicia_controller.py 将进入 HOLDING 作为力控命令完成。interactive_hover_console.py 的 pick 路径调用 evaluate_grasp_outcome 后可继续抬升，connected 加 HOLDING 缺少独立持物确认。需增加当前任务的夹稳证据、超时与失效阻断，独立验证未稳时不发搬运帧。不得用更改标签或放宽阈值代替。
2. 触觉接收时刻与关节主机解码时间无法单独证明采样新鲜。还需验证首次过期、单侧断流、总线积压、实际发送回读、持物下的失联与退出。正时间戳去重无法替代这些验证。
3. 04 保持离线，M2 锁定。L1–L4 各级须另审，Ubuntu 待验。

## 068 签收记录

原力控会话最终版 force_control.py 95902ED7 和 test_v4_modules.py A47016DD 已收回。正时间戳超载独立去重。首次 519，重复 35 次未累计，下一新时间戳 538。同时间戳先低力后超载由 498.5 到 513.5 后保持，滤波未推进。过温、无效和释放优先级用例通过。仅接受本次反例的软件修复，不批准新标定或真机运动。

最终独立脚本及回归结果见 runtime_logs/r06_067/final_checks.log、final_full.log、full_e87df3383af04dac98b587fcef4b3aaf/。最终 44 个进程均退出 0。11 项保护文件三次比对一致，frozen.txt 与 postFull.txt 相同。此前 full.log 中 V4 断言失败原样保留，stable.log 为中间版本。L0.log 仍为拒绝，首个偏差 alicia_controller.py。仅作软件差异检测，不能拦截其他入口。
