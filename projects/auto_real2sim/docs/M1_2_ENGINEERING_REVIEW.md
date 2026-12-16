# auto_real2sim · M1.2 契约冻结复审

2026-12-16 ｜ **暂缓正式冻结 v1.1，允许 M2 离线开发。** 可按现有字段开发读取、回放、桌面拟合及 MuJoCo dry-run，使用合成或隔离的离线数据。暂不把 READY 作为真实安装已核验的凭据。无需推倒现有字段重新设计。

## 已通过的范围

在 01_camera_calibration 用 msdk 默认环境运行 python -B -m unittest discover -s tests，10 组全部通过，耗时 2.715 秒。另一次强制 PYTHONIOENCODING=utf-8 时出现子进程日志按 GBK 解码的线程异常，恢复默认环境后正常。建议测试显式统一子进程编码。

上轮两个 P0 的原始 CLI 用例均已通过。无绑定记录写回被拒、目标不变，裸样本经 CLI 不能借基准文件变成 READY。反序列化与双任务准入表、DirectShow 模拟错序及热插拔、两种 profile 摘要也通过。m1_2_verify_handeye 的文件及语义摘要前缀分别为 31ce887183728589、60d4d5485b2b84cd，RGB-D 被拒。匹配的合成 V2 正例通过 CLI、文件重读、RGB-D 准入和临时工作台写回。

本轮只做离线检查。没有复测 D405、UVC 或串口。D405 占用问题与以下可复现的逻辑缺陷分开处理。

## 冻结阻断项 A · 来源约束只在部分入口生效

- **旧文件直接重读。** 未改动 workspace_runs/m1_1_verify_ready/camera_profile.yaml，文件摘要仍为 c9ebedda740c6b63…，samples_sha256 为空。新版校验返回 True，且可写入新建临时工作台。该历史文件正是上一轮提示来源不足的样例。
- **直接调用求解器。** 通过 UnifiedHandEyeCalibrator.load_samples_json 加载历史裸列表，samples_provenance 为 None。调用 solve 时传 OTHER 和安装标签，默认来源仍为 hand_eye_solver。把结果放入同标签的合成配置后，RGB-D 和写回均通过。此时已有真实文件摘要，所以只检查哈希非空无法解决问题。
- **证据丢失。** 对合成正例清空 extrinsics.samples_sha256 仍能通过两项检查。

定位在 calibration/hand_eye_solver.py 的 load_samples_json、solve（约 470、552、676 行），以及 calibration/profile_io.py 的 _check_extrinsic_identity_and_quality（约 618 行）。目前来源字符串、样本数和误差可以满足来源检查。

**验收条件**：在求解器或统一的验证函数中依据实际加载的样本类型产生来源，裸列表没有独立人工核验时始终为未绑定。配置重读和写回都要求与来源一致的证据。无证据的旧 v1.1 保留归档能力，禁止自动升级。人工核验路径保留核验记录引用及可复核的摘要。无需禁止正常的合成或无硬件回归。

## 冻结阻断项 B · 安装版本冲突仍能获得 READY

| 独立复现 | 当前结果 | 预期 |
|---|---|---|
| V2 样本与基准均为 rev_other | READY，写回成功 | 保持 |
| 同机同内参，基准 mount 和外参均改为 new，样本仍为 rev_other | 输出沿用 rev_other，READY，写回新临时文件成功 | 拒绝冲突或仅归档 |
| 仅把封包 provenance.mount_revision 改为 changed，保留原样本摘要 | 输出 changed，READY | 检出元信息不一致 |
| 导入已完整绑定的临时工作台，只给 expected_serial | 返回 bound | 当前安装信息未知，禁止宣称已核验 |

定位在 scripts/run_camera_calibration.py 224–289、calibration/hand_eye_solver.py 497 和 543、calibration/profile_io.py 832–857、scripts/check_hardware_health.py 193–219 和 373–374。V2 对照基准时仅核对序列号和内参指纹，随后用样本身份重建 mount。工作台导入在当前安装位或版本为空时跳过对应比较，体检默认参数恰为空。此处未复现覆盖已明确绑定到不同设备的目标记录，原目标保护仍有效。

**验收条件**：V2 和人工核验两条路径都对照基准中已知的安装位、版本与构型，冲突即拒。工作台导入缺少当前安装依据时仅供查看。区分样本记录的历史安装与当前安装。封包摘要应覆盖规范化的 provenance 和 samples，明确与整份文件摘要的区别。内部校验和用于发现意外修改，无法独立证明记录来源。

## 写回前的质量检查

合成正例的 rmse_mm 改为 -1 后准入与写回都通过。改为 999 后准入拒绝但写回成功。sync_profile_to_workbench 在 profile_io.py 约 956 行明确传入 max_rmse_mm=None。建议对误差强制非负，并让活动标定写回执行明确的质量上限。若需保存超限结果，保留在归档目录。写回仍可独立于深度任务。无需为该问题新增深度门槛。

## 可重复验证

在 01_camera_calibration 目录运行下列命令。诊断脚本调用现有测试夹具，所有写回均指向自动清理的临时目录。它打印判定供审查，进程退出成功仅表示诊断完成。

~~~powershell
C:\AGY\Miniconda3\envs\msdk\python.exe -B -m unittest discover -s tests -v
C:\AGY\Miniconda3\envs\msdk\python.exe -B ..\docs\m1_2_review_probe.py
~~~

下轮把 previous_ready、direct_legacy、empty_hash、remounted、metadata_only、serial_only、negative_error 和 large_error 转成负例断言，保留 matched 正例。修复后用相同反例复审，不需要等真机空闲才开始 M2 离线工作。
