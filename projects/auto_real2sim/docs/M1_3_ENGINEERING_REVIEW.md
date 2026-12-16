# M1.3 终审 · camera_profile.yaml v1.1

2026-12-16 ｜ 同意冻结 v1.1 文件字段与下述摘要语义，进入 M2 离线开发。暂缓签收人工核验路径的准入与活动工作台写回。若项目把文件格式与所有准入行为合为一次签收，本轮为有条件通过。剩余问题可在现有字段内修复。

## 按 M1.2 验收表复测

在 01_camera_calibration 使用 msdk 执行原版 ../docs/m1_2_review_probe.py。脚本未改动，SHA-256 为 17c74d67d6e6e6d486542ab41f1fd2b0f97b9300bb1374b4e19cf8136afb4897。逐项检查输出和拒绝原因，另核对单测中的断言。默认环境 11/11 通过，5.113 秒；强制 UTF-8 环境 11/11 通过，4.766 秒。两次均退出 0，未出现上轮子进程解码线程异常。

| 用例 | 实际结果 |
| --- | --- |
| matched | 安装版本一致，RGB-D READY，临时工作台写入成功 |
| previous_ready | 旧文件可读，缺少样本摘要被拒 |
| direct_legacy | 求解器拒绝直接绑定裸列表 |
| empty_hash | 空样本摘要被拒 |
| remounted | CLI 退出 1，明确指出安装版本冲突 |
| metadata_only | CLI 退出 1，明确指出封包摘要失配 |
| serial_only | missing_current_mount_info |
| negative_error | 负误差被拒 |
| large_error | 999 mm 超过默认 10 mm 上限，写回被拒 |

## 冻结时明确摘要作用域

用合成 V2 文件独立计算并比对。V2 封包顶层 samples_sha256 是样本数组摘要，envelope_sha256 是来源与样本的联合摘要。文件求解生成的 profile 中 extrinsics.samples_sha256 等于整个输入文件的原始字节摘要，与封包内同名字段不同；extrinsics.samples_envelope_sha256 等于封包 envelope_sha256。纯内存求解无输入文件时可使用样本数组摘要。M2 的 capture_manifest 应使用 compute_profile_file_sha256 绑定实际 YAML 快照。不要混用语义摘要。

## 人工核验路径的剩余差异

修复报告第二节称重读准入与写回会强制核验人工核验文件摘要。calibration/profile_io.py:694–704 仅检查引用非空、摘要为 64 位十六进制。对首次求解后发生的文件变化，当前实现不能证明所引用的证据仍与归档一致。

补测使用项目合成基准与临时测试记录。首次经 CLI 正常求解，此后保持 profile 字节不变，每次重读并写入不同的临时工作台。

| 外部核验记录状态 | 文件摘要匹配 | RGB-D 准入 | 临时写回 |
| --- | --- | --- | --- |
| 原始 | 是 | READY | 成功 |
| 仅修改安装版本 | 否 | READY | 成功 |
| 移走原文件 | 否 | READY | 成功 |

建议保留归档可读性。对 legacy_samples_attested，在准入及写回共用的检查里，按可信的本地证据位置读取核验文件并比对字节摘要。找不到或不匹配时报告明确原因，禁止活动写回。若采用不可变快照，按摘要解析该快照即可，无需依赖原始绝对路径。补测现有目标文件逐字节不变。此检查针对人工核验路径，不要求 V2 样本提供人工记录。

## 复现与签收边界

在 01_camera_calibration 执行以下命令。两个诊断脚本均使用临时工作台，需检查逐项输出。

~~~powershell
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -m unittest discover -s tests -v
& $py -B ..\docs\m1_2_review_probe.py
& $py -B ..\docs\m1_3_attestation_probe.py
~~~

补测目标为 original 通过，modified 与 missing 不得通过准入或写回。修复后只需复核该路径和原回归集。M2 可立即使用已验证的 V2 合成数据开展坐标链回放、桌面拟合与 MuJoCo dry-run。本次未接入硬件、修改业务代码或共享标定，未验收真机运动。
