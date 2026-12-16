# `auto_real2sim` · M1.3 契约冻结终审闭环报告（响应 `M1_2_ENGINEERING_REVIEW.md`）

> **日期**：2026-12-16  
> **结论**：`M1_2_ENGINEERING_REVIEW.md` 全部 2 项冻结阻断项、写回质量检查及 UTF-8 子进程编码建议均已修复闭环；原诊断脚本 `m1_2_review_probe.py` 全部 8 个负例 100% 拦截且 `matched` 正例保持通过。可提交复审正式**冻结契约 1 (`camera_profile.yaml` v1.1)**，同时并行推进 M2 离线开发。

---

## 一、`m1_2_review_probe.py` 修复前后逐项对照

| 诊断用例 | M1.2 复审前结果 | M1.3 修复后实测结果 | 对应落点 |
| :--- | :--- | :--- | :--- |
| **`matched`**（正例） | `RGB-D ready: True, sync: accepted` | **`RGB-D ready: True, sync: accepted`**（`rev_other == rev_other`） | 保持 |
| **`previous_ready`** | `RGB-D ready: True, sync: accepted` | **rejected**（缺少 64 位 `samples_sha256` 证据；保留 `load_camera_profile` 归档可读） | `profile_io._check_extrinsic_identity_and_quality` |
| **`direct_legacy`** | `RGB-D ready: True, sync: accepted` | **rejected**（裸列表无 `attestation` 时在 `solve()` 直接拒绑；默认归档求解强制 `source='legacy_unverified_samples'` 且空绑定） | `hand_eye_solver.UnifiedHandEyeCalibrator.solve` |
| **`empty_hash`** | `RGB-D ready: True, sync: accepted` | **rejected**（缺少合法 64 位 `samples_sha256` 证据） | `profile_io._check_extrinsic_identity_and_quality` |
| **`remounted`** | `rev_other`, `READY`, `sync: accepted` | **CLI exit 1**（检出 `base_profile.mount.mount_revision='new' != 'rev_other'` 安装版本冲突） | `run_camera_calibration._check_base_profile_known_mount` |
| **`metadata_only`** | `changed`, `READY` | **CLI exit 1**（检出 `envelope_sha256` 覆盖 `{provenance, samples}` 校验失败） | `hand_eye_solver.compute_envelope_payload_sha256` + `load_samples_json` |
| **`serial_only`** | `bound` | **`missing_current_mount_info`**（当前 `mount_id`/`mount_revision` 未知，禁止仅凭序列号宣称 `bound`） | `profile_io.import_extrinsic_from_workbench` |
| **`negative_error`** | `RGB-D ready: True, sync: accepted` | **rejected**（`extrinsics.rmse_mm 必须为非负数 (>= 0)，当前为 -1.0`） | `profile_io.require_non_negative_float` + `validate` |
| **`large_error`** | `RGB-D ready: False, sync: accepted` | **rejected**（`sync_profile_to_workbench` 默认启用 `max_rmse_mm=10.0`，独立于深度要求） | `profile_io.sync_profile_to_workbench` |

---

## 二、人工核验与内部校验和说明

1. **人工核验路径**：`load_and_verify_manual_attestation` 现同步计算并返回核验记录文件自身字节摘要 `attestation_file_sha256`，随 `attestation_ref` 一并落盘至 `extrinsics.attestation_sha256` 并在重读准入与写回时强制核验。
2. **封包三类摘要语义清晰分离**：
   - `samples_file_sha256`：整份样本文件原始字节 SHA-256；
   - `samples_sha256`：仅样本数组规范化 JSON SHA-256；
   - `envelope_sha256`：覆盖规范化 `{"provenance": ..., "samples": ...}` 的内部完整性校验和（用于检出意外修改元信息或样本，不作为外部密码学来源证明）。
3. **子进程 UTF-8 编码统一**：`tests/test_m1_camera_and_calib.py` 统一通过 `_run_cli` 显式传 `encoding="utf-8", errors="replace"` 与 `PYTHONIOENCODING=utf-8`，在默认环境与强制 `PYTHONIOENCODING=utf-8` 环境下均 100% 无警告通过。

---

## 三、可复现验收命令与实测结果（2026-12-16）

在 `C:\Robotic\projects\auto_real2sim\01_camera_calibration` 目录下运行：

```powershell
# 1. 默认环境全量单元测试
C:\AGY\Miniconda3\envs\msdk\python.exe -B -m unittest discover -s tests -v
# -> Ran 11 tests in 4.025s — OK

# 2. 强制 UTF-8 环境全量单元测试
$env:PYTHONIOENCODING='utf-8'; C:\AGY\Miniconda3\envs\msdk\python.exe -B -m unittest discover -s tests -v
# -> Ran 11 tests in 3.907s — OK

# 3. 评审诊断脚本
C:\AGY\Miniconda3\envs\msdk\python.exe -B ..\docs\m1_2_review_probe.py
# -> 8 项负例全部 rejected / CLI exit 1 / missing_current_mount_info；matched 正例 RGB-D ready: True, sync: accepted
```
