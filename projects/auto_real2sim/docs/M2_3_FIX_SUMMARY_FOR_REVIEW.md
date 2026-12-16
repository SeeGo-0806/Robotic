# auto_real2sim · M2.3 校验器补修汇总（供 GPT 最终签收）

日期：2026-12-16 ｜ 环境：`msdk`（Python 3.11.18, MuJoCo 4.1.0, OpenCV 5.1.0, NumPy 2.4.6）
对应复审意见：`docs/M2_2_ENGINEERING_REVIEW.md`
范围说明：本轮仅加固契约 2 读取与判定层（`capture_core/manifest_io.py`）并补充回归单测；**未改动**已冻结的 `capture_manifest.json` v1.0 字段/单位/角色、两份交付清单（`m2_verify_orbit3d` / `m2_verify_recognition`）、共享安全配置及任何复审探针脚本；真机入口继续保持硬锁止。

---

## 1. 复审两项剩余问题整改

### 1.1 共用可信输入层派生并强制策略阈值（对应复审 §2）

修改位置：`02_safe_auto_capture/capture_core/manifest_io.py`（`_load_trusted_planning_policy`、`_verify_trusted_bindings_impl`、`_validate_reconstruction_frames`）

- 在共用可信输入层核验 `planning_config_path` 原始字节 SHA-256 后，直接从已核验 YAML 快照解析权威策略并统一换算为 `ms / mm / deg`（例如 `table_contact_margin_m=0.002 m -> 2.0 mm`、`self_contact_margin_m=0.001 m -> 1.0 mm`、`max_timestamp_skew_ms=50.0 ms`、`transition_step_deg<=2.0°`、`max_auto_speed_param` 与 `safety_limits.yaml` `max_speed` 取更严格上限）。
- **有效策略派生与冲突拒绝**：
  - 时间偏差上限取 `min(可信配置上限, 清单声明上限)`；若清单缺失或声明放宽（如改为 `1500 ms`）直接拒绝，并按有效上限复核 `manifest.frames` 全部帧。
  - 桌距/自碰距下限取 `max(可信配置下限, 清单声明下限)`；若清单缺失或声明放宽（如改为 `0.5 mm`）直接拒绝，并按有效下限复核 `planning_summary` 与全部过渡段。
  - 同步核对 `transition_step_deg`、`max_auto_speed_param` 与模式 `min_accepted_views` 门槛。
- **三入口统一覆盖**：`_verify_trusted_bindings_impl` 返回派生后的 `effective_policy`，同步覆盖 `validate_manifest_for_execution`、`validate_manifest_for_reconstruction` 与 `validate_manifest_for_synthetic_reconstruction`，清单自放宽在三个入口均被拦截。

### 1.2 过渡证据完整性与端点跨度覆盖核验（对应复审 §3）

修改位置：`02_safe_auto_capture/capture_core/manifest_io.py`（`CaptureManifest.validate`）

- **强制字段**：成功计划（`plan_executable=True`）中每段过渡均强制要求非空且有限的 `max_actual_sample_step_deg`（拦截 `missing_step`）与严格为正的 `speed_param`、`v_max_rad_s`、`v_max_deg_s`、`a_max_rad_s2`、`j_max_rad_s3`（拦截 `missing_speed`、`zero_speed`）。
- **速度与插补元信息一致性**：
  - 逐段核验 `v_max_rad_s == user_speed_to_rad_s(speed_param)` 与 `v_max_deg_s == degrees(v_max_rad_s)`；
  - 核验每段 `speed_param`、`v_max_rad_s`、`a_max_rad_s2`、`j_max_rad_s3`、`interpolation_model` 与 `provenance_bindings.interpolation_spec` 及 `planning_summary.capped_auto_speed_param` 一致。
- **端点独立跨度与计数口径核验（拦截 `sample_count`）**：
  - 采样序列 `sample_points_rad` 不含起点、以精确终点结束，因此 `samples_checked` 等于从 `q_start_deg` 到 `q_end_deg` 实际检查的相邻间隔数。
  - 由 `q_start_deg` / `q_end_deg` 独立计算最大轴跨度 `computed_span_deg = max(|q_end - q_start|)`，核对 `max_joint_span_deg`，并强制满足：
    - `samples_checked * min(sampling_step_deg, 2.0°) + 1e-2 >= computed_span_deg`
    - `samples_checked * max_actual_sample_step_deg + 1e-2 >= computed_span_deg`
- **全程最大步长复核**：重算所有过渡段的 `max(max_actual_sample_step_deg)` 并与 `planning_summary.max_actual_sample_step_deg` 交叉比对。

---

## 2. 四项复验结果（`msdk` 环境，在 `02_safe_auto_capture` 下运行）

```powershell
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -m unittest discover -s tests -v
& $py -B ..\docs\m2_offline_review_probe.py
& $py -B ..\docs\m2_1_review_probe.py
& $py -B ..\docs\m2_2_review_probe.py
```

1. **单元测试**：`Ran 9 tests in 10.828s — OK`
   - 新增 `test_m23_trusted_policy_anti_relaxation_and_transition_evidence_completeness`：覆盖 `m2_2_review_probe.py` 全部 8 项变异 + `self_gap_relaxed`、`summary_max_step_mismatch`、`interp_model_mismatch`，并在 `validate_manifest_for_reconstruction` 与 `validate_manifest_for_synthetic_reconstruction` 中同步验证策略自放宽被拒。
2. **`..\docs\m2_offline_review_probe.py`**：退出 0；两套交付清单 `old_summary_equal=True`、`views/transitions=True/True`，全部结构/桌面/非权威限位反例结果不变。
3. **`..\docs\m2_1_review_probe.py`**：退出 0；`original=(True, [])`，8 项执行校验变异全 `False`，`replay only=False`，`invalid capture_frame` 与 `invalid capture` 均按既定约定拒绝，速度 18/50 均无超限（`legs >2 deg = 0`，`sum time difference = 0.0`）。
4. **`..\docs\m2_2_review_probe.py`**：退出 0，全部异常用例已由 `True` 收紧为 `False`：
   - `original`: `True`
   - `missing_step accepted`: `False`
   - `missing_speed accepted`: `False`
   - `zero_speed accepted`: `False`
   - `sample_count accepted`: `False`
   - `late_frame accepted`: `False`
   - `late_frame_relaxed accepted`: `False`
   - `small_gap accepted`: `False`
   - `small_gap_relaxed accepted`: `False`
   - `orbit_3d`: `552` 段次峰值 `1.999108°`（参数 28，段 9），零超限
   - `recognition`: `598` 段次峰值 `1.948712°`（参数 50，段 0），零超限

---

## 3. 下一步边界

- 请求签收 **M2 离线规划与 `capture_manifest.json` v1.0（含 `validate_manifest_for_execution` / `validate_manifest_for_reconstruction` / `validate_manifest_for_synthetic_reconstruction`）完整离线冻结**；
- 后续按独立合成入口（`role="synthetic_capture_frame"` + `validate_manifest_for_synthetic_reconstruction`）推进 **M3 离线 3D 建模（TSDF / Mesh / MuJoCo 资产）**；
- 真机运动与实采准入保持硬锁止，待独立真机准入评审后再解锁。
