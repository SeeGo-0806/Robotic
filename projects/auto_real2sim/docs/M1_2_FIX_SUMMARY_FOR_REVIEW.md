# `auto_real2sim` · M1.2 复审闭环报告（逐条关闭 `M1_1_ENGINEERING_REVIEW.md` 全部 P0/P1）

> **日期**：2026-12-16  
> **验收结论**：`M1_1_ENGINEERING_REVIEW.md` 的 **2 项 P0 与 3 项 P1 全部代码落地并补齐定向负例/正例测试**，在 `01_camera_calibration` 下以 `msdk` 运行 `python -B -m unittest discover -s tests -v` **10 组全量测试通过（0 跳过）**。

---

## 一、P0 / P1 逐条修复与测试验收对照

| 级别与问题 | 根因与修复落点 | 定向负例 / 正例验证 |
| :--- | :--- | :--- |
| **P0-1 · 写回可将新矩阵留在旧设备名下** | `calibration/profile_io.py` (`sync_profile_to_workbench` + `_check_extrinsic_identity_and_quality` + `_verify_target_record_identity`) 与 `scripts/run_camera_calibration.py`：<br>1. 写回函数独立核验外参来源、质量字段及 `camera / extrinsics / mount / 目标记录` 四处身份三元组（`serial_number + mount_id + mount_revision`），缺失或冲突一律拒写且目标逐字节不变；<br>2. 即使显式 `allow_replace_identity=True` 亦须提供完整新身份，并先清理旧标定指标（`_WORKBENCH_CALIB_METRIC_KEYS`）再写入，同时保留无关自定义字段；<br>3. 腕部与外置相机均覆盖，且独立于任务是否需要深度；CLI 写回失败返回非零退出码 (`3`)。 | `test_p0_1_sync_workbench_prevents_matrix_under_old_identity` 精确复现评审构造（`OTHER/OLD/OLD` + `T=[]`）：无绑定 profile 无论是否开换机均拒写且逐字节不变；CLI `--sync-workbench` 非零退出；显式换机清理旧 `calibration_loo_corner_rmse_mm` 并保留自定义字段；单目外置相机可正常同步。 |
| **P0-2 · 离线样本可被绑定到任意基准相机** | `calibration/hand_eye_solver.py`（新增 `SAMPLES_SCHEMA_VERSION="2.0"`、`HandEyeSamplesProvenance`、`compute_samples_payload_sha256`、`load_and_verify_manual_attestation`）与 `scripts/run_camera_calibration.py`：<br>1. 新采样支持 V2 溯源封包（设备、安装位、版本、构型、`intrinsics_sha256` + `samples_sha256` 防篡改校验）；<br>2. 历史裸列表样本（如旧 `hand_eye_samples.json`）仅允许离线归档（`binding_status='unbound_legacy_samples'`、`extrinsics.source='legacy_unverified_samples'`），**绝不**将 `--base-profile` 序列号或命令行参数伪装为已绑定；<br>3. 恢复历史绑定须提供独立可追溯的 `--attestation-file`（核验原始样本文件字节 `samples_file_sha256` + `intrinsics_sha256` + `camera_serial` + 审计人/时间/说明）。 | `test_p0_2_offline_samples_provenance_and_attestation` 精确复现评审构造（`OTHER` 基准 + 旧 `hand_eye_samples.json` + CLI 安装参数）→ 实测 `unbound_legacy_samples`、`RGB-D=BLOCKED`、`Mono=BLOCKED`；合成 V2 溯源样本正例 → `READY`；V2 错配 `OTHER` 基准与位姿篡改均拒止；人工核验文件匹配 → `READY`，篡改哈希 → 拒止。 |
| **P1-1 · 读取器替缺失字段生成可通过准入的默认值** | `calibration/profile_io.py` + 两个 CLI：<br>1. 移除 `CameraProfile.__post_init__` 对 `mount/stream/depth` 的自动补全，拆分 `CameraProfile.create(...)` 与 `CameraProfile.from_dict(...)`；反序列化缺失节保持 `None`（禁止准入），类型错误（如 `depth="bad"`）直接抛 `ValueError`；<br>2. 补齐 `stream.fps > 0`、`mount` 与 `extrinsics` 字段互验、`binding_status` 白名单、RealSense 非空序列号、安装位/版本非空、以及按标定来源声明的必需质量字段非空检查；<br>3. 两个 CLI 不再由 `depth.available` 反向决定 `require_depth`，固定输出 `RGB-D (require_depth=True)` 与 `Mono (require_depth=False)` 两组判定（支持 `--task-mode rgbd\|mono`）。 | `test_p1_1_deserialization_and_full_readiness_table` 逐行复现评审 8 项单点变异（`mount_revision="other"`、`binding_status="unbound"`、空 `camera.serial`、空 `mount_id/revision`、`null` 与 `"bad"`、`fps=-1`、双 RMSE `null`、`depth.available=false`）100% 按预期拦截/区分。 |
| **P1-2 · UVC 身份依赖 SetupAPI 索引排列** | `cameras/win_device_identity.py`（新增纯 `ctypes` DirectShow `ICreateDevEnum` 枚举 `enumerate_directshow_video_devices()`）与 `cameras/uvc_adapter.py`：<br>1. 彻底废除 SetupAPI 列表索引盲配，仅在 `cv2.CAP_DSHOW` 后端使用同源 DirectShow `dshow_index → DevicePath → ContainerID` 映射；<br>2. 探测/打开前后双快照比对防重新插拔漂移；切换非 `CAP_DSHOW` 后端、缺少 `DevicePath` 或快照变化时保留诊断并强制 `identity_verified=False`、`auto_select_allowed=False`。 | `test_p1_2_uvc_dshow_backend_mapping_reversed_failed_backend_replug` 覆盖同数反序、首索引打开失败不移位、切换 `CAP_ANY` 后端、探测期间热插拔全部 4 场景；本机实测 `uvc:1` 通过 `directshow_icreatedevenum` 识别为 `Integrated Webcam (VID=1BCF/PID=2A02, unique)`。 |
| **P1-3 · SHA-256 输入语义歧义** | `calibration/profile_io.py` 拆分为两个显式函数：<br>- `compute_profile_file_sha256(path)`（原始快照文件字节，供 `capture_manifest` 固定使用）<br>- `compute_profile_semantic_sha256(profile)`（排序 JSON 语义摘要） | `test_p1_3_sha256_file_vs_semantic_consistency` 验证写出/重读语义一致、追加注释使文件字节摘要失配而语义摘要不变、修改字段两者均失配。 |

---

## 二、本机 `msdk` 实测汇总

1. **全量单元测试**：
   ```
   cd C:\Robotic\projects\auto_real2sim\01_camera_calibration
   C:\AGY\Miniconda3\envs\msdk\python.exe -B -m unittest discover -s tests -v
   ```
   → **Ran 10 tests in 4.372s — OK（0 skipped, 0 failures）**
2. **离线历史样本复算 CLI（`m1_2_verify_handeye`）**：
   - `provenance=LEGACY_UNBOUND`，HORAUD `Corner=4.30 mm / Origin=4.03 mm / LOO=5.50 mm`（最差 `#4: 8.95 mm`，失败 `0`）；
   - 输出 `file_sha256=31ce887183728589... | semantic_sha256=60d4d5485b2b84cd...`；
   - `M2 准入判定: RGB-D=BLOCKED | Mono=BLOCKED`（明确列出 8 条阻断原因，且未触碰 `workbench_sim2real.yaml`）。
3. **本机体检 CLI（`m1_2_verify_health`）**：
   - `uvc:1 (Integrated Webcam)`：`VID=1BCF/PID=2A02`，`unique (directshow_icreatedevenum)`，`30.1 FPS`，`RGB-D=BLOCKED | Mono=BLOCKED`；
   - `realsense:261922276712`：实跑期间设备正被外部进程占用，优雅报 `Device or resource busy` 无崩溃（后续真机实测前关闭占用进程即可复测）。

---

## 三、待复审确认项

请评审确认以上 2 项 P0 与 3 项 P1 均已闭环；若通过，即可正式**冻结契约 1 (`camera_profile.yaml` v1.1)**，并按原定路线进入 **M2 离线阶段（RGB-D + 位姿回放坐标链/桌面拟合 + 16~24 视角 MuJoCo dry-run 碰撞预演）**。
