# `auto_real2sim` · M1.1 评审闭环报告（逐条响应 `M1_ENGINEERING_REVIEW.md`）

> **日期**：2026-12-16  
> **验收结论**：评审 `M1_ENGINEERING_REVIEW.md` 第 1~4 节全部缺陷与建议均已代码落地并通过本机 `msdk` 全量回归（**12/12 单元测试 PASS** + 真机 D405 / UVC / COM9 实跑验证）。建议评审确认后**冻结契约 1 (`camera_profile.yaml` v1.1)** 并推进 M2（离线 RGB-D 回放 + 16~24 视角 MuJoCo dry-run）。

---

## 一、逐条缺陷闭环对照表

| 评审条目 | 修订内容与落点 | 验证证据 |
| :--- | :--- | :--- |
| **§1.1 未知版本/缺失版本** | `calibration/profile_io.py`：`SCHEMA_VERSION="1.1"`，仅接受 `{"1.0", "1.1"}`；未知版本（如 `"99"`）与缺失 `schema_version` 一律在 `from_dict` 拒绝；历史无版本文件须显式调用 `migrate_legacy_profile_dict()`。 | `test_reject_invalid_schema_nan_fake_bool_and_frame_conflicts` PASS |
| **§1.2 NaN/Inf 有限性校验** | `cameras/base.py` 新增 `require_finite_float` / `require_strict_int` / `require_strict_bool`，在类型转换前校验 `fx/fy/cx/cy/coeffs` 及所有标定误差字段。 | `fx=NaN / fy=Inf / cx=NaN / coeffs[1]=NaN` 均抛 `ValueError` |
| **§1.3 构型/父系/矩阵键冲突** | `ExtrinsicCalibration.from_dict()` 与 `validate()` 强制 `eye_in_hand → link6`、`eye_to_hand → base_link`，禁止冲突矩阵键（如 `eye_in_hand` 下出现 `T_base_cam_cv`）；v1.1 仅存唯一权威 `T_parent_cam_cv`，提供 `cv_to_mujoco_cam_transform()` 在加载端转换轴向。 | `test_reject_invalid_schema_nan_fake_bool_and_frame_conflicts` + `test_m2_capture_readiness_gate_and_mujoco_axis_conversion` PASS |
| **§1.4 字符串 `"false"` 伪布尔** | `intrinsics.calibrated` 与 `extrinsics.calibrated` 均强校验 `isinstance(v, bool)`；缺失时默认 `False`（绝不认定已标定）。 | `"false"` 抛 `ValueError`，缺失默认 `False` |
| **§1.5 归档 vs M2 巡拍准入分离** | 新增 `validate_profile_for_capture()` / `require_profile_ready_for_capture()` 与 `compute_profile_sha256()`；v1.1 显式记录 `mount / stream / depth`（含 `unit="meters"`、`already_scaled_to_meters=true`、`aligned_to="color"`、`valid_range_m` 及来源）。离线占位内参允许归档，但加载运动模块前硬拦截。 | `m1_1_verify_handeye` → **BLOCKED**；合并真实内参与设备绑定后的 `m1_1_verify_ready` → **READY** |
| **§2.1 设备身份绑定防错机** | `import_extrinsic_from_workbench()` 强制核验 `serial_number + mount_id + mount_revision`；旧 `workbench_sim2real.yaml` 无绑定时返回 `unbound_legacy_record`（仅做体检不自动继承）。 | 真机 `m1_1_verify_health` 准确返回 `unbound_legacy_record`；单测覆盖双机换序、同型号换机、同机重装 |
| **§2.2 Windows UVC 真实身份与去重** | 新增 `cameras/win_device_identity.py`（纯标准库 `setupapi.dll + winreg`，< 5 ms），关联 `DevicePath`、`ContainerID`、`VID/PID`、`FriendlyName`；同容器端点、`VID=8086` 提示、未验证身份一律保留诊断记录但 `auto_select_allowed=False`。 | 真机查明本机 `uvc:1` 为 `Integrated Webcam (VID=1BCF/PID=2A02, unique)`，与 D405 (`VID=8086/PID=0B5B`) 彻底区分；单测覆盖全部 4 类去重状态 |
| **§2.3 Workbench 字段级合并与原子恢复** | `sync_profile_to_workbench()` 写回前核验 `serial_number`（防错机覆盖），对 `wrist_camera` 与 `external_cameras.<key>` 按字段合并保留未知自定义字段，并通过同目录临时文件 `fsync + os.replace` 原子落盘；明确注释不保留、兼容仅限已测试字段。 | 单测覆盖未知字段往返、错机拒绝覆盖、模拟 `os.replace` 异常原文件零损坏且无残留 `.tmp` |
| **§3 手眼四角联合误差 + 未舍入排序 + LOO** | `calibration/hand_eye_solver.py` 保留旧原点离散度作回归，新增实际 ChArUco 图案外四角（`5×7×30mm → 150×210 mm`）联合闭环 RMSE，严格按**未舍入浮点**排序，并新增留一姿态交叉验证（LOO）记录 `loo_corner_rmse_mm`、`loo_worst_pose_index`、`loo_worst_pose_rmse_mm`、`loo_solve_failures`。 | `hand_eye_samples.json` 实算：HORAUD `Corner=4.30mm / Origin=4.03mm / LOO=5.50mm`（最差姿态 `#4: 8.95mm`，`failures=0`）；合成 Eye-in-Hand & Eye-to-Hand 均 `< 0.05mm` |
| **§4 畸变模型校验 + D405 反投影回归** | `CameraIntrinsics.to_dist_coeffs()` 显式校验 `distortion_model` 白名单，拒绝未知/鱼眼模型（`kannala_brandt4 / equidistant / ftheta`）；单测纳入 `pyrealsense2 2.59.2` vs `OpenCV 5.1.0` `33×25` 网格 `Z=320 mm` 反投影回归。 | `test_unknown_distortion_model_rejected` + `test_d405_realsense_vs_opencv_deprojection_regression` PASS |

---

## 二、本机 `msdk` 实测命令与结果摘要

1. **全量单元测试（在 `01_camera_calibration` 目录）**：
   - `python -B -m unittest discover -s tests -v` → **12/12 OK (0.369 s)**
2. **真机只读硬件体检**：
   - `check_hardware_health.py --include-mock --run-id m1_1_verify_health`
   - `realsense:261922276712 (RealSense D405)`：`VID=8086/PID=0B5B`，`29.98 FPS`，`Drop=0.0%`，`DepthValid=56.2%`（中心 `320.1 mm`）；因旧 `workbench_sim2real.yaml` 无序列号/安装版本绑定，准确标记 `unbound_legacy_record` 且 `M2 巡拍准入 = BLOCKED`。
   - `uvc:1 (Integrated Webcam)`：`VID=1BCF/PID=2A02`，`unique`，`30.04 FPS`，`Drop=0.0%`，单目降级正常。
   - 串口只读：`COM9` 在线（全程零上使能、零运动）。
3. **离线手眼复算 vs 完整绑定配置对比**：
   - 无 `--base-profile`（`m1_1_verify_handeye`）：输出可归档 `camera_profile.yaml` (v1.1)，`M2 巡拍准入 = BLOCKED`（占位内参被拦截）。
   - 合并真机体检配置 + 显式安装标识（`m1_1_verify_ready`）：输出 `camera_profile.yaml` (v1.1，`sha256=c9ebedda740c6b63...`)，`M2 巡拍准入 = READY`。

---

## 三、下一步（待复审确认契约 1 v1.1 冻结）

确认上述 M1.1 闭环无遗漏后，即严格按 `M1_ENGINEERING_REVIEW.md` §5 顺序启动 **M2（Phase 2）**：
1. 离线回放 RGB-D 与位姿链路验证（坐标链 + 桌面 RANSAC 拟合 + 缺深度/时间错配/无可靠平面拒止）；
2. 16~24 候选视角默认 `--dry-run`（读取主仓唯一 `hardware/configs/safety_limits.yaml` + MuJoCo 全轨迹与视角间过渡碰撞预演 + 保存每视角拒绝原因）；
3. 离线全部通过后单独做真机准入评审。
