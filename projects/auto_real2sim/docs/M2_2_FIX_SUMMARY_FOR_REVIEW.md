# auto_real2sim · M2.2 离线整改汇总（供 GPT 契约 2 v1.0 冻结复审）

日期：2026-12-16 ｜ 适用环境：`msdk`（Python 3.11.18, MuJoCo 4.1.0, OpenCV 5.1.0, NumPy 2.4.6）
对应复审意见：`docs/M2_1_ENGINEERING_REVIEW.md`（未修改任何复审探针脚本或共享安全配置；真机执行入口 `--execute` 与 `StudioRealRobotMotionAdapter(allow_real_robot=False)` 保持硬锁止）

---

## 1. 复审三项阻断问题整改清单

### 1.1 可信输入绑定与过渡段校验加固（对应复审 §1）

修改文件：`02_safe_auto_capture/capture_core/manifest_io.py`、`scripts/run_safe_capture_dry_run.py`

1. **第 1 层内部强自洽（`CaptureManifest.validate`，针对 `plan_executable=True`）**：
   - **必含溯源绑定（拦截 `no_bindings`）**：强制 `provenance_bindings` 包含非空 `planning_config_path` + 64 位 `planning_config_sha256`、`mjcf_path` + 64 位 `mjcf_sha256`、`gripper_state`、`interpolation_spec`、`tool_versions`（含 `python`、`mujoco`、`opencv`、`numpy`）。失败归档清单（`plan_executable=False`）仍可保留部分诊断信息。
   - **强制 6 轴起止关节与往返闭环（拦截 `no_endpoints`）**：每段 `transitions[i]` 无条件要求存在 6 维有限 `q_start_deg` 与 `q_end_deg`，逐段校验段间连续性、与对应 `viewpoints[vid].joints_deg` 一致，以及首段起点与末段终点停泊闭合。
   - **强制全样本校验（拦截 `unchecked`）**：要求 `samples_checked`、`samples_planned` 为严格正整数且 `samples_checked >= samples_planned`，同时校验 `sampling_step_deg <= 2.0°` 及 `max_actual_sample_step_deg <= min(sampling_step_deg, 2.0°) + 1e-2`。
   - **强制几何正间隙阈值与重算核对（拦截 `negative_gap`）**：逐段校验 `min_table_geom_dist_mm >= table_contact_margin_mm (2.0 mm)` 与 `min_self_geom_dist_mm >= self_contact_margin_mm (1.0 mm)`，并对全程最小值重算与 `planning_summary` 交叉比对。
   - **强制非空命令路点校验（拦截 `no_waypoints`）**：要求 `command_waypoints_deg` 非空且数量等于 `command_waypoints_count`，沿 `[q_start_deg, *command_waypoints_deg]` 逐相邻路点检查步长 `<= max_single_step_deg + 1e-2`，末路点与 `q_end_deg` 误差 `<= 1e-2`。
2. **第 2 / 3 层可信输入与权威限位绑定（`verify_manifest_trusted_bindings` / `validate_manifest_for_execution`）**：
   - **相机配置**：重算 `camera_profile.yaml` 原始字节 SHA-256（拦截 `stale_profile`），复用 M1 `require_profile_ready_for_capture(..., require_depth=True)` 并核对 `mount_mode == "eye_in_hand"` 且 `parent_frame == "link6"`。
   - **规划配置与官方 MJCF**：始终重算 `planning_config_path` 原始字节 SHA-256（拦截 `stale_config`）与官方 `Alicia_M_v1_2_follower.xml` 路径和 SHA-256（拦截 `stale_mjcf` 与路径替换），支持显式传入 `trusted_config_path` / `trusted_mjcf_path`。
   - **权威 `safety_limits.yaml` 与停泊校验（拦截 `wrong_park` 及双端同步偏移）**：重算权威限位字节 SHA-256，校验首段 `q_start_deg` 与末段 `q_end_deg` **双端**与权威 `safe_park_joints_deg` 一致（误差 `<= 1e-2`），并校验所有已接受视角与命令路点位于权威软限位内、`max_single_step_deg` 与 `speed_param` 不超权威上限。
   - **权限边界声明**：`validate_manifest_for_execution` 返回 `(True, [])` 仅证明离线计划与可信绑定自洽，不授予真机运动执行权。

### 1.2 M3 实采帧角色统一与真实格式准入（对应复审 §2）

修改文件：`02_safe_auto_capture/capture_core/manifest_io.py`、`capture_core/__init__.py`

1. **契约 2 v1.0 统一帧角色与字段命名**：
   - 发现阶段回放帧：`REPLAY_FRAME_ROLE = "table_discovery_replay"`（绝不计作重建帧）
   - 真实巡拍帧：`CAPTURE_FRAME_ROLE = "capture_frame"`（统一标准名，非标准 `capture` 被拒绝）
   - 合成开发帧：`SYNTHETIC_CAPTURE_FRAME_ROLE = "synthetic_capture_frame"`（仅用于独立合成验证入口）
   - 溯源与版本字段统一为 `provenance_bindings`（含 `tool_versions: {auto_real2sim, python, mujoco, opencv, numpy}`）；不再使用旧文档中的 `assets_and_tool_versions`。
   - 时间域映射在 `time_base.time_base_map` 中显式声明（`unix_epoch_s -> unix_seconds`、`monotonic_s -> perf_counter_seconds`）。
2. **真实重建准入（`validate_manifest_for_reconstruction`）**：
   - 强制拒绝 `manifest.dry_run=True`；
   - 要求通过第 2 层可信绑定且 `plan_executable=True`；
   - 仅统计 `role == "capture_frame"`；逐帧校验：`frame_id` 非空唯一、`view_id` 属于已接受视角集合、`camera_serial` 匹配绑定相机快照、`T_base_cam_cv_measured_interp` 通过 4×4 SE(3) 校验、`exposure_us`（及可选 `exposure_interval_s`）合法、`time_base` 在 `time_base_map` 中声明且同步偏差 `<= max_timestamp_skew_ms`、`depth_unit == "meters"`、`depth_aligned_to == "color"`；
   - **路径约束 + 真实格式解码**：相对路径经 `resolve()` 后强制校验 `is_relative_to(base_dir)`（拦截 `../` 目录穿越），核验字节 SHA-256 后真实解码 RGB（`cv2.imdecode` 为 3 通道 `uint8` 且分辨率匹配内参 `width x height`）与深度（`np.load(..., allow_pickle=False)` 为 2D 浮点数组、尺寸匹配内参、无 `Inf`/负值且存在 `valid_range_m` 内有效像素）。
3. **独立合成数据重建入口（`validate_manifest_for_synthetic_reconstruction`）**：
   - 强制要求 `dry_run=True` 且 `role == "synthetic_capture_frame"`，复用同一套格式解码与几何校验，用于 M3 离线合成开发，与真实实采入口完全隔离。

### 1.3 S 曲线自适应采样加密与速度字段去歧义（对应复审 §3）

修改文件：`02_safe_auto_capture/capture_core/motion_backend.py`、`capture_core/mujoco_dry_run.py`、`configs/default_safe_capture.yaml`

1. **自适应二分采样（`StudioSCurveDryRunBackend.plan_segment`）**：
   - 轨迹基于 `[q_start_deg, *command_waypoints_deg]` 构造 `MultiAxisSCurveTrajectory`（与 `RealRobotController.stream_joint_path` 完全同源，`sum time difference == 0.0`）；
   - 将精确起点 `q_start` 与终点 `q_end` 纳入采样序列，对任意相邻间隔 `max(|Δq_deg|) > eff_sample_step` 的时间区间执行自适应二分加密，直至**全段每一对相邻点**（含首尾点）严格满足 `<= eff_sample_step <= 2.0°`；
   - 在每段过渡记录及 `planning_summary` 中落盘实测 `max_actual_sample_step_deg`。
2. **控制参数与物理速度拆分**：
   - 配置键与摘要字段移除易误读的 `max_auto_speed_deg_s` / `capped_auto_speed_deg_s`，拆分为：
     - `capped_auto_speed_param: 18.0`（上位机速度控制参数）
     - `capped_auto_v_max_rad_s: 0.45`（经 `user_speed_to_rad_s` 换算的最大角速度，rad/s）
     - `capped_auto_v_max_deg_s: 25.78`（对应物理角速度，deg/s）
   - `interpolation_spec` 明确区分 `controller_tick_hz: 100`（真机控制器流控节拍）与 `interpolation_model: "studio_7seg_scurve_adaptive_offline"` / `offline_sampling_policy: "adaptive_joint_step_bisection"`（离线碰撞预检采样策略）。

---

## 2. 上位机复用架构边界确认

- **仅复用运动控制数学与未来受控执行底座**：
  - 离线预演：`studio.core.smooth_motion`（纯数学 7 段 S 曲线，零 Qt、零串口）；
  - 未来真机槽：`StudioRealRobotMotionAdapter`（零 Qt/UI 封装 `RealRobotController`，`allow_real_robot=False` 硬锁止，需独立真机准入评审通过后解锁）；
- **其余能力完全独立**：多相机抽象、标定、桌面发现、视角规划、契约 2 校验以及后续 M3 3D 建模与 M4 自动标注均独立于 `apps/studio/`。

---

## 3. 复验结果汇总（`msdk` 环境，在 `02_safe_auto_capture` 下执行）

已使用 M2.2 代码重新生成两套离线交付清单：
- `workspace_runs/m2_verify_orbit3d/capture_manifest.json`
- `workspace_runs/m2_verify_recognition/capture_manifest.json`

### 3.1 单元测试（8/8 全部通过，15.059 s）

新增 M2.2 回归断言覆盖：
- `test_m22_execution_validation_all_8_mutations_and_both_park_shift`：覆盖 `stale_profile`、`stale_config`、`stale_mjcf`、`no_bindings`、`no_endpoints`、`unchecked`、`negative_gap`、`no_waypoints`、`wrong_park` 与双端同步偏移 `wrong_park_both_ends` 共 10 项执行校验负例；
- `test_m22_real_format_frame_positive_and_single_mutations`：构造真实 640×480 uint8 PNG + float32 `.npy` 离线帧正例通过验证，独立合成入口正反隔离通过，以及 13 项单点变异负例（`dry_run_true`、`duplicate_frame_id`、`wrong_role_capture`、`wrong_camera_serial`、`missing_view_id`、`bad_pose_1x1`、`bad_rgb_bytes`、`bad_depth_bytes`、`uint16_depth`、`wrong_rgb_size`、`path_traversal`、`bad_exposure`、`bad_time_base`）全部拒止；
- `test_m22_scurve_adaptive_sampling_across_full_speed_range`：覆盖 `speed = 5 / 18 / 35 / 50` 全速度边界及大跨度/短跨度过渡，含首尾点的每一步相邻关节差严格 `<= 2.0°` 且轨迹时长零偏差。

### 3.2 `..\docs\m2_offline_review_probe.py` 实测输出

| 指标 | `orbit_3d` | `recognition` |
|---|---:|---:|
| 通过视角 | 11/18 | 12/16 |
| 拒绝分布 | `IK_UNREACHABLE: 2, GRIPPER_OCCLUSION: 3, SELF_COLLISION: 2` | `GRIPPER_OCCLUSION: 4` |
| 过渡段数（含停泊往返） | 12 | 13 |
| 最小桌距 / 最小自碰距 | `88.016 mm` / `6.471 mm` | `90.763 mm` / `6.535 mm` |
| 实测最大相邻采样步长（speed=18） | `1.2887°` | `1.2858°` |
| 速度字段 | `param=18.0, v_max=0.45 rad/s (25.78°/s)` | `param=18.0, v_max=0.45 rad/s (25.78°/s)` |
| S 曲线估时 | `27.18 s` | `22.87 s` |
| 与交付清单一致性 | `old_summary_equal=True`, `views/transitions=True/True` | `old_summary_equal=True`, `views/transitions=True/True` |
| 结构反例 / 桌面 / 非权威限位 | 7 项结构层拒止、`stale_hash` 第 2/3 层拒止、`outside=False`、`slope=True (5.0°, +17.5mm)`、`alternate config rejected` | 同左 |

### 3.3 `..\docs\m2_1_review_probe.py` 实测输出

- **执行校验（`planning`）**：
  - `original`: `(True, [])`
  - `stale_profile`: `False`
  - `stale_config`: `False`
  - `no_bindings`: `False`
  - `no_endpoints`: `False`
  - `unchecked`: `False`
  - `negative_gap`: `False`
  - `no_waypoints`: `False`
  - `wrong_park`: `False`
- **重建准入（`fusion`）**：
  - `replay only`: `False`
  - `invalid capture_frame`: `(False, [...])` — 按标准角色 `capture_frame` 进入逐帧审查，全部检出 `dry_run=True`、重复 `frame_id`、无效 `view_id`、错误 `camera_serial`、非法 1×1 `T_base_cam_cv_measured_interp`、非法 RGB 与非 `.npy` 深度字节；
  - `invalid capture`: `(False, [...])` — 检出 `dry_run=True` 且非标准角色 `'capture'` 导致有效 `role='capture_frame'` 为 0。
- **S 曲线全速度采样（`segments`）**：
  - `orbit_3d speed=18`: `max actual step = 1.2887°`, `legs >2 deg = 0`, `sum time difference = 0.0`
  - `orbit_3d speed=50`: `max actual step = 1.8705°`, `legs >2 deg = 0`, `sum time difference = 0.0`
  - `recognition speed=18`: `max actual step = 1.2858°`, `legs >2 deg = 0`, `sum time difference = 0.0`
  - `recognition speed=50`: `max actual step = 1.9487°`, `legs >2 deg = 0`, `sum time difference = 0.0`

---

## 4. 复验命令（在 `C:\Robotic\projects\auto_real2sim\02_safe_auto_capture` 下运行）

```powershell
$py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'
& $py -B -m unittest discover -s tests -v
& $py -B ..\docs\m2_offline_review_probe.py
& $py -B ..\docs\m2_1_review_probe.py
```

建议本轮复审签收 **契约 2 (`capture_manifest.json` v1.0) 离线冻结**，随后继续使用独立合成入口（`validate_manifest_for_synthetic_reconstruction`）推进 M3 离线开发，并保持真机入口锁止直至单独真机准入评审。
