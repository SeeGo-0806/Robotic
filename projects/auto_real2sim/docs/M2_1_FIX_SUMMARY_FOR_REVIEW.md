# auto_real2sim · M2.1 离线安全预演与契约 2 闭环修改报告（供 GPT 工程复审）

日期：2026-12-16
范围：逐项关闭 `docs/M2_OFFLINE_ENGINEERING_REVIEW.md` 提出的 §1–§4 全部阻断项与改进建议，并落地「**复用上位机（Studio V4）既有运动控制能力，其余模块与上位机彻底解耦**」的架构设计。

> **范围与真机边界声明（保持未越线）**：
> 1. 本轮仅完成 **M2.1 离线交付与契约 2 治理**；**未连接真实机械臂、未打开串口、未改动 `hardware/configs/safety_limits.yaml` 与 `hardware/calibration/workbench_calibration.yaml`**。
> 2. CLI `--execute` 保持退出码 `4` 硬阻断；`StudioRealRobotMotionAdapter` 默认 `allow_real_robot=False` 硬锁止，真机准入留待独立评审。
> 3. `workspace_runs/m2_verify_orbit3d` 与 `workspace_runs/m2_verify_recognition` 均为离线合成预演产物，仅含 `role="table_discovery_replay"` 发现回放帧，**不含实际巡拍图像**，第 4 层重建校验（`validate_manifest_for_reconstruction`）会明确拒止此类预演清单直接进入 M3 真实融合。

---

## 一、架构说明：解耦复用 Studio V4 运动控制（用户显式架构要求）

用户在评审反馈中明确要求：**自动控制机械臂部分直接复用已验证可用的上位机（`C:\Robotic\apps\studio\`）运动控制，而其余功能（相机标定、桌面发现、视角规划、MuJoCo 碰撞预演、清单契约、后续 Real2Sim 与自动标注）全部与上位机 UI 和业务独立。**

为此在 `02_safe_auto_capture/capture_core/motion_backend.py` 中建立了单向、零 UI 依赖的薄适配层：

| 层级 | 模块 / 类 | 复用来源 | 依赖边界 | 当前状态 |
|---|---|---|---|---|
| 抽象契约 | `BaseMotionBackend`、`PlannedSegment` | `auto_real2sim` 独立定义 | 仅依赖 Python 标准库 + NumPy | 已启用 |
| **M2.1 离线预演后端** | `StudioSCurveDryRunBackend` | **仅导入** `studio.core.smooth_motion` 的纯数学 7 段 S-Curve 轨迹生成器（`MultiAxisSCurveTrajectory`、`user_speed_to_rad_s`） | **零 PyQt / 零 UI / 零串口依赖**；将每段长跨度按 `max_single_step_deg`（默认 20°）拆分为显式子指令序列 `command_waypoints_deg`，并按硬限幅 `sampling_step_deg <= 2.0°` 输出 100 Hz S-Curve 采样点供 MuJoCo 全模型碰撞检查 | **已启用（离线 dry-run 默认）** |
| **未来真机薄桥接槽** | `StudioRealRobotMotionAdapter` | 延迟导入 `studio.drivers.real_robot_worker.RealRobotController`（纯驱动线程，零 Qt 导入），封装 `stream_joint_path(...)`、`get_telemetry()`、`disconnect(park_first=True)` | 仅在通过未来独立真机准入评审、显式传入 `allow_real_robot=True` 与有效 `controller` 实例时才可下发；`auto_real2sim` 绝不侵入或启动 Studio UI | **默认硬锁止（`allow_real_robot=False`）** |

---

## 二、逐项关闭 `M2_OFFLINE_ENGINEERING_REVIEW.md` 审查项对照表

### §1. 保留 5-DoF 光轴 IK，区分三种位姿并校验 FK 实际可见性

| 审查要求 | M2.1 实现位置与闭环证据 |
|---|---|
| 明确区分期望位姿、仿真 FK、曝光时刻实测插值位姿 | `mujoco_dry_run.py` 在视角记录中显式落盘 `T_base_cam_cv_desired`、`T_base_cam_cv_fk`（并保留兼容别名 `T_base_cam_cv`）及 `T_base_link6_fk`；`manifest_io.py` 为真实巡拍帧（`role="capture"`）要求显式 `T_base_cam_cv_measured_interp`（区分离线规划与真机实采）。 |
| 在实际 FK（含滚转与 5 项畸变）下检查目标投影边距、夹爪遮挡与可见面积 | 新增 `evaluate_fk_target_visibility()`（`mujoco_dry_run.py`）：使用实际 `T_base_cam_cv_fk` 与 `camera_profile.intrinsics`（K + 5 项畸变）投影 60 mm 名义目标包围盒与 `left_tip_site` / `right_tip_site`，检查画面边距（`min_border_margin_px`）、目标投影面积比及夹爪指尖前景遮挡。实测成功筛出 `orbit_3d` 中 3 个 `GRIPPER_OCCLUSION` 与 `recognition` 中 4 个 `GRIPPER_OCCLUSION` 视角。 |

### §2. 契约 2 冻结阻断项（8 项反例 + 4 层分离校验 + 溯源绑定）

在 `02_safe_auto_capture/capture_core/manifest_io.py` 实现 4 层分离判定：
1. **Layer 1 — 可归档读取与结构/自洽校验**（`CaptureManifest.from_dict()` / `validate()`）：
   - 保留 `plan_executable=False` 失败诊断清单可读；
   - 递归拒绝任意字段中的 `NaN` / `Inf`；严格校验 64 位小写十六进制 SHA-256；缺失必需列表键不再静默填空 `[]`；
   - 当 `plan_executable=True` 时，强制要求 `table_discovery.ok=True`、`viewpoints` ID 唯一/计数一致/达标且已接受视角均具备有限 SE(3) `T_base_cam_cv_fk` 与 `T_base_link6_fk` 及 6 轴关节、`transitions` 构成 `safe_park_start -> accepted_tour_order -> safe_park_end` 完整连续有向路径且逐段 `safe=True`、回放帧时间戳偏差 `<= max_timestamp_skew_ms`。
2. **Layer 2 — 可信输入绑定校验**（`verify_manifest_trusted_bindings()`）：
   - 对可信运行目录下的 `camera_profile.yaml`、`hardware/configs/safety_limits.yaml`、`Alicia_M_v1_2_follower.xml` 计算实际文件字节 SHA-256 并比对，同时逐视角复算 `T_base_link6_fk @ T_link6_cam_cv == T_base_cam_cv_fk`（容差 `1e-4`）。
3. **Layer 3 — 规划可执行准入**（`validate_manifest_for_execution()`）：
   - 必须同时通过 Layer 1 + Layer 2 + `plan_executable=True`；**不再仅凭单个布尔字段授权执行**。
4. **Layer 4 — M3/M4 真实数据重建准入**（`validate_manifest_for_reconstruction()`）：
   - 明确排除 `role="table_discovery_replay"` 发现回放帧；要求真实 `role="capture"` 帧具备相对路径（防越界）、文件存在且 SHA-256 匹配、分辨率、公制对齐深度单位与对齐目标、曝光区间与单位、时间域映射与误差、`joint_positions_measured_deg`、插值依据与有限 SE(3) `T_base_cam_cv_measured_interp`。

**复审 8 项反例实测闭环结果**：

| # | 变更项 | Layer 1 (`from_dict`) | Layer 2/3 (`verify_manifest_trusted_bindings` / `for_execution`) | 对应单测 |
|---|---|---|---|---|
| 1 | 安全摘要换为 64 个 `'g'` (`bad_hash`) | **拒绝 (`ValueError`)** | — | `test_manifest_8_negative_mutations_and_4_layer_separation` |
| 2 | 相机摘要换为 64 个 `'0'` (`stale_hash`) | 结构合法（64 位十六进制） | **拒绝（SHA-256 失配）** | 同上（直接断言 Layer 2/3 拒绝） |
| 3 | 清空过渡段 (`no_path`) | **拒绝 (`ValueError`)** | — | 同上 |
| 4 | 首段 `safe` 改为 `false` (`unsafe_leg`) | **拒绝 (`ValueError`)** | — | 同上 |
| 5 | 删除已接受视角 `T_base_cam_cv_fk` (`no_fk`) | **拒绝 (`ValueError`)** | — | 同上 |
| 6 | 回放帧机械臂时间 +1 s (`bad_time`) | **拒绝 (`ValueError`)** | — | 同上 |
| 7 | 清空视角 (`no_views`) | **拒绝 (`ValueError`)** | — | 同上 |
| 8 | `table_discovery.ok` 改为 `false` (`bad_table`) | **拒绝 (`ValueError`)** | — | 同上 |
| + | `z_table_m = NaN` / 缺必需列表键 | **拒绝 (`ValueError`)** | — | 同上 |

**新增溯源绑定字段**（`provenance_bindings`）：`tool_version`、`mujoco_version`、`planning_config_path/sha256`、`sync_policy`、`mjcf_path/sha256`、`gripper_state`、`interpolation_spec`（后端名、来源模块、S-Curve 速度/加减速/加加速度上限、单步限幅、有效采样步长）。

### §3. 几何与碰撞预演阻断项

| 阻断项 | M2.1 修复详情 | 验证结果 |
|---|---|---|
| **桌面范围空交集 & 目标越界** | `table_discovery.py` 严格校验围栏交集非空且至少保留 40 mm 有效宽度（`dx >= 0.04 m, dy >= 0.04 m`），否则返回 `ok=False`；新增 `check_target_inside_safe_bounds()`，`run_safe_capture_dry_run.py` 在桌面失败或目标中心越出 `safe_work_bounds_xy` 时立即中止规划并输出诊断清单。 | `m2_offline_review_probe.py`：`outside` → `ok=False`；单测断言 `outside` 与越界目标均被拒。 |
| **倾斜桌面完整平面建模** | `table_discovery.py` 输出完整平面参数 `plane_point_m`、`plane_normal`、`plane_d`、`table_z_min_in_bounds_m`、`table_z_max_in_bounds_m`；`build_m2_collision_model()` 将实体桌面 `workbench_table` 严格旋转对齐至 `plane_normal` 并锚定至真实平面方程（不再使用水平中位盒）；CLI 全程传递完整平面方程。 | `slope`（5°、宽 0.4 m）高边比中位高 `17.50 mm`；单测在高边（`+X=0.42 m`）验证倾斜 MuJoCo 桌面实测几何距离比水平中位桌显著更近（> 8 mm）。 |
| **正间隙碰撞检测（`geom_margin` + `mj_geomDistance`）** | `build_m2_collision_model()` 为所有参与碰撞的机械臂几何体（`link1..link6`、`left/right_finger_*`、`wrist_camera_col`）和 `workbench_table` 配置有效 `margin = gap = 0.005 m`；新增 `compute_whole_model_min_distances()` 直接调用 `mujoco.mj_geomDistance` 查询全模型所有活动机器人几何体对桌面及全部非邻接连杆对的精确有符号距离（能区分正间隙安全、正间隙不足 `0 <= d < margin`、负穿透 `d < 0`），并在清单落盘全模型 `min_table_geom_dist_mm` 与 `min_self_geom_dist_mm`。 | `m2_offline_review_probe.py`：`margin/gap max = 0.005 0.005`；单测完成三态回归：`+6 mm`（通过）、`+1 mm`（尚未穿透即报 `TABLE_COLLISION 正间隙不足`）、`-3 mm`（报 `穿透`）。 |
| **权威安全限位隔离 & 删除无依据放宽** | `load_authoritative_safety_limits()` 默认强制路径必须严格等于权威 `C:\Robotic\hardware\configs\safety_limits.yaml`（测试副本仅允许在代码内显式 `allow_non_authoritative_for_test=True`）；CLI 移除 `--safety-limits` 覆盖参数；校验全部有限值、`hard_min <= soft_min < soft_max <= hard_max`、`safe_park_joints_deg` 落在软限位内、以及 `collision_monitor` 全部必需键非空；删除围栏检查中原先无依据的 `max_reach_m + 0.04` 放宽。 | `m2_offline_review_probe.py`：`alternate config rejected`；单测验证替代路径与空 `collision_monitor` 均抛 `ValueError`。 |

### §4. 过渡段记录与真机边界

- 过渡段不再把“整段跨度”与“单条命令步长”混为一谈，现分别记录：
  - `q_start_deg`、`q_end_deg`、`max_joint_span_deg`、`max_single_step_deg`（20°）
  - 显式拆分子指令 `command_waypoints_count` 与 `command_waypoints_deg`（每步跨度 `<= 20°`）
  - 硬限幅 `sampling_step_deg`（`<= 2.0°`）、`samples_planned`、`samples_checked`、`interpolation_model="studio_7seg_scurve_100hz"`
  - 运动学参数 `speed_param`、`v_max_rad_s`、`a_max_rad_s2`、`j_max_rad_s3`、`duration_s`
  - 全模型最小几何距离 `min_table_geom_dist_mm`、`min_self_geom_dist_mm`
- 耗时估计明确标注为 `duration_model: "studio_7seg_scurve_100hz_planning_estimate"`（仅代表离线 S-Curve 规划估算，不声称已核实固件底层的实时跟踪或制动余量）。
- 真机执行入口 `--execute` 与 `StudioRealRobotMotionAdapter` 维持硬锁止，真机实测（含实机当前姿态到 `safe_park_start` 的接入校验、跟踪偏差与制动余量）留待后续真机准入评审。

---

## 三、本轮实测数据与复现结果（`msdk` 环境）

### 1. 测试与探针通过摘要

| 检查项 | 命令（均在 `C:\AGY\Miniconda3\envs\msdk\python.exe` 下执行） | 结果 |
|---|---|---|
| M1 全部单测回归 | `01_camera_calibration`: `python -B -m unittest discover -s tests -v` | **11/11 OK**（无回归） |
| M2.1 全部单测（默认 + `PYTHONIOENCODING=utf-8`） | `02_safe_auto_capture`: `python -B -m unittest discover -s tests -v` | **5/5 OK** |
| 复审只读诊断探针 | `02_safe_auto_capture`: `python -B ..\docs\m2_offline_review_probe.py` | **exit=0，全部预期指标命中** |

### 2. 更新后的离线预演对比指标（由 `m2_offline_review_probe.py` 实测重算）

> 说明：因 M2.1 新增了**全模型 `mj_geomDistance` 正间隙自碰检查**与**实际 FK 下夹爪前景遮挡检查**，通过视角数较 M2.0 合理收敛（评审明确允许修正碰撞模型后按几何与覆盖率重新验收），且两个模式均高于最小通过门槛（`orbit_3d >= 8`，`recognition >= 6`），全部过渡段安全。

| 指标 | orbit_3d (M2.1) | recognition (M2.1) |
|---|---:|---:|
| 编译模型 `geom_margin.max()` / `geom_gap.max()` | `0.005 m` / `0.005 m` | `0.005 m` / `0.005 m` |
| 接受 / 候选视角 | **11 / 18**（门槛 8） | **12 / 16**（门槛 6） |
| 拒绝分布 | `IK_UNREACHABLE: 2`, `GRIPPER_OCCLUSION: 3`, `SELF_COLLISION: 2` | `GRIPPER_OCCLUSION: 4` |
| 含停泊往返过渡段数 / 全安全 | **12 / True** | **13 / True** |
| 全模型最小桌距 (`mj_geomDistance`) | **88.016 mm** | **90.763 mm** |
| 全模型最小自碰距 (`mj_geomDistance`) | **6.471 mm** | **6.535 mm** |
| 运动规划后端 / 规划估时 | `studio_7seg_scurve_100hz` / **27.18 s** | `studio_7seg_scurve_100hz` / **22.87 s** |
| 最大光心偏差 | **3.943 mm** | **3.943 mm** |
| 最大光轴夹角 | **0.555°** | **0.530°** |
| `T_base_link6_fk @ T_link6_cam_cv` 与 `T_base_cam_cv_fk` 最大元素差 | **9.0e-7** | **1.0e-6** |
| 实际最大采样间隔 (`span / samples_checked`) | **1.062°**（<= 2.0°） | **0.845°**（<= 2.0°） |
| 交付清单与独立重跑一致性 (`old_summary_equal` / `views` / `transitions`) | **True / True / True** | **True / True / True** |

### 3. 修改与新增文件清单

- 新增：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\capture_core\motion_backend.py`
- 更新：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\capture_core\table_discovery.py`
- 更新：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\capture_core\mujoco_dry_run.py`
- 更新：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\capture_core\manifest_io.py`
- 更新：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\capture_core\__init__.py`
- 更新：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\scripts\run_safe_capture_dry_run.py`
- 更新：`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\tests\test_m2_offline_capture.py`
- 重新生成离线验证产物：`workspace_runs/m2_verify_orbit3d/capture_manifest.json`、`workspace_runs/m2_verify_recognition/capture_manifest.json`
