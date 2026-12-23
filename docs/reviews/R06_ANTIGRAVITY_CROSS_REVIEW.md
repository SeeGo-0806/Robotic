# Robotic 独立架构交叉审查报告（交接 051 · R06 与 `robot-core 1.0.2`）

> 审查方：Antigravity（独立高级软件架构师 / 机器人控制系统工程师 / 安全审计工程师）  
> 被审查对象：Codex 接管后的阶段成果（重点：`050` [R06_TABLE_GUARD.md](file:///C:/Robotic/docs/reviews/R06_TABLE_GUARD.md) 与 `051` [R06_WHEEL_WINDOWS.md](file:///C:/Robotic/docs/reviews/R06_WHEEL_WINDOWS.md)，关联 P0-03D、P1、P2）  
> 唯一主仓：`C:\Robotic`  
> 报告日期：2026-12-22  
> 临时证据目录：[antigravity_cross_review_051](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051)  
> 审查性质：**严格只读离线审查**（零修改业务代码、零修改现役配置/标定/文档、零连接硬件/串口/相机/触觉、零启动 GUI/训练/远程任务/P3/Ubuntu 实机）

---

## 审查结论摘要

| 对象 | 结论（A/B/C/D） | 核心依据 |
| :--- | :--- | :--- |
| **`050` · [R06_TABLE_GUARD.md](file:///C:/Robotic/docs/reviews/R06_TABLE_GUARD.md)** | **C. 不同意原签收，存在必须修复的问题** | **配置层阻断修复真实有效**（19/19 异常工作台阻断且零控制器/SDK 调用，4/4 合法负/零桌高精确保留），但在**规划层复现了 1 项 S0 级漏洞**（`TrajectoryPlanner` 向上脱离例外绕过 `WRIST_TABLE_COLLISION`，`MoveJ`/`MoveL`/`Arch` 全线可放行腕部穿桌），并复现多项 S1 级缺口（不相交围栏倒置、`NaN` 泄漏、执行期零 FK 校验、重复配置解析器静默回退 `0.0` 等）。 |
| **`051` · [R06_WHEEL_WINDOWS.md](file:///C:/Robotic/docs/reviews/R06_WHEEL_WINDOWS.md)** | **C. 不同意原签收，存在必须修复的问题** | **打包与隔离本身扎实**（`1.0.2` SHA-256 精确匹配、33 项文件与源码逐字节一致、无工作区/SDK/`.pth` 污染、`1.0.1 -> 1.0.2` 在“有效安全配置+损坏工作台”下确已生效），但同一份 `1.0.2` wheel **在独立 venv 内原封不动复现了 `CR-01`（S0）与 `CR-02`/`CR-03`/`CR-04`（S1）**，且破坏性构造函数变更仅做补丁号升级（`1.0.1 → 1.0.2`），Ubuntu 预检仍锁死在含桌高漏洞的 `1.0.1`。 |

**问题数量统计（共 15 项）：** **S0: 1 ｜ S1: 6 ｜ S2: 5 ｜ S3: 3**

> **证据口径说明**：本报告严格区分四类证据：
> - **【本轮独立实测】**：Antigravity 本次新建独立脚本、独立临时虚拟环境与合成反例实际运行取得的结果；
> - **【已有历史证据】**：仓库既有日志/报告记载、本轮未重跑硬件/长链的历史记录；
> - **【静态分析推断】**：通过代码阅读与调用链/AST/LOC 扫描确认的结构性风险；
> - **【尚未验证的风险】**：受离线限制无法覆盖的真机、原生 Ubuntu、物理接触与并发时序风险。

---

## 1. 审查范围、实际工作树和环境说明

### 1.1 工作树基线与只读完整性核验（【本轮独立实测】）

- **HEAD**：`ba76d199bdb30798d84eef0a91ed869ebe8d0c7d`（`feat(robot_core): extract hardware-abstracted Layer-1 SDK...`）
- **暂存区（staged）**：`0` 个文件。
- **未暂存与未跟踪条目**：`git status --short -uall` 共 **235** 行，涵盖大量此前未提交改动（含 `packages/robot_core/robot_core/*` 新核心模块、`apps/experiments/`、`docs/reviews/`、`architecture_reviews/`、`projects/auto_real2sim/03_*` 与 `04_*`、`projects/grasp/03_inference_deploy/scripts/{location_*,replay_*,...}.py` 等）。
- **审查前后工作树比对**：[git_status_before.txt](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/git_status_before.txt) 与 [git_status_after.txt](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/git_status_after.txt) 经 `Compare-Object` 校验，**`GIT_STATUS_CHANGED_COUNT=0`**。
- **受保护硬件与配置摘要比对**：对照 `runtime_logs/r06_050/hardware.json` 全部 **11** 份受保护文件，**`HARDWARE_CHECKED=11 CHANGED=0`**。

### 1.2 执行环境说明

- OS：Windows 10（PowerShell 5.1）。
- 主解释器：`C:\AGY\Miniconda3\envs\msdk\python.exe`（Python 3.11.18）。
- 本地依赖缓存：`C:\Robotic\runtime_logs\p201\deps`（`numpy-2.4.6`、`packaging-26.4`、`pyyaml-6.0.5`、`scipy-1.17.1`、`setuptools-84.2.1`、`wheel-0.48.0`）。
- 被审安装包：
  - `1.0.2`（`051`）：[robot_core-1.0.2-py3-none-any.whl](file:///C:/Robotic/runtime_logs/p201_evidence_s6c0fu3v/robot_core-1.0.2-py3-none-any.whl)，实测 SHA-256 = `11e5cbccb8e1e4c106f668e5b8339b466af04d96ef99011ef0d427c679cf7980`（与预期完全一致）。
  - `1.0.1`（`046`）：[robot_core-1.0.1-py3-none-any.whl](file:///C:/Robotic/runtime_logs/p201_evidence_xzz1bo3u/robot_core-1.0.1-py3-none-any.whl)，实测 SHA-256 = `c77b978decc9773a7dac3545d225291f2d69d17a4b77d412a7c790adfc0e7909`（与预期完全一致）。

### 1.3 本轮未改动项与禁止边界确认

- 未修改任何现有业务代码、核心包、配置、标定、动力学档案、`HANDOFF.md`、`ROBOTIC_ROADMAP.md`、`experiment_log.md`、历史审查报告或 `msdk` 环境。
- 未执行任何 Git 写操作。
- 全部验证产物均写入 [antigravity_cross_review_051](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051)，主仓仅新增本报告 [R06_ANTIGRAVITY_CROSS_REVIEW.md](file:///C:/Robotic/docs/reviews/R06_ANTIGRAVITY_CROSS_REVIEW.md)。

---

## 2. 总体架构评价（含 5.5 节全部 9 问独立回答）

总体上，Codex 接管后在**依赖切断（ARCH-01 静态例外归零）、wheel 边界隔离、只读 Replay 契约、退出/取消/停泊边界防护**上做了非常扎实的工程推进，没有靠“打补丁掩盖导入错误”糊弄过去。但与此同时，**“把代码从 Studio 搬进 `robot_core` 并加上大量测试”不等于“已完成跨设备抽象与安全闭环”**——本次交叉审查发现了若干真实的控制安全缺口、SemVer/迁移债务以及过早复制的模板复杂度。

以下逐一独立回答任务书第 5.5 节的 9 个问题：

1. **当前 Robotic 是否仍在朝着服务机械臂科研的正确方向发展？**  
   **是，但正在接近“过度投入离线契约验证、而真实物理验证与跨臂抽象仍滞后”的临界点。** P0–P2 已建立起可追踪、可回放、可离线安装的底座框架，但连续 50 余轮交接大多围绕 Alicia-M 单机与合成 Mock 打转，亟需在修复 `CR-01`~`CR-07` 后冻结底座接口并转向可复测的真实基准或第二种异构仿真臂。

2. **是否存在过度架构、过早抽象或重复建设？**  
   **局部存在。** 例如：① P2-03 生成的每个实验项目都会**复制** `env_guard.py`、`run.py`、`replay_worker.py` 以及 P1 的 `location_record.py`、`offline_location.py`、`replay_snapshot.py`，一旦底座升级或契约修订，旧项目会出现行为漂移（重复建设）；② `robot_core` 目前有 **10,050 行**（非空行），其中大量精细的 Alicia-M/Synria 专用流程与通用接口平铺在同一包内，且为了证明离线边界衍生了大量相互重叠的探针脚本（如 `p202_045/matrix.py`、`r06_050/*`、`p203_048/*` 等）。

3. **当前底座最薄弱的三个环节是什么？**  
   - **① 安全护栏的“多点不一致与逃逸路径”**：规划器向上脱离例外绕过腕部防撞（`CR-01`）、执行期 `stream_path` 无实时 FK 复检（`CR-05`）、`SafetyGuard` 直接构造与 `read_limits` 校验不一致（`CR-04`）、以及上层仍残留静默 fallback `0.0` 的重复解析器（`CR-07`）。
   - **② `robot_core` 内“通用核心”与“Alicia-M 专用实现”混装**：41.6% 代码为 Alicia-M 专属（4,179 行），`SafetyGuard`、`TrajectoryPlanner` 与 `safety_config` 均写死了 6 轴名称与站点名。
   - **③ 真实设备证据与跨平台闭环缺失**：所有 P1 定位误差（0.652 mm）与 Sync 指标均为合成数据，280 对历史真机数据无法对齐；Ubuntu 24.04 原生安装仍停留在含漏洞的 `1.0.1` 预检包。

4. **哪些设计值得保留？**  
   - `ActionResult`（禁止隐式 `bool(res)`、显式 `CompletionLevel` 与 `ExecutionStopped` 三态）；
   - `DriverCommandQueue` 双通道优先级队列 + 单调取消代际号 + 锁外派发回调；
   - `ShutdownReport` 默认不自动停泊、持物/未知状态禁松爪与禁停泊；
   - `verify_wheel.py` 的无 `.pth`、无 `PYTHONPATH`、`-I -B` 隔离消费者验证思路；
   - `ReplayBackend` 使用只读不可变缓冲（`frombuffer(a.tobytes())`）隔离数组变异。

5. **哪些设计必须在恢复真机实验前调整？**  
   必须先关闭 **`CR-01`（S0）**、**`CR-02`~`CR-07`（S1）**，并清理 [robot_pack.py](file:///C:/Robotic/apps/studio/robot_pack.py#L70-L72) 与 [main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L2542) 中仍存在的异常退出强制停泊/松爪（`gripper=900.0`）路径，再在现场由负责人确认标定身份绑定与物理急停有效。

6. **哪些能力应该继续下沉到 `robot_core`？**  
   仅应下沉**真正设备无关**的能力：统一的安全配置校验原语（`finite_number` + 通用范围/关系校验器）、通用的 `TelemetryFreshness` 新鲜度检查 helper（避免只有 `_confirm_park` 检查新鲜度而普通移动复用过期缓存）、以及标准的运行记录/Replay 契约接口（减少模板项目复制 `location_record.py` 等文件）。

7. **哪些能力应该严格留在业务项目中？**  
   具体科研任务的物体类别映射、抓取几何偏置（如 `grasp_center_z = 0.122`、`tool0_z = 0.150`）、实验流程编排、ONNX 视觉推理、特定工作台的默认 anchor 坐标、以及特定课题的评价指标。**同时，Alicia-M 专用控制器与场景构建长远应迁出到独立的 `robot_core_alicia_m` 或 `adapters/alicia_m/` 可选子包**，而不是留在基础核心包内。

8. **如果未来接入第二种机械臂，当前架构会在哪里遇到困难？**  
   - **安全与规划层**：`safety_guard.py` 写死 6 轴 `ARM_JOINTS = ["joint1".."joint6"]`、`WRIST_CHECK_BODIES = ("link4","link5","link6")` 与 `left_tip_site`/`right_tip_site`；`safety_config.py` 写死 `len(value) != 6`；`trajectory_planner.py` 写死 6 自由度与竖直向下工具轴 `[0, 0, -1]`。换 7-DOF（如 FR3/YAM）或非平行夹爪臂时无法直接复用。
   - **实验模板层**：`apps/experiments/templates/replay.py` 硬编码了 `mock_arm`/`mock_seven`、`[offset, -55, -55, 0, -45, 0]` 和 `500` 的动作回放断言（`replay.py:30-42, 58`），新臂型/新任务不能零修改复用。
   - **依赖/命名空间**：`robot_core/adapters/__init__.py` 仍将硬件适配器平铺在核心包里；`alicia_workspace.py` 硬编码了主仓 `packages/robot_core/robot_core` 相对布局。

9. **Codex 此前的签收标准是否充分、客观、可复核？**  
   **部分充分，但存在明显盲区与“自审局限”。**  
   - 优点：几乎所有交付都附有 SHA-256、命令、JSON 证据目录与明确的“未验范围声明”，诚实度与可复核性远高于一般工程报告。  
   - 不足：① **自开发自签收**（032–051 多为 Codex 自己实现并自复核），容易沿着“自己写修复时的假设”设计测试（典型例子：`test_table_guard.py` 测试了“首处碰撞不掩盖 `NaN`”，却未测试“指尖微抬时腕部穿桌绕过 `WRIST_TABLE_COLLISION`”；`upgrade.ps1` 用空 `{}` 验证 `1.0.1→1.0.2`，未测“有效安全配置+损坏工作台”）；② **版本号与破坏性变更门控缺位**（`1.0.2` 携带破坏性构造签名变更）；③ **文档指标与实机证据脱节风险**（`experiment_log.md` 仍混列历史 `EXP-003~006` 的 90+ 分真机结论，而当前未提交工作树与历史真机版本已大幅偏离）。

---

## 3. R06 独立审查结论

### 3.1 配置异常阻断核查（【本轮独立实测】）

使用**完整有效**的合成 `safety_limits.yaml`，单独变异 `workbench_sim2real.yaml`：
- **正向确认（19/19 全部阻断）**：`FileNotFoundError`、`PermissionError`、空文件、`null`、`[]`、`{}`、`workbench: [`、顶层重复键、内层重复键、缺 `workbench`、缺 `table_z_offset_m`、`.nan`、`.inf`、`-.inf`、`true`、`false`、`'0.037'`、`1.0e+999`、`9*400` 全部被 `AliciaMArmAdapter.connect()` 与 `StudioGuard.load()` 拒绝；报错均同时包含**文件路径**与 **`table_z_offset_m`**；`arm._ctrl is None`、`RealRobotController` 调用计数 = `0`、`DynamicsProfileManager` 调用计数 = `0`、`sdk.create_robot` 调用计数 = `0`。
- **正向确认（4/4 合法值保留）**：`table_z_offset_m` 为 `-0.05`、`-0.0104`、`0.0`、`0.037` 时均精确保留，`table_z_m + grasp_z_min - 0.0002` 被阻断，边界值 `table_z_m + grasp_z_min` 放行。
- **反例暴露**：见下方 **`CR-04`**（`read_limits` 缺失 12/12 跨字段关系/符号校验；`±50.0 m` 物理荒谬桌高放行；直接 `SafetyGuard(...)` 放行 5/6 非法配置）与 **`CR-07`**（`grasp_pose_estimator.py` 重复解析器静默回退 `0.0`）。

### 3.2 完整安全调用链核查（【本轮独立实测】+【静态分析推断】）

- **配置损坏 → 控制器/SDK 之前阻断**：经实测确认有效。首次 FK 初始化失败（`RealRobotController._worker_loop` 内 `build_workbench_model` 读到 `workbench: [`）时，`is_connected=False`、`sdk.mock_calls == []`、报错含路径与 `workbench.table_z_offset_m`。
- **规划 → 执行之间存在断层**：见 **`CR-05`**（`stream_joint_path` 在 86 帧 MIT 下发过程中调用 `check_fk_pose_safety` 次数为 **`0`**）与 **`CR-06`**（非停泊 `_execute_firmware_move` 遇遥测连续 5 次 `None` 时凭 10 s 过期缓存返回 `True`）。
- **已创建控制器旧配置风险**：【静态分析推断】`main_window.py:2278` 直接就地赋值 `self.safety.global_table_z_m = tz_m`，随后若 `self._refresh_workspace_ui(apply_active=True)` 抛错，控制器仍持有已被部分改写且可能不一致的 `safety` 引用（无原子快照替换）。

### 3.3 动态工作区与运动规划核查（【本轮独立实测】）

- **正向确认**：
  - 局部工作区不能将 `table_z_m` 或 `grasp_z_min` 压低至全局底线以下；
  - `z_table_m` / `z_clearance_m` 为 `NaN`/`Inf` 时抛 `ValueError` 并保留原状态；
  - `z_clearance_m = 0.90 > z_max = 0.60` 抛 `ValueError("invalid z_table_m / z_clearance_m")`；
  - 首处 `left_tip_site` 碰撞不会掩盖 `right_tip_site`、`link4`、`link5`、`link6` 的 `NaN`（4/4 检出并报告连杆名）。
- **反例暴露（严重）**：
  - **`CR-01`（S0）**：指尖每步抬升 `+0.5 mm` 同时腕部 `link6` 每步下探 `-5.0 mm` 时，`MoveJ`、`MoveL`、`Arch` **全部返回 `ok=True`**（`Arch` 最终腕部低至 `-20.0 mm`）；
  - **`CR-02`（S1）**：不相交局部工作区（`[0.50, 0.60]` vs 全局上限 `0.40`）无异常直接把围栏写坏成 **`x_min=0.50 > x_max=0.40`**；
  - **`CR-03`（S1）**：`sanitize_mit_gains` 漏放 `NaN`，`check_and_clamp_joints_deg` 对 `NaN` 返回 `blocked=False` 且输出全 `NaN`，`inspect_mujoco_runtime` 对 `link6` 仅 `5 mm` 与 `q_deg=NaN` 均返回 `blocked=False`；
  - **`CR-12`（S2）**：`arch_clearance_m=NaN`、`step_m=NaN` 在 `plan_cartesian` 中均返回 `ok=True`；`safety_block_enabled=False` 放行桌下有限目标 `z=-0.05 m`。

### 3.4 API 兼容性与版本号策略核查（【本轮独立实测】+【静态分析推断】）

- 全仓扫描 `SafetyGuard(` 与 `table_z_m`（见 [task-752 output](file:///C:/Users/%E5%BC%A0%E6%A2%A6%E8%8C%B9/.gemini/antigravity/brain/818756ee-1cff-487d-8fb2-67524a7d4767/.system_generated/steps/752/output.txt)）：主仓内已迁移的调用方（`alicia_workspace.py`、`apps/studio/core/safety_guard.py`、`test_alicia_planning_boundary.py`、`wheel_contract.py`、`dynamics_cases.py`）均已显式传入 `table_z_m`；`StudioGuard.load()` 保留兼容。
- **问题**：直接构造 `SafetyGuard(cfg)` 从“可选默认值 `0.0`”变为“必填参数”（抛 `TypeError`），属于**破坏性公共 API 变更**，却仅从 `1.0.1` 升到 **`1.0.2`**（见 **`CR-08`**）。
- **重复配置解析**：除 `safety_config.py` 外，至少仍有 `projects/grasp/03_inference_deploy/scripts/grasp_pose_estimator.py:53-83`（**`CR-07`**）、`apps/studio/sim/sim_workers.py:333` 和 `projects/auto_real2sim/02_safe_auto_capture/capture_core/mujoco_dry_run.py:109-198` 三套独立解析逻辑（后者其实校验得比 `safety_config.py` 更严格，包含软硬限位包含关系与速度关系！）。

---

## 4. `robot-core 1.0.2` Wheel 独立审查结论（逐项核查 10 点）

证据文件：[clean_102_independent_probe.json](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/clean_102_independent_probe.json)、[upgrade_before_101.json](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/upgrade_before_101.json)、[upgrade_after_102.json](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/upgrade_after_102.json)。

| # | 核查项 | 本轮独立结论 | 证据来源 |
| :--- | :--- | :--- | :--- |
| 1 | wheel 是否真实包含所有 R06 修复 | **是**。相对 `1.0.1` 新增 `safety_config.py`，修改 `alicia_scene.py`、`alicia_workspace.py`、`safety_guard.py`、`trajectory_planner.py`，与 `050` 范围完全一致。 | 【本轮独立实测】`DIFF_101_TO_102` |
| 2 | wheel 内容是否与当前源码一致 | **是**。全部 28 个 `.py` 与 `mock_robot_dev.yaml` 与 `packages/robot_core/` 逐字节一致（`Source diffs: []`），无缺失或多余源码。 | 【本轮独立实测】ZIP 校验 |
| 3 | 是否意外包含现役参数、绝对路径或私有资源 | **无私有 YAML/现役参数**（仅含 `mock_robot_dev.yaml`）；但源码内残留 `COM7`/`COM9` 字符串（`alicia_controller.py:73`、`synria_tactile.py:87`）与 `safety_limits.yaml`/`workbench_sim2real.yaml` 相对路径（`alicia_workspace.py:25,33`）。 | 【本轮独立实测】正则全包扫描（7 处命中） |
| 4 | 是否存在 Studio、`shared`、SDK、工作区或 `.pth` 隐式依赖 | **无**。干净 venv 中 `studio`/`shared`/`apps`/`PySide6`/`mujoco`/`alicia_m_sdk`/`pyrealsense2`/`tactile_sdk`/`serial`/`synriard` 均未安装，`robotic_workspace.pth` 不存在，`pip check` 通过。 | 【本轮独立实测】`present_forbidden: []` |
| 5 | 包版本、依赖声明、导入来源与实际安装是否一致 | **是**。`METADATA` 仅声明 `numpy>=1.24`、`scipy>=1.10`、`PyYAML>=6.0`（`Requires-Python: >=3.10`），`importlib.metadata` 返回 `["1.0.2"]`，全部 21 个已导入 `robot_core.*` 模块均位于 `venv_clean_102\Lib\site-packages\robot_core`。 | 【本轮独立实测】`all_origins_in_venv: true` |
| 6 | `1.0.1` 升级至 `1.0.2` 是否真正生效 | **是（修复了 `051` 的测试盲区后实测确认）**。使用**有效** `safety_limits.yaml` + 损坏 `workbench_sim2real.yaml`：`1.0.1` 返回 `0.0`/`NaN`/`0.0` 且 `[0.3,0,0.03]` 未阻断；原地升级至 `1.0.2` 后全部 3 种场景均抛 `ValueError` 并含 `table_z_offset_m`，`wheel_table_guard` 8/8 通过。 | 【本轮独立实测】`upgrade_before_101.json` vs `upgrade_after_102.json` |
| 7 | 新环境是否可能误用旧版模块或主仓源码 | **干净隔离 venv 下不会**（`-I -B` 且无 `.pth`/`PYTHONPATH`）；但主仓 `msdk` 仍靠 `robotic_workspace.pth` 指向源码树（属开发模式预期）。 | 【本轮独立实测】 |
| 8 | wheel 的可复现构建证据是否充分 | **不充分（见 `CR-13`）**。全部 29 个负载文件逐字节一致，但因 `051` 未在独立全新构建器中锁定 `setuptools` 版本，本轮干净 `venv_builder`（`setuptools 79.0.1`）即使指定相同 `SOURCE_DATE_EPOCH=1797811200`，生成 wheel SHA-256 为 `a6f1ea4b...`，与原件（`setuptools 84.2.1`）`11e5cbcc...` **不一致**。 | 【本轮独立实测】`task-866` |
| 9 | 是否具备未来 Ubuntu 移植所需的架构条件 | **基础 Mock 条件具备，预检脚本与环境护栏未跟上**。`py3-none-any` 纯 Python 包、基础依赖无 Windows 绑定；但 `verify_ubuntu_wheel.py` 仍锁死 `1.0.1`（`CR-09`），`env_guard.py` 限制 venv 目录名并含 Windows 绝对路径提示（`CR-10`）。 | 【本轮独立实测】+【静态分析推断】 |
| 10 | 当前测试是否真正运行了安装后的 wheel | **是**。本轮与 `051` 均通过 `-I -B -X utf8 -` 从无关目录运行，并逐模块核验 `__file__` 严格落在 `venv/Lib/site-packages/robot_core`；但本轮在安装后的 `1.0.2` wheel 上**同样复现了 `CR-01`/`CR-02`/`CR-03`/`CR-04`**（`wheel_contract` 13/13 与 `wheel_table_guard` 8/8 均全绿通过却未捕获它们）。 | 【本轮独立实测】`clean_102_independent_probe.json` |

---

## 5. P0、P1、P2 关联审查结果

### 5.1 `robot_core` 的独立性（【本轮独立实测】+【静态分析推断】）
- 静态边界（`ARCH-01`）：`robot_core` 对 `studio`/`apps`/`projects`/`shared` 的静态依赖已清零。
- 实际职责耦合：`robot_core` 共 **28 个文件、10,050 行非空代码**，其中 **Alicia-M 专用模块 9 个、4,179 行（41.6%）**：`alicia_controller.py`（1,774）、`adapters/alicia_m.py`（694）、`safety_guard.py`（615）、`alicia_scene.py`（405）、`trajectory_planner.py`（305）、`alicia_dynamics.py`（255）、`safety_config.py`（79）、`alicia_workspace.py`（37）、`alicia_fk.py`（15）。文件确实搬离了 Studio，但“通用底座”与“特定六轴硬件控制器/安全规则”仍高度混装。
- 遗留旁路：`apps/studio/robot_pack.py` 仍未接入 `RobotPlatform` 与 `ActionResult`，且 `safe_park()`（第 178 行）与 `__exit__`（第 70–71 行）仍默认 `park_first=True` 并显式发送 `gripper=900.0`（存在**意外松爪与异常停泊**风险）；`apps/studio/ui_qt/main_window.py:2500-2545` 导出的脚本仍硬编码 `C:\Robotic`、`studio.*` 且 `finally:` 强行发送 `gripper_end=900.0`。

### 5.2 控制器可靠性（【本轮独立实测】+【静态分析推断】）
- **正向**：`_dispatch_motion` + `_send_gate` 串行化了最终发送准入与 `cancel_motion()` 软件确认；`_confirm_park` 要求发送后连续 3 条时间戳新鲜（`<= 0.1s`）、有限且到位的反馈；双通道 `DriverCommandQueue` 在队列满时不静默丢弃、锁外调用回调，设计质量很高。
- **缺口**：① `_execute_stream_path`（`alicia_controller.py:1277-1447`）无运行期 FK 防撞检查（**`CR-05`**）；② `_execute_firmware_move` 非停泊等待（`alicia_controller.py:1224-1239`）在遥测失读返回 `None` 时仍用过期缓存判到位（**`CR-06`**）；③ `alicia_controller.py:1325` 当轨迹总跨度 `< 0.35°` 且 `gripper_end is None` 时直接返回 `True`，未做任何到位或安全确认；④ 【尚未验证的风险】真实 FW108 串口 I/O 永久阻塞、线程交错与硬件急停响应时间均未实测。

### 5.3 P1 数据与只读 Replay（【已有历史证据】+【静态分析推断】）
- `P1-01`/`P1-02`/`P1-03` 对标定摘要、坐标系手算约定、时钟域分离及只读数组（`frombuffer(a.tobytes())`）的设计清晰客观，报告中也如实标注了“280 对历史真机数据无法对齐”、“0.652 mm 仅为合成缺角掩码结果”。
- 边界提醒：`ReplayBackend` 与 `replay_worker.py` 的 `sys.addaudithook` 仅是**针对可信 Python 代码误调用的绊线**，不是 OS 级沙箱；`P1-03` 尚未接入真实采集时差与真实畸变模型，不能作为真机定位精度依据。

### 5.4 P2-03 标准实验模板（【本轮独立实测】+【静态分析推断】）
- **优点**：CLI（`apps/experiments/create.py`）与 Studio 主页（`apps/studio/ui_qt/experiment_panel.py`）共用同一个生成器，无重复造轮子；`experiment_panel.py` 使用 `QProcess` 异步调用且禁用重复提交，不导入任何设备状态；`pinch` 模板能正确在 `admission` 阶段拒绝 `mock_seven`（`ValueError: arm requires mock_arm, got mock_seven`）。
- **不足**：
  - **独立环境 venv 命名硬限制（`CR-10`）**：`venv_clean_102` 下 `create.py` 与 `run.py` 全部被 `env_guard.py` 以退出码 `2` 拦截，且报错引导用户去运行 `C:\AGY\Miniconda3\envs\msdk\python.exe`；仅将环境目录改名为 `.venv` 后才全部通过（`joint=0`, `pinch=0`, `replay=0`, `joint --profile mock7=0`, `pinch --profile mock7=1`）。
  - **代码复制与维护债务**：生成项目会复制 `env_guard.py`、`run.py`、`replay_worker.py` 及 3 个 P1 模块，脱离主仓后一旦底层契约更新会形成版本孤岛；`apps/experiments/templates/replay.py:30-42` 硬编码了 `mock_arm`/`mock_seven` 与具体目标角，扩展新臂型需改模板源码。

---

## 6. 独立设计的反例与问题清单（逐项结构化记录）

全部复现脚本与 JSON 证据位于：[probe_r06_counterexamples.py](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/probe_r06_counterexamples.py)、[r06_probe_results.json](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/r06_probe_results.json)、[probe_wheel_independent.py](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/probe_wheel_independent.py)、[clean_102_independent_probe.json](file:///C:/Robotic/runtime_logs/antigravity_cross_review_051/clean_102_independent_probe.json)。

### `CR-01` [S0] `TrajectoryPlanner` 向上脱离例外绕过 `WRIST_TABLE_COLLISION`
- **证据类型**：【本轮独立实测】（主仓源码 + 已安装 `1.0.2` wheel 双端复现）
- **文件与行号**：[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L326-L359)、[trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L286-L292)、[trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L343-L350)
- **触发条件**：任意规划步中腕部连杆（`link4`/`link5`/`link6`）低于 `wrist_z_min`（`45 mm`）触发 `WRIST_TABLE_COLLISION`，而双指尖净空相对上一步抬升 `> 0.3 mm`（如抬腕/沉肘姿态过渡）。
- **最小复现步骤**：运行 `probe_r06_counterexamples.py` 中 `CE-PLAN-01`（或 `probe_wheel_independent.py`）：初始 `prev_clr_mm=20.0`，每步指尖高度 `+0.5 mm`、腕部 `link6` 高度 `-5.0 mm`（从 `+30 mm` 连续下探至 `-20 mm`），`safety_block_enabled=True`。
- **预期行为与实际行为**：
  - 预期：`check_fk_pose_safety` 已明确返回 `blocked=True`（`WRIST_TABLE_COLLISION`），规划器应立即拒绝（`ok=False`）。
  - 实际：`clearances_mm` 仅记录双指尖而未记录腕部净空，导致 `cur_clr_mm > prev_clr_mm + 0.3` 恒成立，**三种规划器全部绕过拦截**：
    - 源码 & `1.0.2` wheel 均实测：`MoveJ ok=True`（5 点，末步腕部 **`+10.0 mm`**）；`MoveL ok=True`（5 点，末步腕部 **`+10.0 mm`**）；`Arch ok=True`（11 点，末步腕部 **`-20.0 mm`**，深入桌面以下 `20 mm`！）。
    - 另：`cur_clr_mm = fk_rep.min_clearance_mm if fk_rep.min_clearance_mm is not None else 999.0` 若遇到 `None` 亦会默认触发向上脱离放行。
- **潜在影响**：真实机械臂在翻腕、抬爪避障或 `Arch` 过渡时，可能在“安全拦截已启用”的情况下直接将腕部连杆砸入桌面。
- **建议修复方案**：在 `SafetyReport` 中新增分部件净空或 `violating_margins`（至少分别记录 `min_tip_clearance_mm` 与 `min_wrist_clearance_mm`），规定“向上脱离例外”**仅当所有被触发的违限连杆净空均严格增加时**才允许放行；且 `min_clearance_mm is None` 时一律 fail-closed 拦截。
- **修复后的验收条件**：`CE-PLAN-01` 在 `MoveJ`、`MoveL`、`Arch` 与已安装 wheel 中均返回 `ok=False`，且仅当腕部本身正在脱离碰撞且指尖未恶化时才允许脱离。

### `CR-02` [S1] `apply_workspace_bounds` 允许不相交区间导致围栏倒置
- **证据类型**：【本轮独立实测】（主仓源码 + 已安装 `1.0.2` wheel 双端复现）
- **文件与行号**：[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L607-L640)
- **触发条件**：传入与全局围栏不相交的局部工作区（如全局 `x_max=0.40`，传入 `[0.50, 0.60]`），或传入颠倒边界（`x_min > x_max`）、负净空（`z_clearance_m=-0.5`）。
- **最小复现步骤**：`CE-PLAN-02`：`g.apply_workspace_bounds("disjoint", "D", 0.50, 0.60, -0.1, 0.1, 0.05, 0.02)`。
- **预期行为与实际行为**：预期抛出 `ValueError` 并完整保留上一次有效围栏；实际**无异常**并覆写为 `x_min=0.50 > x_max=0.40`（倒置围栏）；颠倒边界被静默 `min/max` 交换；`z_clearance_m=-0.5` 被静默夹紧至 `0.015`。
- **潜在影响**：局部工作区切换失败时静默破坏运行中安全围栏，造成后续所有点位异常拒止或与 UI 展示的工作区不一致。
- **建议修复方案**：在修改任何字段前显式校验 `x_min < x_max`、`y_min < y_max`、`z_clearance_m > 0`（如非 `None`），并校验交集满足 `new_x_min < new_x_max` 与 `new_y_min < new_y_max`，否则抛 `ValueError` 保留旧值。
- **修复后的验收条件**：不相交、颠倒、负/零净空均抛 `ValueError` 且原围栏所有属性逐字段未变。

### `CR-03` [S1] `sanitize_mit_gains`、`check_and_clamp_joints_deg` 与 `inspect_mujoco_runtime` 漏放 `NaN`/`Inf` 及腕部高度
- **证据类型**：【本轮独立实测】（主仓源码 + 已安装 `1.0.2` wheel 复现）
- **文件与行号**：[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L206-L225)、[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L364-L395)、[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L571-L605)
- **触发条件**：传入 `NaN`/`Inf` MIT 增益、关节角，或运行时腕部连杆低于 `wrist_z_min`。
- **最小复现步骤**：`CE-CFG-04` 与 `inspect_mujoco_runtime_checks`。
- **预期行为与实际行为**：
  - `sanitize_mit_gains([nan]*7, [nan]*7)` 预期抛 `ValueError` 或回退安全默认，实际返回全 **`NaN`**（`np.clip(nan, lo, hi) == nan`）；
  - `check_and_clamp_joints_deg([nan]*6)` 预期 `blocked=True, invalid_input=True`，实际输出全 **`NaN`** 且 `blocked=False, invalid_input=False`；对 `[inf]*6` 实际返回 `blocked=False` 并静默压到 `45.0°`；
  - `inspect_mujoco_runtime` 在 `link6` 仅 `5 mm`（`< 45 mm`）或 `qpos=[nan]` 时均返回 **`blocked=False`**。
- **潜在影响**：非有限值穿透安全层后可能进入底层 MIT 控制帧或掩盖运行期腕部碰撞。
- **建议修复方案**：三处入口均在开头做 `np.isfinite` 与长度校验；`sanitize_mit_gains` 拒绝非有限值；`inspect_mujoco_runtime` 补检 `WRIST_CHECK_BODIES`。
- **修复后的验收条件**：`NaN`/`Inf` 均明确拒绝/阻断，运行期腕部低于 `wrist_z_min` 返回 `WRIST_TABLE_COLLISION`。

### `CR-04` [S1] `read_limits` 缺失关系/边界校验，且直接 `SafetyGuard(...)` 绕过配置校验
- **证据类型**：【本轮独立实测】
- **文件与行号**：[safety_config.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_config.py#L63-L94)、[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L74-L156)
- **触发条件**：配置文件出现关系反转/负值/超限（如 `soft_min > soft_max`、`default_speed=-5`、`park_outside_soft`、`fingertip_z_min > z_max`、`table_z_offset_m=±50.0 m`），或直接调用 `SafetyGuard(cfg, table_z_m)` 传入 `block_unsafe_commands=False` 或含 `NaN` 字段。
- **最小复现步骤**：`CE-CFG-01`、`CE-CFG-02`、`CE-CFG-03`。
- **预期行为与实际行为**：
  - `CE-CFG-01`：12 项非法关系配置 **12/12 被静默放行**（包括 `soft_min=50 > soft_max=-50`、`default_speed=-5.0`、`mit_kd_min=-1.0`、`safe_park_joints_deg=[90]*6`、`fingertip_z_min_m=0.9 > z_max_m=0.6`、`interp_step_deg=0.0`）；
  - `CE-CFG-02`：`±1e100` 因 `table_z + z_max` 溢出被拒，但 **`±50.0 m` 被静默放行**（注：对真实桌面机械臂明显不合理）；
  - `CE-CFG-03`：直接 `SafetyGuard(cfg, table_z_m=0.037)` 放行 **5/6** 变异项，含 `block_unsafe_commands=False`、`joints.soft_min_deg=[nan]*6`、长度 3 的 `hard_min_deg`、`default_speed=nan`、`mit_kp_max=nan`。
- **潜在影响**：文件解析层与核心构造层防线不一致；外部消费者或单元测试直接构造 `SafetyGuard` 时失去配置防错保障。
- **建议修复方案**：参考同仓 `mujoco_dry_run.py:109-198` 已实现的包含关系检查，将关系校验与速度/增益/停泊位正值/包络校验统一收口到 `safety_config.py`，并考虑在 `SafetyGuard.__init__` 复用同一校验器（或单独区分明确允许的调试模式）。对 `table_z_offset_m` 可增加显式可配置的合理物理量程检查。
- **修复后的验收条件**：`CE-CFG-01` 12/12、`CE-CFG-03` 6/6 全部拒绝并明确指出字段名。

### `CR-05` [S1] `RealRobotController._execute_stream_path` 执行期零 FK 安全复检
- **证据类型**：【本轮独立实测】
- **文件与行号**：[alicia_controller.py](file:///C:/Robotic/packages/robot_core/robot_core/alicia_controller.py#L1277-L1447)
- **触发条件**：规划完成后工作区/桌高被动态抬高，或直接调用 `stream_joint_path(...)` 传入碰撞路点。
- **最小复现步骤**：`CE-CHAIN-01`：将 `safety.table_z_m` 提高至 `0.50 m` 后调用 `_execute_stream_path([[5, -5, 5, 0, 0, 0]], ...)`。
- **预期行为与实际行为**：预期在发送 MIT 帧前或下发前复检 FK 安全；实际 `send_mit_command` 被调用 **86 次**，期间 `check_fk_pose_safety` 调用次数为 **`0`**，最终返回 `True`。
- **潜在影响**：规划与执行之间存在 TOCTOU 安全缺口（如 UI 动态切换工作区/标定更新后正在流控的旧轨迹无感知继续执行）。
- **建议修复方案**：至少在 `_execute_stream_path` 入队执行起始点与关键路点前校验当前 `safety` 快照下的 `table_z_m`/工作区版本号与 FK（注意不要在 100 Hz 实时循环内做重计算造成抖动，可在启动前预检 + 检测 `safety_version` 变更即中止）。
- **修复后的验收条件**：规划后若工作区/桌高发生变更或直调碰撞路点，`stream_joint_path` 在首帧发送前阻断并回调 `False`。

### `CR-06` [S1] 非停泊 `_execute_firmware_move` 在遥测失读时复用过期缓存误报成功
- **证据类型**：【本轮独立实测】
- **文件与行号**：[alicia_controller.py](file:///C:/Robotic/packages/robot_core/robot_core/alicia_controller.py#L1224-L1239)
- **触发条件**：`POS` 模式非停泊 `wait_done=True` 等待到位期间，底层 `robot.get_robot_state("all")` 持续返回 `None`，且内存旧缓存 `_telemetry.angles_deg` 恰在目标误差容限内。
- **最小复现步骤**：`CE-CHAIN-02`：预置 10 秒过期缓存与目标相同，`get_robot_state` 始终返回 `None`。
- **预期行为与实际行为**：`P2-02` 已为 `_confirm_park` 补齐了新鲜时间戳校验，但普通 `_execute_firmware_move` 仍未校验；实际调用 `get_robot_state` **5 次全为 `None`**，仍返回 **`True`**。
- **潜在影响**：通信短暂断流/失读时，上层业务误认为关节已到位并继续推进抓取动作。
- **建议修复方案**：抽出统一的“新鲜且有限的关节反馈检查”辅助函数，令普通等待到位与停泊共用同一新鲜度门控（连续 `N` 条有效新采样）。
- **修复后的验收条件**：遥测返回 `None` 或时间戳未前进时，`_execute_firmware_move(wait_done=True)` 在超时后返回 `False`。

### `CR-07` [S1] `grasp_pose_estimator.py` 重复配置解析器在缺 `table_z_offset_m` 时静默回退 `0.0`
- **证据类型**：【本轮独立实测】
- **文件与行号**：[grasp_pose_estimator.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/grasp_pose_estimator.py#L53-L83)（另有 [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L333) 静态发现 `wb.get("table_z_offset_m", 0.0)`）
- **触发条件**：`workbench_sim2real.yaml` 中缺少 `table_z_offset_m`。
- **最小复现步骤**：`CE-CFG-06`：写入缺 `table_z_offset_m` 的合成 YAML 调用 `load_calibration_context(syn_calib)`。
- **预期行为与实际行为**：预期复用 `robot_core.safety_config.read_workbench` 并报错；实际静默返回 `z_table_m = 0.0`。
- **潜在影响**：R06 修复仅覆盖了 `alicia_workspace`/`alicia_scene`，下游抓取位姿估算脚本仍可能基于错误的 `0.0` 桌高规划抓取目标。
- **建议修复方案**：统一改为调用 `robot_core.safety_config.read_workbench`（与 `finite_number`）。
- **修复后的验收条件**：缺失或非法 `table_z_offset_m` 时 `load_calibration_context` 抛出含文件路径与字段名的 `ValueError`。

### `CR-08` [S2] 破坏性构造 API 变更仅做补丁号升级（`1.0.1 → 1.0.2`）
- **证据类型**：【本轮独立实测】
- **文件与行号**：[pyproject.toml](file:///C:/Robotic/packages/robot_core/pyproject.toml#L7)、[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L74)
- **触发条件**：外部消费方从 `1.0.1` 升级后继续调用 `SafetyGuard(cfg)`（未传 `table_z_m`）。
- **预期 vs 实际**：SemVer 约定破坏性签名变更应升主版本号（`2.0.0`）或保留带弃用告警的兼容层；实际在 `1.0.2` 中直接抛出 `TypeError`。
- **影响**：外部科研项目按 `robot-core>=1.0,<2` 锁定依赖时会被静默破坏。
- **建议修复方案**：由负责人确认版本号策略——修复 `CR-01`~`CR-04` 后直接发布 `2.0.0` 并在 CHANGELOG 中列明破坏性变更。
- **验收条件**：版本号与兼容性承诺一致，升级文档列出迁移步骤。

### `CR-09` [S2] `verify_ubuntu_wheel.py` 仍锁死 `1.0.1` 漏洞包
- **证据类型**：【静态分析推断】（[verify_ubuntu_wheel.py](file:///C:/Robotic/packages/robot_core/tests/verify_ubuntu_wheel.py#L12-L16)）
- **触发条件**：未来在 Ubuntu 24.04 执行预检安装脚本。
- **预期 vs 实际**：应随安全修复更新目标 wheel 与契约探针（含 `wheel_table_guard.py`）；实际仍硬编码 `robot_core-1.0.1-py3-none-any.whl`（SHA `c77b978d...`）。
- **影响**：即使未来 Ubuntu 验收通过，验证的仍是**不含 R06 修复的旧版包**。
- **建议修复方案**：待 `CR-01`~`CR-04` 修复发布新 wheel 后，将 Ubuntu 预检清单更新至新版 wheel 并纳入 `wheel_table_guard.py`。
- **验收条件**：Ubuntu 预检固定新版 SHA-256 并执行桌高防护安装态验证。

### `CR-10` [S2] 实验模板的 `env_guard.py` 硬编码 venv 目录名与本机绝对路径
- **证据类型**：【本轮独立实测】
- **文件与行号**：[env_guard.py](file:///C:/Robotic/shared/env_guard.py#L53-L89)、[env_guard.py](file:///C:/Robotic/shared/env_guard.py#L138)、[create.py](file:///C:/Robotic/apps/experiments/create.py#L13)
- **触发条件**：用户使用任意非 `.venv`/`venv` 命名的虚拟环境（如 `venv_clean_102`）运行 `create.py` 或独立项目的 `run.py`。
- **预期 vs 实际**：预期任何合法隔离 venv 均可运行；实际返回退出码 **`2`** 并打印 `C:\AGY\Miniconda3\envs\msdk\python.exe` 等本机私有路径。改用 `.venv` 后立即全部通过（`joint=0`/`pinch=0`/`replay=0`）。
- **影响**：严重降低跨机器/新用户的开箱可移植体验。
- **建议修复方案**：独立实验包内使用轻量环境校验（检测 `sys.prefix != sys.base_prefix` 或所需依赖存在），不复制带本机路径硬编码的主仓 `shared/env_guard.py`。
- **验收条件**：任意命名的虚拟环境均可正常生成并执行 3 类模板。

### `CR-11` [S2] `robot_core` 仍混装 41.6% Alicia-M 代码，遗留 `robot_pack.py` 与导出脚本未收口
- **证据类型**：【静态分析推断】
- **文件与行号**：[alicia_workspace.py](file:///C:/Robotic/packages/robot_core/robot_core/alicia_workspace.py#L14-L20)、[robot_pack.py](file:///C:/Robotic/apps/studio/robot_pack.py#L70-L72)、[robot_pack.py](file:///C:/Robotic/apps/studio/robot_pack.py#L173-L178)、[main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L2500-L2545)
- **风险说明**：`alicia_workspace.py` 硬编码 `package != root / "packages/robot_core/robot_core"`；`robot_pack.py` 退出仍默认停泊且 `safe_park()` 发送 `gripper=900.0`；`main_window.py` 导出脚本仍直接 `import studio.*` 且 `finally:` 强行松爪停泊。
- **建议修复方案**：先在文档/入口标明 `robot_pack.py` 与导出脚本的遗留风险并移除默认松爪停泊；中长期将 Alicia-M 专属模块拆分为可选子包或插件包。
- **验收条件**：遗留入口不再在异常退出时自动松爪/停泊；核心通用层与单机实现边界清晰。

### `CR-12` [S2] `TrajectoryPlanner.plan_cartesian` 放行 `NaN` 规划参数与 `alicia_scene` 缺 `grid_step_m` 校验
- **证据类型**：【本轮独立实测】
- **文件与行号**：[trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L171)、[trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L225-L242)、[alicia_scene.py](file:///C:/Robotic/packages/robot_core/robot_core/alicia_scene.py#L52-L56)
- **预期 vs 实际**：
  - `arch_clearance_m=NaN` 与 `step_m=NaN` 在 `plan_cartesian` 中均返回 **`ok=True, reason=""`**（`CE-PLAN-03`）；
  - `safety_block_enabled=False` 时有限桌下目标 `z=-0.05 m` 返回 `ok=True`（注意：这可能是教学调试意图，但应明确记录并防误用于真机）；
  - `alicia_scene.build_workbench_model` 中 `work_zone.grid_step=0.0` 被静默放行（`CE-CFG-05`）。
- **建议修复方案**：在 `plan_cartesian` 入口显式校验 `arch_clearance_m`、`step_m`、`max_step_jump_deg` 为正有限数；在 `build_workbench_model` 中校验 `work_zone` 边界与正 `grid_step_m`。
- **验收条件**：上述 `NaN`/零值输入均明确返回 `ok=False` 或抛 `ValueError`。

### `CR-13` [S3] `051` 可复现构建未锁定 `setuptools` 版本
- **证据类型**：【本轮独立实测】（[audit.ps1](file:///C:/Robotic/runtime_logs/r06_051/audit.ps1#L9-L11)）
- **实测结果**：`audit.ps1` 复用了原 `build_env`。本轮从全新 `venv_builder`（`setuptools 79.0.1`）构建时，即使设 `SOURCE_DATE_EPOCH=1797811200`，生成 SHA-256 为 `a6f1ea4b...`（原件 `11e5cbcc...` 由 `setuptools 84.2.1` 生成）。内部 29 个源码与配置负载**逐字节一致**，差异仅在 `dist-info/WHEEL` 的 `Generator:` 行与 `RECORD`。
- **建议修复方案**：在 `build` 说明中显式固定 `setuptools==84.2.1` 与 `wheel==0.48.0`（或使用 `pip install --upgrade` 安装缓存中确切版本）以真正证明可独立复现构建。
- **验收条件**：全新构建器按锁版本重建的 wheel 与归档产物 SHA-256 完全一致。

### `CR-14` [S3] `051` 升级测试脚本 `upgrade.ps1` 存在 `{}` 空配置盲区
- **证据类型**：【本轮独立实测】（[upgrade.ps1](file:///C:/Robotic/runtime_logs/r06_051/upgrade.ps1#L40-L50)）
- **说明**：`upgrade.ps1` 在验证 `1.0.1 → 1.0.2` 时传入 `safety_limits = '{}'`，因此 `1.0.2` 仅命中了 `workspace_fence` 报错，未能证明升级确实修复了“有效安全配置 + 损坏工作台桌高”缺陷。本轮已补跑有效配置升级对照并确认 `1.0.2` 确已生效。
- **建议修复方案**：后续升级测试始终同时测试“空安全配置”与“有效安全配置 + 损坏桌高”。

### `CR-15` [S3] 轻微一致性与工程质量项
- **证据类型**：【静态分析推断】+【本轮独立实测】
  1. `safety_guard.py:329-341`：首处指尖触发 `FINGERTIP_TABLE_FLOOR` 后直接 `break`，未把另一侧更低的指尖加入 `clearances_mm`，导致 `rep.min_clearance_mm` 偏乐观。
  2. `alicia_controller.py:73` 与 `synria_tactile.py:87`：核心包内残留 `COM7`/`COM9` 字面量默认值。
  3. `apps/experiments/templates/replay.py:30-42`：硬编码 `mock_arm`/`mock_seven`、`pinch` 关节目标与夹爪目标 `500`，扩展新模板需改源码。

---

## 7. Codex 原有测试的覆盖盲区对照

| 既有测试/脚本 | 已覆盖且有效 | 本轮发现的盲区 |
| :--- | :--- | :--- |
| [test_table_guard.py](file:///C:/Robotic/packages/robot_core/tests/test_table_guard.py) | 完整覆盖工作台 YAML 损坏/重复键/`NaN`/权限异常、合法负/零桌高、首处碰撞不掩盖 `NaN`、FK 初始化失败阻断 SDK。 | 未测：① 指尖微抬+腕部穿桌绕过 `WRIST_TABLE_COLLISION`（`CR-01`）；② `apply_workspace_bounds` 不相交区间倒置（`CR-02`）；③ `sanitize_mit_gains`/`check_and_clamp_joints_deg`/`inspect_mujoco_runtime` 的 `NaN` 与腕部（`CR-03`）；④ `read_limits` 关系校验与 `±50m`（`CR-04`）；⑤ `arch_clearance_m`/`step_m=NaN`（`CR-12`）。 |
| [wheel_table_guard.py](file:///C:/Robotic/packages/robot_core/tests/wheel_table_guard.py) | 正确覆盖安装态隔离、文件读写与失败阻断。 | 同上，未包含 `CR-01`~`CR-04` 反例。 |
| [upgrade.ps1](file:///C:/Robotic/runtime_logs/r06_051/upgrade.ps1) | 验证了 `1.0.1→1.0.2` 原地升级与 `pip check`。 | 用空 `{}` 做 `safety_limits`，未真正触达 `table_z_offset_m` 校验路径（`CR-14`）。 |
| [audit.ps1](file:///C:/Robotic/runtime_logs/r06_051/audit.ps1) | 严谨校验了 `RECORD`、源码、安装目录与 `046` diff。 | 复用了原有 `build_env` 未锁定构建器版本号（`CR-13`）。 |
| [verify_ubuntu_wheel.py](file:///C:/Robotic/packages/robot_core/tests/verify_ubuntu_wheel.py) | 平台门控与清单哈希机制严谨。 | 仍固定在 `1.0.1`（`046`），未跟进 R06（`CR-09`）。 |

---

## 8. 当前架构债务与跨平台风险

1. **安全逻辑多源分散**：`safety_config.py`（缺少关系校验）、`mujoco_dry_run.py`（关系校验较全）、`grasp_pose_estimator.py`（缺桌高回退 `0.0`）、`sim_workers.py`（`wb.get(..., 0.0)`）并存，修改一处无法保证全仓一致。
2. **核心包“名通用、实单机”**：`robot_core` 41.6% 为 Alicia-M 代码，长期将拖慢第二台机械臂（如 FR3 / YAM / SO-101）接入。
3. **Ubuntu 迁移现实障碍**：除 `verify_ubuntu_wheel.py` 停在 `1.0.1` 外，还缺 Linux 版 `numpy/scipy/pyyaml` wheelhouse 与原生 Ubuntu 实测；`env_guard.py` 命名限制与 Windows 路径提示会妨碍外部用户。
4. **实验模板的长期维护成本**：每次生成实验都复制 6–9 个运行/校验脚本文件，缺少统一版本号与升级策略。
5. **未提交工作树过重**：`235` 条未提交/未跟踪改动横跨多个里程碑（P0/P1/P2/M3/M4/R06），仅凭 Git HEAD `ba76d19` 已完全无法重建当前系统状态。

---

## 9. 建议修复顺序（最小改动路线）

1. **第一批（阻断级安全修复，先于一切打包/真机）**：
   - 修 **`CR-01`（S0）**：分离指尖/腕部净空与向上脱离判据，修复 `None -> 999.0` 隐患。
   - 修 **`CR-02`（S1）**、`CR-03`（S1）：补齐 `apply_workspace_bounds` 交集/反转/负净空检查，`sanitize_mit_gains`/`check_and_clamp_joints_deg`/`inspect_mujoco_runtime` 的 `NaN` 与腕部检查。
   - 修 **`CR-04`（S1）**、`CR-07`（S1）：统一 `read_limits` 与 `SafetyGuard` 校验原语，迁移 `grasp_pose_estimator.py`（及 `sim_workers.py`）复用 `read_workbench`。
2. **第二批（控制器与执行一致性）**：
   - 修 **`CR-05`（S1）**：`stream_joint_path` 启动前与 `safety` 变更时复检 FK。
   - 修 **`CR-06`（S1）**：普通 `_execute_firmware_move` 复用统一的新鲜度反馈检查。
   - 清理 **`CR-11`** 中 `robot_pack.py` 与导出脚本的默认停泊/松爪风险。
3. **第三批（发布、版本与跨平台）**：
   - 修 **`CR-12`（S2）**、**`CR-15`（S3）**。
   - 依据 **`CR-08`** 提升版本号（建议 `2.0.0`），锁定构建工具版本（**`CR-13`**），补齐有效配置升级测试（**`CR-14`**），同步更新 **`CR-09`** `verify_ubuntu_wheel.py`。
   - 优化 **`CR-10`**：让独立实验项目支持任意名称 venv 并移除本机绝对路径提示。

---

## 10. 需要负责人决策的事项

1. **版本号策略（`CR-08`）**：修复 `CR-01`~`CR-07` 后，`robot-core` 应直接升级为 **`2.0.0`**（严格 SemVer，承认 `SafetyGuard` 必填 `table_z_m` 为破坏性变更），还是在 `1.1.0` 中临时恢复带弃用警告的兼容构造？
2. **`safety_block_enabled=False` 与物理桌高量程边界**：是否允许教学/仿真入口将 `safety_block_enabled=False` 用于桌下轨迹测试？以及 `table_z_offset_m` 的合理物理量程应设为多少（例如 `[-1.0, 1.0] m`）？
3. **工作树基线冻结**：当前已有 **235** 条未提交/未跟踪改动，是否安排一次受控的 Git 分批提交或归档快照，以便后续可追溯与独立复核？
4. **真机与 P3 启动前提**：是否确认在 **`CR-01`~`CR-07` 全部修复并经过第二方独立复核**、且现场完成相机序列号/安装版本核验前，继续冻结 P3 与真机实验？
5. **协作分工模式**：鉴于 032–051 多为 Codex 自开发自签收，建议后续关键安全卡恢复**“一方开发、另一方独立审查签收”**机制，避免同源假设盲区。

---

## 最终审查判定

- **`050`（[R06_TABLE_GUARD.md](file:///C:/Robotic/docs/reviews/R06_TABLE_GUARD.md)）**：**`C. 不同意原签收，存在必须修复的问题`**（认可配置层阻断 19/19 与合法负/零桌高 4/4 的真实成效，但规划层 `CR-01` S0 绕过 `WRIST_TABLE_COLLISION` 及 `CR-02`~`CR-07` S1 缺口必须先修复）。
- **`051`（[R06_WHEEL_WINDOWS.md](file:///C:/Robotic/docs/reviews/R06_WHEEL_WINDOWS.md)）**：**`C. 不同意原签收，存在必须修复的问题`**（认可 wheel 隔离、源码一致与 `1.0.1→1.0.2` 升级对损坏工作台的阻断效果，但该包原封携带 `CR-01` S0 及 `CR-02`/`CR-03`/`CR-04` S1 缺陷，且存在 `CR-08` SemVer 与 `CR-09` Ubuntu 预检滞后问题，需修复后重发并复核）。
