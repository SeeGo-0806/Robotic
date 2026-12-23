# R06-B2 开发报告：真实控制器工作区切换与取消竞态（离线开发）

- 交接序号：`058` → `059`
- 状态：**待复核 / Codex**（Antigravity 不自行签收）
- 主仓：`C:\Robotic`
- 证据目录：`C:\Robotic\runtime_logs\antigravity_r06b2_058\run_20261223_010028\`
- 运行环境：`C:\AGY\Miniconda3\envs\msdk\python.exe`（Python 3.11，离线 `-I -S -B -X utf8` + `QT_QPA_PLATFORM=offscreen` + 隔离 `TEMP/TMP`）
- 任务依据：[R06_B2_ANTIGRAVITY_DEVELOPMENT_BRIEF.md](R06_B2_ANTIGRAVITY_DEVELOPMENT_BRIEF.md) · [R06_A_ACCEPTANCE_057.md](R06_A_ACCEPTANCE_057.md) · [R06_B_WORKSPACE_057.md](R06_B_WORKSPACE_057.md)

---

## 1. 原始问题与根因分析

在 R06-A 离线签收与 R06-B1 仿真侧防护完成后，真实控制器侧仍存在以下四类核心隐患（均已通过修复前同输入反例 `before_fix.json` 复现）：

1. **在途/排队运动未在工作区切换前禁入并失效**：Studio 切换工作区时直接修改共享 `SafetyGuard`，未阻断 `RealRobotController` 的普通队列入口，也未取消已排队或正在流式执行的 MIT 轨迹。修复前反例 `B2-1`（抬高桌高至 `0.18 m`，起点已违规）在切换后仍继续发送 **121 帧** 并回调 `True`；`B2-2`（起点合规、后续撞桌 `0.190856 m`）切换后仍继续发送 **259 帧** 并回调 `True`。
2. **不相交工作区未拒绝导致围栏反转**：`SafetyGuard.apply_workspace_bounds()` 直接对局部范围与全局围栏取交集，未校验 `nx0 < nx1` 和 `ny0 < ny1`。修复前传入 `[2.0, 3.0]` 后未抛出异常，产生反转围栏 `x_min=2.0 > x_max=0.54`。
3. **缺少工作区代际（`workspace_gen`）准入校验**：跨工作区切换前规划好的旧轨迹仍可被后续队列受理（修复前 `stale_plan_accepted=true`，`reject_reason=null`）。
4. **缺少切换后新鲜反馈校验、姿态重验与软件取消语义区分**：切换完成前未验证新设备采样时间戳/会话号/六轴有限性，未用原始实测关节重新核验新围栏（硬限、软限、FK 桌面净空、笛卡尔围栏），也未在切换结果中明确 `cancel_confirmed`（仅软件取消）与 `physical_stop_confirmed=False`（未证明物理停稳）的边界。

补充说明：开发自测期间发现一处测试注入时钟挂起问题——`test_controller_workspace_transition.py` 注入冻结的 `mono_clock` 时，原 `switch_workspace()` 等待循环仅检查 `self._mono_clock()`，导致死循环。现已改为**同时受注入时钟与真实 `time.monotonic()` 上限约束**，防止异常/冻结时钟源造成永久阻塞。

---

## 2. 修改文件清单及对应职责

### 新增文件（3 个源码/测试 + 本报告）

| 文件 | 职责 |
|---|---|
| `packages/robot_core/robot_core/workspace_transition.py` | 通用、无 UI、无 SDK 的工作区切换契约：`WorkspaceBounds`、`FeedbackSample`、`WorkspaceSwitchResult`、`validate_post_switch_feedback()`（严格校验会话、序号、非重复/非过期/非未来设备时间戳、六轴有限数值与可选停稳速度）。 |
| `packages/robot_core/tests/test_controller_workspace_transition.py` | 12 项确定性并发与故障注入测试，覆盖假 SDK、冻结 `p2044_before` 模型、`Event` 同步、可控时钟、帧数/顺序/回调/队列断言。 |
| `apps/studio/tests/test_studio_workspace_real_gate.py` | 3 项 Studio ↔ 真实控制器工作区切换门禁测试，覆盖失败不持久化/不回退仿真、姿态违规保留更严约束并显式恢复、低于全局桌高夹紧至全局底线、跨切换旧规划拒绝。 |
| `docs/reviews/R06_B2_DEVELOPMENT_REPORT.md` | 本开发报告。 |

### 修改文件（5 个代码 + 3 个文档）

| 文件 | 核心变更 |
|---|---|
| `packages/robot_core/robot_core/safety_guard.py` | 新增 `resolve_workspace_bounds()`（拒绝不相交交集 `nx0 >= nx1 or ny0 >= ny1`）、`get_workspace_snapshot()`、`evaluate_pose_under_workspace()`（基于 `copy.copy(self)` 无副作用校验 `start_error` + `mj_forward` + `check_table_clearance` + `check_cartesian_target`）；`apply_workspace_bounds()` 委托至 `resolve_workspace_bounds()`。 |
| `packages/robot_core/robot_core/command_queue.py` | 新增 `_workspace_gen`、`_motion_blocked`、`_motion_block_reason`、`set_motion_blocked()`、`begin_workspace_switch()`（原子置阻断、递增 `_workspace_gen` 与 `_cancel_gen`、锁外结算待执行 `MOTION_COMMAND_TYPES`）；`enqueue_normal(..., expected_workspace_gen=None)` 增加 `workspace_gen_mismatch` 拒绝；`reset_for_connect()` 同步推进代际并清零阻断。 |
| `packages/robot_core/robot_core/__init__.py` | 导出 `WorkspaceBounds`、`FeedbackSample`、`WorkspaceSwitchResult`、`validate_post_switch_feedback`。 |
| `packages/robot_core/robot_core/alicia_controller.py` | 实现 7 阶段 `switch_workspace()`、可注入 `wall_clock`/`mono_clock`、`workspace_state`/`workspace_fault`/`last_workspace_result`/`active_workspace_snapshot`/`workspace_gen` 属性、`_motion_exec_idle_evt` 与 `_send_gate` 取消确认、`workspace_sync` 高优先级控制命令、`_firmware_move_in_flight` 速度停稳核验、`_poll_once()` 记录 `FeedbackSample`、`HOLDING` 保护、`estop` 通行（`allow_during_workspace_block=True`），并修正等待循环同时受真实 `time.monotonic()` 约束。 |
| `apps/studio/ui_qt/main_window.py` | 维护 `_real_workspace_fault`、`_pending_real_workspace`、`_selected_workspace_id`、`_active_workspace_id`；`_dispatch_joint_or_gripper` / `_dispatch_cartesian` 按 `workspace_state` / `workspace_fault` 拦截并透传规划前捕获的 `workspace_gen`（仅在 `type(raw_ws_gen) is int` 时传递，兼容 `Mock`）；`_apply_active_workspace_to_all`、`_on_top_ws_changed`、`_on_activate_selected_ws`、`_on_fit_table_height` 在真机在线时先走 `real_ctrl.switch_workspace(...)`，失败不持久化 YAML 且不回退仿真。 |
| `packages/robot_core/README.md` | 补充 `workspace_transition.py` 与 `RealRobotController.switch_workspace` 说明。 |
| `docs/experiment_log.md` | 追加 R06-B2 离线开发记录。 |
| `docs/HANDOFF.md` | 交接序号 `058` → `059`，状态更新为 `待复核 / Codex`。 |

未修改任何 `hardware/` 文件、现役标定/安全参数/硬限位、动力学档案、历史验收报告或 Conda 环境。

---

## 3. 架构设计与关键并发时序

### 3.1 锁顺序与防死锁不变量

- **`_ws_switch_lock` → `_lock`**：仅 `switch_workspace()` 获取 `_ws_switch_lock`，避免并发切换相互穿插；`_lock` 始终为短临界区叶锁，**绝不跨越 SDK I/O 或用户回调持有**。
- **`_send_gate`**：仅包裹「单次失效检查 + 单次底层 SDK 发送」，确保 `cancel_motion()` / Phase 2 一旦获取并释放 `_send_gate`，不存在仍在发帧中的旧发送调用。
- **`_motion_exec_idle_evt`**：`_execute_firmware_move()` 与 `_execute_stream_path()` 在执行期间清除该事件，并在 `finally:` 中（**早于** `complete_command()` 调用用户回调）置位，因此用户回调内重入 `cancel_motion()` 或 `switch_workspace()` 不会死锁。
- **双时钟有界等待**：Phase 2 取消等待和 Phase 5 反馈轮询同时比较注入的 `_mono_clock()` 与真实 `time.monotonic()`，取更早到期的剩余预算，杜绝时钟冻结导致无限等待。

### 3.2 `switch_workspace()` 七阶段时序

1. **Phase 1（禁入与失效）**：置 `_cancel_traj_evt`，调用 `_cmd_queue.begin_workspace_switch("workspace_switching")` 原子阻断新普通运动、递增 `workspace_gen` 与 `cancel_gen`、在锁外结算全部排队中的 `MOTION_COMMAND_TYPES`；置 `_workspace_state = "SWITCHING"`；结算活跃抓取/释放命令并停止 `APPROACHING`/`PROBING`/`RELEASING`，**保留 `HOLDING` 持物状态且不下发松爪帧**。
2. **Phase 2（软件取消确认）**：在 `cancel_timeout_s` 内等待 `_send_gate` 与 `_motion_exec_idle_evt`。超时即进入 `FAULT / CANCEL_TIMEOUT`，**不提交新围栏、不恢复运动**（`cancel_confirmed=False`, `bounds_committed=False`, `motion_enabled=False`）。
3. **Phase 3（候选围栏无副作用校验）**：调用 `self.safety.resolve_workspace_bounds(...)`。失败则保持旧围栏不变并返回 `FAULT / INVALID_BOUNDS`。
4. **Phase 4（离线与会话变化判定）**：若未连接且会话未变，则提交已校验围栏、保持 `state="DISCONNECTED"` 与 `motion_enabled=False`；若切换期间会话 ID 改变或设备断开，分别返回 `SESSION_CHANGED` 或 `DISCONNECTED` 且不提交。
5. **Phase 5（新鲜设备反馈校验）**：投递高优先级 `workspace_sync`（工作线程存活时）或调用 `_poll_once(include_pose=False)`，经 `validate_post_switch_feedback()` 严格验证：
   - 拒绝缺失（`FEEDBACK_MISSING` / `FEEDBACK_NOT_NEW`）、旧会话（`FEEDBACK_STALE_SESSION`）、缺失/非正设备时间戳（`FEEDBACK_TIMESTAMP_MISSING`，不接受主机轮询时间冒充）、重复/倒退（`FEEDBACK_REPEATED`）、过期（`FEEDBACK_STALE`）、未来时间（`FEEDBACK_FUTURE`）、维度/NaN/bool 错误（`FEEDBACK_INVALID`）。
   - 若 `_firmware_move_in_flight=True` 且最大关节速度 `> 2.0°/s` 或速度缺失/无效，返回 `FIRMWARE_STOP_UNCONFIRMED` 并保持禁入。
6. **Phase 6（原始实测姿态核验）**：在 `_scene_lock` 下调用 `self.safety.evaluate_pose_under_workspace(fk_model, fk_data, q_rad, resolved)` 检查硬限、软限、FK 桌面净空及笛卡尔围栏；异常返回 `POSE_CHECK_ERROR` 且不提交。
7. **Phase 7（原子提交与结果语义）**：二次核对会话与连接状态后调用 `apply_workspace_bounds(...)`。
   - 若 `pose_ok=False`：提交已校验的新围栏（避免回退至更松旧围栏），返回 `FAULT / POSE_VIOLATION`，`bounds_committed=True`, `motion_enabled=False`，不自动移动、不自动松爪。
   - 若 `pose_ok=True`：以实测角重锁 `_latched_target_deg`，置 `ACTIVE`、清除 `_firmware_move_in_flight` 与 `_cancel_traj_evt`、解除队列阻断，仅接受新 `workspace_gen` 的后续请求；**始终 `physical_stop_confirmed=False`**。

---

## 4. 工作区切换与失败恢复机制

- **禁止自动恢复与重放**：任何切换失败（`CANCEL_TIMEOUT`、`INVALID_BOUNDS`、`FEEDBACK_*`、`FIRMWARE_STOP_UNCONFIRMED`、`POSE_CHECK_ERROR`、`POSE_VIOLATION`、`SESSION_CHANGED`）均置 `_workspace_state="FAULT"`（或断开时 `"DISCONNECTED"`）并保持 `_motion_blocked=True`，不会自动重试或重放旧指令。
- **更严围栏不回退**：`POSE_VIOLATION` 时新候选本身是合法且与全局围栏有有效交集的工作区，故提交新围栏并保持禁入，等待操作者处理姿态后显式重新请求合法工作区切换。
- **显式恢复**：恢复路径唯一——外部在条件满足后再次显式调用 `switch_workspace(...)`，通过 Phase 1–7 校验（含新鲜设备反馈与姿态合规）后才解除阻断并推进到新的 `workspace_gen`。
- **Studio 侧状态分离**：`main_window.py` 区分 `_selected_workspace_id`（用户尝试的目标）与 `_active_workspace_id`（控制器实际已提交的围栏）；仅 `sr.ok=True` 时调用 `ws_mgr.set_active(..., save_yaml=True)`。
- **明确区分全局桌面底线与合法工作区高度**：合法工作区若配置低于 `global_table_z_m`，由 `resolve_workspace_bounds()` 夹紧到 `global_table_z_m`（如 `-0.10 -> 0.0`）；从临时高台面工作区 `"high"` (`0.18 m`) 显式切回合法工作区 `"safe"` (`0.02 m >= global_table_z_m=0.0`) 时，通过姿态与反馈重验后应用 `0.02 m`。

---

## 5. 修复前后的同输入反例对照

输入与复现脚本：`C:\Robotic\runtime_logs\antigravity_r06b2_058\run_20261223_010028\repro_b2_compare.py`（通过 `p202_045/matrix.py` 执行，前后均确认 `BLOCKED []`）。原始 JSON：`before_fix.json` 与 `after_fix.json`。

| 用例 | 指标 | 修复前 (`before_fix.json`) | 修复后 (`after_fix.json`) |
|---|---|---|---|
| `B2-1`（起点在 `0.18 m` 下已违规，切换后继续流式发帧） | `frames_at_switch` / `frames_after_switch` / `total` | `1` / **`121`** / `122` | `1` / **`0`** / `1` |
| `B2-1` | `callbacks` | `[true]` | `[false]` |
| `B2-1` | 切换状态 / 错误码 / 提交 / 运动使能 | `LEGACY_NO_GATE` / `NONE` / `true` / `true` | `FAULT` / `POSE_VIOLATION` / `true` / `false` |
| `B2-1` | `cancel_confirmed` / `physical_stop_confirmed` | 未提供 | `true` / `false` |
| `B2-2`（起点距 `0.190856 m` 余量安全、后续路径撞桌） | `frames_at_switch` / `frames_after_switch` / `total` | `1` / **`259`** / `260` | `1` / **`0`** / `1` |
| `B2-2` | `callbacks` | `[true]` | `[false]` |
| `B2-2` | 切换状态 / 错误码 / 提交 / 运动使能 | `LEGACY_NO_GATE` / `NONE` / `true` / `true` | `ACTIVE` / `NONE` / `true` / `true` |
| `B2-2` | `cancel_confirmed` / `physical_stop_confirmed` | 未提供 | `true` / `false` |
| `Case 3`（不相交工作区 `[2.0, 3.0]`） | 是否抛出异常 / `x_min, x_max` / 反转 | `false` / `2.0, 0.54` / **`true`** | `true`（`工作区与全局安全围栏无有效交集`） / `-0.42, 0.54` / **`false`** |
| `Case 4`（跨工作区切换旧规划准入） | `stale_gen` / `stale_plan_accepted` / `reject_reason` | `null` / **`true`** / `null` | `0` / **`false`** / `workspace_gen_mismatch` |

---

## 6. 实际假驱动发帧与回调证据

以下关键行为均在 `test_controller_workspace_transition.py`（12/12）与 `test_studio_workspace_real_gate.py`（3/3）中对真实假驱动 `mit_frames`、`state_frames`、回调序列、队列长度及控制器状态直接断言：

- **空闲切换（在线/离线）**：`mit_frames == []`、`state_frames == []`；在线需新鲜反馈并置 `ACTIVE`，离线 `bounds_committed=True` 且 `motion_enabled=False`。
- **满载队列 + 高优先级急停**：`queue_maxsize=2` 时第 3 条返回 `queue_full`；切换清空 2 条并回调 `[("a", False), ("b", False)]`、`cancelled_queued == 2`；再次填满后 `estop()` 仍入高优先级控制队列并结算 `[("c", False), ("d", False)]`，`mit_frames == []`。
- **已出队未发送首帧**：出队后切换再进入 `_execute_stream_path()`，返回 `False`，`mit_frames == []`、`state_frames == []`，回调 `[False]`。
- **MIT 流式切换双反例**：第 1 帧阻塞期间切入 `SWITCHING`，放行后 `len(mit_frames) == 1`、回调 `[False]`、`cancel_confirmed=True`、`physical_stop_confirmed=False`。
- **POS 发送阻塞取消超时**：`on_set_state` 阻塞时切换返回 `CANCEL_TIMEOUT`（`cancel_confirmed=False`、`bounds_committed=False`、`motion_enabled=False`、旧 `table_z_m=0.0` 不变）；放行后迟到 `True` 仍回调 `[False]` 且不覆盖 `_latched_target_deg`。
- **末帧与完成回调之间切换**：重复 `complete_command(cmd, True, succeeded=True)` 仅回调一次 `[False]`，迟到成功被忽略。
- **回调重入与重复回调**：在 `on_done` 内重入 `cancel_motion()` 与 `switch_workspace()` 无死锁，回调总次数 `1`。
- **连续 A→B→C 切换与旧代际拒绝**：`workspace_gen` 单调递增；旧代际 `0` 被拒（`workspace_gen_mismatch`），新代际通过。
- **11 类异常反馈矩阵**：`missing_no_prior`→`FEEDBACK_MISSING`、`missing_after_prior`→`FEEDBACK_NOT_NEW`、`missing_ts`/`zero_ts`→`FEEDBACK_TIMESTAMP_MISSING`、`repeated_ts`→`FEEDBACK_REPEATED`、`stale_ts`→`FEEDBACK_STALE`、`future_ts`→`FEEDBACK_FUTURE`、`len5`/`len7`/`nan`/`bool`→`FEEDBACK_INVALID`，均不提交围栏且保持禁入。
- **会话变更 / 断连重连 / 非法参数**：`nan_z`、`disjoint` 返回 `INVALID_BOUNDS`；切换期间 `_session_id` 变化返回 `SESSION_CHANGED`；`disconnect`→`DISCONNECTED`→`reset_for_connect()` 递增 `workspace_gen` 并清空旧队列。
- **`HOLDING` 保护与组合动作阻断**：合法切换与 `FAULT` 期间均保留 `_force_ctrl.state == "HOLDING"` 且 `state_frames == []`、`mit_frames == []`；`FAULT` 下 `_step_adaptive_gripper_once()` 返回 `None` 不发帧；组合 `send_joint_target(..., gripper=900.0)` 在 `FAULT` 下拒绝，显式合法恢复后仅接受新请求。
- **非 S 曲线固件运动在途（新增自设计反例）**：`_firmware_move_in_flight=True` 且速度 `0.2 rad/s`（≈`11.46°/s > 2.0°/s`）返回 `FIRMWARE_STOP_UNCONFIRMED` 并保持禁入；速度归零后显式重试切换成功。

---

## 7. 全部测试命令、输出与通过情况

工作目录：`C:\Robotic\runtime_logs`；命令前缀：`C:\AGY\Miniconda3\envs\msdk\python.exe -I -S -B -X utf8`（环境变量 `QT_QPA_PLATFORM=offscreen`、`PYTHONUTF8=1`、`PYTHONDONTWRITEBYTECODE=1`、`TEMP=TMP=$out`）。日志均保存于 `$out = C:\Robotic\runtime_logs\antigravity_r06b2_058\run_20261223_010028\`。

| 检查项 | 命令/入口 | 结果 | `BLOCKED []` | 日志文件 |
|---|---|---|---|---|
| R06-B2 核心切换与并发 | `p202_045/matrix.py packages/robot_core/tests/test_controller_workspace_transition.py` | **12/12 OK** (1.440s) | 是 | `new_ctrl_ws.out/err.txt` |
| R06-B2 Studio 真实控制器门禁 | `p202_045/matrix.py apps/studio/tests/test_studio_workspace_real_gate.py` | **3/3 OK** (0.902s) | 是 | `new_studio_ws.out/err.txt` |
| 同输入修复后对照 | `p202_045/matrix.py runtime_logs/antigravity_r06b2_058/run_20261223_010028/repro_b2_compare.py` | **exit 0** | 是 | `after_fix.out/err.txt`、`after_fix.json` |
| 控制器基线 `all` | `../packages/robot_core/tests/controller_baseline.py --group all` | **18/18 OK** (3.179s) | N/A | `reg_cb_all.txt` |
| 控制器基线 `edges` | `../packages/robot_core/tests/controller_baseline.py --group edges` | **12/12 OK** (1.977s) | N/A | `reg_cb_edges.txt` |
| 控制器回归 `regression` | `../packages/robot_core/tests/controller_baseline.py --group regression` | **44/44 OK** (2.376s) | N/A | `reg_cb_regression.txt` |
| 队列独立隔离 | `../packages/robot_core/tests/controller_baseline.py --queue-only` | **passed=true** (`loaded: []`) | 内置 `blocked: []` | `reg_cb_queue_only.txt` |
| 动力学与 FK 复算 | `../packages/robot_core/tests/controller_baseline.py --dynamics r06b2_dyn_final --core-fixture p2044_before` | **PASS**（1,501 帧，`fd_max_nm=1.07e-10`） | N/A | `reg_cb_dynamics.txt` |
| 桌面脱离恢复 | `p202_045/matrix.py packages/robot_core/tests/test_table_recovery.py` | **18/18 OK** (0.071s) | 是 | `reg_test_table_recovery.txt` |
| 桌高配置防护 | `p202_045/matrix.py packages/robot_core/tests/test_table_guard.py` | **11/11 OK** (0.613s) | 是 | `reg_test_table_guard.txt` |
| 静态架构边界 | `p202_045/matrix.py packages/robot_core/tests/test_architecture_boundaries.py` | **7/7 OK** (0.189s) | 是 | `reg_test_architecture_boundaries.txt` |
| 动作结果契约 | `p202_045/matrix.py packages/robot_core/tests/test_action_result.py` | **26/26 OK** (0.007s) | 是 | `reg_test_action_result.txt` |
| 退出与清理策略 | `p202_045/matrix.py packages/robot_core/tests/test_shutdown_policy.py` | **12/12 OK** (0.042s) | 是 | `reg_test_shutdown_policy.txt` |
| 夹爪完成语义 | `p202_045/matrix.py packages/robot_core/tests/test_alicia_gripper_semantics.py` | **12/12 OK** (0.016s) | 是 | `reg_test_alicia_gripper_semantics.txt` |
| Alicia 队列桥接 | `p202_045/matrix.py packages/robot_core/tests/test_alicia_queue_bridge.py` | **7/7 OK** (0.261s) | 是 | `reg_test_alicia_queue_bridge.txt` |
| 设备必需项声明 | `p202_045/matrix.py packages/robot_core/tests/test_device_requirements.py` | **11/11 OK** (0.003s) | 是 | `reg_test_device_requirements.txt` |
| robot_core 核心 | `p202_045/matrix.py packages/robot_core/tests/test_robot_core.py` | **3/3 PASS** | 是 | `reg_test_robot_core.txt` |
| Studio 运动门禁 | `p202_045/matrix.py apps/studio/tests/test_studio_motion_gate.py` | **8/8 OK** (0.314s) | 是 | `reg_test_studio_motion_gate.txt` |
| Studio 仿真工作区切换 (B1) | `p202_045/matrix.py apps/studio/tests/test_workspace_transition.py` | **5/5 OK** (1.149s) | 是 | `reg_test_workspace_transition.txt` |
| Studio 抓取与安全 | `p202_045/matrix.py apps/studio/tests/test_grasp_and_safety.py` | **3/3 PASS** | 是 | `reg_test_grasp_and_safety.txt` |
| Studio V4 模块 | `p202_045/matrix.py apps/studio/tests/test_v4_modules.py` | **11/11 CASE_OK** | 是 | `reg_test_v4_modules.txt` |
| 050 兼容探针 | `p202_045/matrix.py runtime_logs/r06_050/probe.py` | **exit 0**（摘要不变） | 是 | `reg_probe_050.txt` |
| 056 兼容对照 | `OLD054=yes` 与默认模式跑 `runtime_logs/r06a_056/compat.py` | **PASS**（`changes ['j1_4', 'j2_4']`，`056` 摘要 `a24f63368b166889baec5495006cb4e3ca68f216128821665cf41645f3971e26` 不变） | 是 | `reg_old054.txt`、`reg_compare054.txt` |

---

## 8. 兼容性及潜在性能影响

- **向后兼容**：
  - `RealRobotController.__init__()` 仅新增可选关键字参数 `wall_clock` / `mono_clock`（默认 `time.time` / `time.perf_counter`），不破坏现有构造调用。
  - `send_joint_target`、`stream_joint_path`、`start_adaptive_grasp`、`release_adaptive_grasp`、`run_custom_task` 新增可选关键字参数 `workspace_gen: Optional[int] = None`；未传时保持兼容（仍受 `motion_blocked` 约束）。
  - `main_window.py` 仅在 `type(raw_ws_gen) is int` 时向控制器传递 `workspace_gen`，兼容现有 `Mock` 桩对象。
- **跨平台与可移植性**：`workspace_transition.py` 仅依赖标准库与 `numpy`/`robot_core.safety_config`，无 PySide6/Studio/SDK/Windows 专用路径依赖，可直接复用于 Ubuntu 与未来其他机械臂适配器。
- **性能影响**：常态无切换时，每次普通入队仅多一次锁内整型比较与布尔判定；切换期间仅执行一次高优先级 `workspace_sync` 读样与一次单姿态 MuJoCo FK 核验，不影响正常 100 Hz MIT 控制循环频率。

---

## 9. 现役标定与安全配置完整性核验

基于 `C:\Robotic\runtime_logs\r06a_056\hardware.json`（11 份受保护文件）在开发前后计算 SHA-256：

- 基线：`hashes_before.json`（`HARDWARE_MISMATCHES=0`）
- 完成后：`hashes_after.json`（**`HARDWARE_COUNT=11`、`HARDWARE_MISMATCHES=0`**）
- 工作树增量核对（`git status --short -uall`）：`before=256`、`after=259`，唯一新增的未跟踪源码/测试文件即第 2 节列出的 3 份文件，无无关改动或清理。

---

## 10. 未完成项、未验证风险与后续接口建议

### 未验证风险（严禁将本报告视为真机或全平台放行）

1. **物理停稳未证实**：`cancel_confirmed=True` 仅代表软件发送闸门与执行循环已退出，**绝不等于机械臂物理停稳**（`physical_stop_confirmed` 恒为 `False`）。
2. **真实固件内部停止行为未测**：真实 Alicia-M FW108 在 PV/POS/MIT 模式下对取消指令的惯性/制动距离未在真机上验证。
3. **真实设备时钟域与抖动未测**：`validate_post_switch_feedback()` 的设备时间戳校验目前仅在可控假时钟下验证，真实串口/固件时间戳单位、跳变、漂移与断帧行为待实机核查。
4. **完整 Qt 事件循环与 UI 交互未测**：本轮 `main_window.py` 验证为 `offscreen` 单元测试与桩方法直调，未启动完整图形窗口或与真实串口联调。
5. **Ubuntu 与 P3 未开展**：按负责人要求保留 Ubuntu 移植验收，暂不进入 P3 真机实验。
6. **未构建新 wheel**：本轮按任务边界仅修改工作树并做离线验证，未打包或发布新的 `robot-core` wheel 版本。

### 对 R06-B3 / R06-B4 的接口预留建议

- **R06-B3（MIT 逐帧执行安全复检）**：可在 `_execute_stream_path()` 每次 `_send_gate` 发帧前复用 `SafetyGuard.check_fk_pose_safety()` 与当前 `active_workspace_snapshot`；工作区代际失效判定（`workspace_gen`）已就绪。
- **R06-B4（POS 降级保护）**：可继续复用 `_firmware_move_in_flight` 标志与 `validate_post_switch_feedback(..., require_settled_vel=True)` 接口，约束固件级运动在未确认速度归零前不得切换到新工作区。

### 回退范围

如需单独回退 R06-B2：删除第 2 节列出的 3 个新增代码/测试文件，并恢复 `safety_guard.py`、`command_queue.py`、`__init__.py`、`alicia_controller.py`、`main_window.py` 及对应文档增量即可，不影响 R06-A 硬限位、R06-B1 仿真工作区切换及任何现役配置。
