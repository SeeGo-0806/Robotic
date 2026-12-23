# P0-03C 开发交付报告：异常退出、急停与资源清理

- **任务卡号**：P0-03C（交接 021 → 022）
- **日期**：2026-12-19
- **执行方**：Antigravity（主开发）
- **复核方**：Codex（待独立复核）
- **主仓路径**：`C:\Robotic`
- **当前状态**：027 第三轮复核退回修订完成，待 Codex 最终独立复核与正式签收（未签收，未触碰 P0-03D、未连接真机、未提交 Git）

---

## 1. 修复前现状实测轨迹（离线假设备复现）

按任务书第 1 节要求，在修改任何代码前先于 `C:\Robotic\runtime_logs` 下用 `msdk` 实测了 020 工作树的真实入口行为：

| 序号 | 实测路径 | 实测结果（修复前） | 风险定性 |
|---|---|---|---|
| 1 | `RobotPlatform.estop()`（`gripper.stop_force_control` 抛 `RuntimeError`） | 异常直接中断，`arm.estop.called == False` | 夹爪软件异常导致机械臂急停被完全跳过 |
| 2 | `RobotPlatform.disconnect()`（`gripper.stop_force_control` 抛 `RuntimeError`） | `grip2.disconnect.called == False`，异常被 `except Exception: pass` 静默吞掉 | 早期清理失败跳过同设备后续断开且无错误记录 |
| 3 | `RobotPlatform.__exit__`（正常离开 `with` 块，未请求停泊且夹爪处于 `HOLDING`） | `arm.disconnect(park_first=True)` 被直接调用 | 未请求即停泊，且在持物态下触发停泊（旧 `_safe_park` 还会发送 `gripper=900.0` 导致掉物） |
| 4 | `RealRobotController.disconnect(park_first=False)`（SDK 工作线程阻塞 5s） | 3.00s 超时返回后 `thread_alive=True`，但 `ctrl._thread=None`、`is_connected=False`、`status_msg="真机已断开"` | 丢弃活跃阻塞线程句柄并误报已断开，后续 `connect()` 可覆盖旧会话并被迟到旧线程污染 |
| 5 | `interactive_hover_console.py` `finally:`（静态核对 + 逻辑审查） | `state["gripper"] < 600.0` 时自动调用 `bot.release(...)`；`perception.close()` 抛错跳过 `predictor.close()`；`hub.stop()` 抛错跳过 `bot.disconnect()`；未确认停泊即打印 `"✓ 已安全停泊并退出。"`；`cmd_worker` 未等待收尾 | 依据开度猜测空手并自动松爪、清理链脆弱、虚假成功提示、线程竞态 |

---

## 2. 改动文件清单与架构设计

| 文件 | 变更类型 | 变更摘要 |
|---|---|---|
| [packages/robot_core/robot_core/shutdown_policy.py](../../packages/robot_core/robot_core/shutdown_policy.py) | 新增 | 纯标准库通用退出与资源清理模块：`ExitReason`、`HoldingStatus`、`TeardownStatus`、`ExitMotionDecision`、`ResourceCleanupRecord`、`ShutdownReport`、`assess_holding_status()`、`evaluate_exit_policy()`、`run_cleanup_steps()`（零 Studio/UI/OS/硬件依赖，与单次动作 `ActionResult` 分离） |
| [packages/robot_core/robot_core/__init__.py](../../packages/robot_core/robot_core/__init__.py) | 修改 | 导出 `shutdown_policy` 全部公共类型与函数 |
| [packages/robot_core/robot_core/platform.py](../../packages/robot_core/robot_core/platform.py) | 修改 | 新增 `request_park_on_exit()`、`inhibit_exit_motion()`、`mark_borrowed()`、`evaluate_exit_decision()`、`shutdown()`、`last_shutdown_result`、`last_estop_errors`；重构 `__exit__`、`disconnect()` 与 `estop()`：默认不自动停泊、按实时状态与持物判定把关、逐设备独立容错、跳过借用设备与共享控制器重复断开、保留原始异常、`estop()` 永不因夹爪异常跳过机械臂急停 |
| [packages/robot_core/robot_core/adapters/alicia_m.py](../../packages/robot_core/robot_core/adapters/alicia_m.py) | 修改 | `AliciaMArmAdapter.safe_park()` 改为 `gripper=None`（去除隐式 `900.0` 松爪）并暴露 `last_disconnect_info`；`AliciaMGripperAdapter` 声明 `shares_arm_controller = True` 避免平台层重复断开 |
| [apps/studio/drivers/real_robot_worker.py](../../apps/studio/drivers/real_robot_worker.py) | 修改 | 引入会话编号 `_session_id`、`_shutdown_incomplete`、`_last_disconnect_info`；`disconnect()` 增加回调重入防自等待保护、有界 `join` 超时后保留 `_thread` 句柄并禁止 `connect()` 覆盖旧会话；`_safe_park(cmd=qcmd)` 使用 `gripper=None` 且由 `shutdown` 控制命令承载取消代际（不清除全局 `_cancel_traj_evt`）；`_worker_loop` 接入与 `finally:` 严格按 `session_id` 隔离，迟到旧线程只关闭自身 `local_robot` 绝不污染新会话 |
| [projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py](../../projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py) | 修改 | 仅改动退出路径与提示：新增 `cleanup_v6_console()`，有界等待 `cmd_worker`，独立容错清理 `hub.stop()` / `perception.close()` / `predictor.close()` / `cv2.destroyAllWindows()` / `bot.disconnect()`，彻底删除 `< 600` 自动松爪，区分 `USER_QUIT` / `WINDOW_CLOSED` / `ESTOP` / `KEYBOARD_INTERRUPT` / `EXCEPTION`，仅在确认停泊且零错误/零未完成句柄时打印成功横幅 |
| [packages/robot_core/tests/test_shutdown_policy.py](../../packages/robot_core/tests/test_shutdown_policy.py) | 新增 | 7 项 `robot_core` 退出策略、持物/过期/开度判定、急停容错、借用设备保护、并发断开与阻塞句柄测试 |
| [apps/studio/tests/test_driver_shutdown_lifecycle.py](../../apps/studio/tests/test_driver_shutdown_lifecycle.py) | 新增 | 5 项生产 `_worker_loop` 退出清理、SDK 阻塞超时与解除收尾、回调重入、满队列关闭与会话隔离测试 |
| [projects/grasp/03_inference_deploy/scripts/test_v6_exit_cleanup.py](../../projects/grasp/03_inference_deploy/scripts/test_v6_exit_cleanup.py) | 新增 | 5 项 V6 窗口关闭、持物拦截、命令线程阻塞、早期清理抛错隔离与正常对照测试 |
| [packages/robot_core/README.md](../../packages/robot_core/README.md) | 修改 | 补充 P0-03C 统一退出策略与 `ShutdownReport` 接口说明 |

---

## 3. 关键场景修复前后对照

| 场景 | 修复前 | 修复后（实测验证） |
|---|---|---|
| 正常退出未请求停泊 | `with bot:` 自动 `park_first=True` | 默认 `park_on_exit=False`，零停泊，`report.ok == True` |
| 正常退出明确请求停泊 + 确认空手 | `_safe_park` 硬编码 `gripper=900.0` | 仅当在线使能空闲、反馈新鲜、无禁止标志且确认空手时允许一次停泊；停泊发送 `gripper=None` 保持当前夹爪目标 |
| 异常 / `KeyboardInterrupt` / `ESTOP` | `estop()` 可被夹爪抛错跳过；异常退出无结构化记录 | 零停泊、零松爪、保留原始异常；`estop()` 必调用 `arm.estop()`，锁存禁止退出运动，`physical_stop_confirmed=False` |
| `HOLDING` / 疑似持物 / 反馈过期 / 仅开度 | V6 开度 `< 600` 自动 `release()`；`__exit__` 照常停泊 | 绝不凭开度/过期缓存判空手，强制 `allow_park=False`、`allow_auto_release=False`、`manual_intervention_required=True` |
| SDK 阻塞 / 工作线程超时 | 丢弃 `_thread`、误报 `"真机已断开"`、可覆盖重连 | 有界等待后保留 `_thread`、`shutdown_incomplete=True`、`TeardownStatus.INCOMPLETE_BLOCKED`，`connect()` 明确拒绝覆盖；解除阻塞后线程干净退出并复位 |
| 回调内重入 `disconnect()` | `Thread.join` 抛 `RuntimeError: cannot join current thread` | 识别当前线程为 worker，排入关闭并置停止位，零死锁、零自等待异常 |
| V6 窗口关闭 / `cmd_worker` 未退出 / 早期清理抛错 | 跳过后续清理、虚假打印 `"✓ 已安全停泊并退出。"` | 窗口关闭零停泊；`cmd_worker` 超时标记 `incomplete_handles` 并禁止停泊；各资源独立 `try/except`；仅确认成功时打印成功横幅 |

---

## 4. 离线回归命令与实测结果

执行目录：`C:\Robotic\runtime_logs`，解释器：`C:\AGY\Miniconda3\envs\msdk\python.exe -B -X utf8`，环境变量：`QT_QPA_PLATFORM=offscreen`，全程零真实硬件连接。

### 4.1 本轮新增 P0-03C 专项测试（17/17 PASS，退出码 0）

- `C:\Robotic\packages\robot_core\tests\test_shutdown_policy.py`：**7/7 OK**
- `C:\Robotic\apps\studio\tests\test_driver_shutdown_lifecycle.py`：**5/5 OK**
- `C:\Robotic\projects\grasp\03_inference_deploy\scripts\test_v6_exit_cleanup.py`：**5/5 OK**

### 4.2 原有 P0-03A + P0-03B 全量回归（146/146 PASS + 触觉 Mock 自检 PASS，退出码 0）

- P0-03A 套件（`test_action_result.py` 26 + `test_alicia_gripper_semantics.py` 12 + `test_device_requirements.py` 11 + `test_architecture_boundaries.py` 7 + `test_robot_core.py` 3 + `test_task_admission.py` 7 + `test_modular_grasp_stack.py` 4 + `p0_03a_review_probe.py` 11 + `p0_03a_revision_probe.py` 4）：**85/85 OK**
- P0-03B 套件（`test_driver_queue_lifecycle.py` 19 + `test_alicia_queue_bridge.py` 7 + `test_grasp_and_safety.py` 3 + `test_v4_modules.py` 13 + `p0_03b_review_probe.py` 10 + `p0_03b_revision_probe.py` 5 + `p0_03b_handoff_probe.py` 4）：**61/61 OK**
- 触觉采集 Mock 自检（`collect_tactile_grasp_bench.py --mock --self-test`）：**PASS**（5 条样本）
- **总计**：**163/163 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。

---

## 5. 兼容性、待架构师决策项、未测风险与回退范围

- **兼容性**：保留 `RobotPlatform.disconnect(park_first=...)`、`RobotPlatform.estop()`、`RealRobotController.disconnect(park_first=...)` 与 P0-03A/B 全部公共签名和既有测试；`RobotPlatform.__exit__` 默认 `park_on_exit=False`（若业务需要正常退出自动停泊，须显式调用 `bot.request_park_on_exit(True)`）。
- **需架构师/负责人确认的硬件级决策（未擅自修改算法）**：
  - 当真实 Alicia-M 处于 `HOLDING` 持物状态发生异常退出或断联时，当前软件层严格做到“不自动松爪、不自动停泊、记录 `manual_intervention_required=True`”，但底层串口断开后电机是否保持抱闸/供力取决于固件与 24V 电源硬件特性；若未来需要“持物异常时不主动断开串口而转入受控人工接管保持态”，建议作为硬件安全策略专项决策。
- **未测风险**：以上均为 Windows `msdk` 离线模拟 SDK/设备测试，未连接真实串口/相机/压触硬件，未在 Ubuntu 实机环境验证；对已进入底层 C/串口驱动内部永久挂起的原生 I/O 调用，Python 层只能做到有界超时、句柄隔离与拒绝重连覆盖，无法强杀操作系统内核态阻塞。
- **回退范围**：可独立撤回新增的 `shutdown_policy.py` 与 3 份 P0-03C 测试，并还原 `platform.py`、`__init__.py`、`alicia_m.py`、`real_robot_worker.py`、`interactive_hover_console.py`、`packages/robot_core/README.md` 的本卡增量，不影响 P0-03A/B 已有验收成果。

---

## 6. 交接 023 首轮复核退回修订记录（C1–C4 修复前后轨迹与全量复测）

针对 Codex 023 首轮复核报告（[P0_03C_ENGINEERING_REVIEW.md](P0_03C_ENGINEERING_REVIEW.md)）及独立探针（[p0_03c_review_probe.py](p0_03c_review_probe.py)，未作任何修改），逐项完成修复与回归：

| 编号 | 修复前轨迹（复现结果） | 根因与修复要点 | 修复后轨迹与验证 |
|---|---|---|---|
| **C1** | `test_estop_during_cleanup`、`test_unresolved_timeout`、`test_missing_arm_timestamp` 均调用 `arm.disconnect(park_first=True)`（预期 `False`） | ① 仅在清理开始时计算一次停泊许可，未在 `arm.disconnect` 前复查清理回调期间发生的 `estop`；② `_record_action_result` 未跟踪 `TIMED_OUT` / `execution_stopped!=TRUE` 未解决动作；③ `arm_ts <= 0` 或非有限/未来时间戳未判为无效。修复：接入 `_is_timestamp_fresh` 严格校验臂反馈时间戳；在 `_record_action_result` 跟踪未解决动作并禁止停泊；清理开始即置 `_shutting_down=True`，并在调用 `arm.disconnect` 前最后一次复查急停/禁止/未解决动作状态 | 3 项探针全部通过；新增回归 `test_08_c1_estop_during_cleanup_unresolved_timeout_and_invalid_timestamps` 覆盖清理中急停、未解决超时及 `0/NaN/Inf/未来` 时间戳 |
| **C2** | `test_repeated_disconnect` 导致臂与相机各断开 2 次；`test_reentrant_shutdown_returns` 在回调内调用 `shutdown()` 阻塞超过 1 秒 | 粗粒度非重入锁包裹全部外部设备调用且未记录同会话已清理集合。修复：建立按会话 `idle/in_progress/completed/incomplete` 状态机，仅在微秒级临界区内持锁、绝不持锁调用外部回调；同线程回调重入立即返回；并发线程通过 `threading.Event` 等待首轮完成并复用结果；记录 `_cleaned_resources` 使重复断开仅各释放 1 次，且部分失败后重试仅收尾未完成资源 | 2 项探针全部通过；强化并发测试 `test_06` 断言所有线程退出且释放次数为 1；新增回归 `test_09_c2_repeated_disconnect_reentrant_callback_and_incomplete_retry` |
| **C3** | `test_sdk_disconnect_failure` 注入 `robot.disconnect` 抛 `OSError`，但 `last_disconnect_info` 仍报 `completed=True, errors=[]` | `_worker_loop` `finally:` 吞掉了 `robot_to_close.disconnect()` 异常，且 `disconnect()` 未合并会话断开错误。修复：按 `session_id` 捕获并保存 `_last_disconnect_errors`，`disconnect()` 退出后如实回传 `completed=False` 与 `errors`，后续重复断开不抹除已有错误 | 探针 `test_sdk_disconnect_failure` 通过；新增回归 `test_06_c3_sdk_disconnect_exception_reported_and_preserved` 覆盖重复断开保留错误 |
| **C4** | `test_live_vision_worker` 中视觉线程 `join` 后仍存活，但 `incomplete_handles=[]` 且关闭了仍在使用的 `perception`/`predictor` 并打印成功退出 | `VisionGraspHub.stop()` 未返回线程退出状态，`cleanup_v6_console()` 未检查 `hub._thread.is_alive()`。修复：`VisionGraspHub.stop(timeout_s=2.0) -> bool` 明确返回是否退出；`cleanup_v6_console()` 检测到视觉线程存活即记录 `"v6.vision_worker"`、禁止停泊、跳过关闭仍在使用的两个插件、继续清理独立资源且不打印成功横幅；同步处理两项静态线索（将线程启动与窗口创建纳入 `main()` 的 `try:` 块；通过 `_pending_exit_reason` 在 `bot.last_shutdown_result` 保留原始 `ExitReason`） | 探针 `test_live_vision_worker` 通过；新增回归 `test_06_c4_live_vision_worker_isolates_plugins_then_unblocks_once` 验证阻塞隔离、放行后仅关闭一次及保留 `WINDOW_CLOSED` 退出原因 |

### 023 修订后全量离线复测结果（`C:\Robotic\runtime_logs`，`msdk`，`QT_QPA_PLATFORM=offscreen`）

- **Codex P0-03C 独立探针** `C:\Robotic\docs\reviews\p0_03c_review_probe.py`：**9/9 OK**（连续多次运行一致，原 2/9，未改动探针）
- **P0-03C 专项故障注入与回归（21/21 OK）**：
  - `test_shutdown_policy.py`：**9/9 OK**（原 7 + 新增 2）
  - `test_driver_shutdown_lifecycle.py`：**6/6 OK**（原 5 + 新增 1）
  - `test_v6_exit_cleanup.py`：**6/6 OK**（原 5 + 新增 1）
- **P0-03A 全套回归**（原 7 组 + 2 份 Codex 探针）：**85/85 OK**
- **P0-03B 全套回归**（驱动队列 19 + 桥接 7 + Studio 16 + 3 份 Codex 探针 19）：**61/61 OK**
- **触觉采集 Mock 自检** `collect_tactile_grasp_bench.py --mock --self-test`：**PASS**（5 条样本）
- **总计**：**176/176 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。

---

## 7. 交接 025 第二轮复核退回修订记录（R1–R2 平台统一准入与未决动作归属）

针对 Codex 025 第二轮复核报告（[P0_03C_REVISION_REVIEW.md](P0_03C_REVISION_REVIEW.md)）及增补探针（[p0_03c_revision_probe.py](p0_03c_revision_probe.py)，未作任何修改），在 `packages/robot_core/robot_core/platform.py` 建立统一的业务动作准入与分资源在途/未决动作跟踪机制：

| 编号 | 修复前轨迹（复现结果） | 根因与修复要点 | 修复后轨迹与验证 |
|---|---|---|---|
| **R1** | `test_legacy_entry_during_shutdown`、`test_result_entry_during_shutdown` 在清理回调中调用 `move_joints` / `move_joints_result` 时仍将 MockArm J1 改为 `4.0°` | `shutdown()` 设置了 `_shutting_down=True`，但业务运动入口未检查该标志。修复：新增短临界区 `_begin_business_action(resource, action_type)`，在 `move_joints`/`move_joints_result`、`move_cartesian`/`move_cartesian_result`、`set_gripper_position`/`set_gripper_position_result`、`adaptive_grasp`、`release`、`safe_park` 全部入口调用适配器前统一准入；退出中一律拒绝且零下发，保留 `estop()` 与 `shutdown()`/`disconnect()` | 2 项探针通过；新增回归 `test_10_r1_all_business_entries_rejected_during_shutdown_while_estop_preserved` 覆盖全部 9 个业务入口及急停保留 |
| **R2** | `test_in_flight_before_result`、`test_legacy_submission_inhibits_park`、`test_gripper_cannot_confirm_timed_out_arm` 均实际调用 `arm.disconnect(park_first=True)`（预期 `False`） | ① 动作在返回后才写单个全局原因，未登记在途调用；② 旧布尔入口绕过记录；③ 夹爪成功清除了关节超时状态。修复：在 `_teardown_lock` 短临界区内按 `_session_gen` 维护 `_in_flight_actions[token]` 与按执行资源隔离的 `_unresolved_by_resource["arm"|"gripper"]`；外部适配器调用绝不持锁；结构化与旧接口均保持单次下发并统一登记/结算，无关设备成功绝不清除另一资源的未决超时，重连新会话自动复位 | 3 项探针与 2 项正常对照全部通过（连续 3 次一致）；新增回归 `test_11_r2_in_flight_legacy_async_cross_resource_and_reconnect` 覆盖在途并发退出、旧异步提交、跨资源隔离与重连复位 |

### 025 修订后全量离线复测结果（`C:\Robotic\runtime_logs`，`msdk`，`QT_QPA_PLATFORM=offscreen`）

- **Codex P0-03C 第二轮增补探针** `C:\Robotic\docs\reviews\p0_03c_revision_probe.py`：**7/7 OK**（连续 3 次运行一致，原 2/7，未改动探针）
- **Codex P0-03C 首轮独立探针** `C:\Robotic\docs\reviews\p0_03c_review_probe.py`：**9/9 OK**（未改动探针）
- **P0-03C 专项故障注入与回归（23/23 OK）**：
  - `test_shutdown_policy.py`：**11/11 OK**（原 9 + 新增 2）
  - `test_driver_shutdown_lifecycle.py`：**6/6 OK**
  - `test_v6_exit_cleanup.py`：**6/6 OK**
- **P0-03A 全套回归**（原 7 组 + 2 份 Codex 探针）：**85/85 OK**
- **P0-03B 全套回归**（驱动队列 19 + 桥接 7 + Studio 16 + 3 份 Codex 探针 19）：**61/61 OK**
- **触觉采集 Mock 自检** `collect_tactile_grasp_bench.py --mock --self-test`：**PASS**（5 条样本）
- **总计**：**185/185 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。

---

## 8. 交接 027 第三轮复核退回修订记录（旧同步接口超时证据一致性）

针对 Codex 027 第三轮复核报告（[P0_03C_THIRD_REVIEW.md](P0_03C_THIRD_REVIEW.md)）及超时对照探针（[p0_03c_timeout_probe.py](p0_03c_timeout_probe.py)，未作任何修改），完成平台层新旧接口单次执行统一与未决状态一致性修复：

- **根因**：`RobotPlatform.move_joints` / `move_cartesian` / `set_gripper_position` 旧入口直接调用底层旧接口，底层将 `ActionResult(TIMED_OUT)` 折叠为 `False` 后，平台层丢失了超时与 `execution_stopped=UNKNOWN` 证据，仅凭同步 `False` 未登记未决状态，导致 `move_joints` 超时后仍传 `park_first=True`。
- **修复要点（`packages/robot_core/robot_core/platform.py`）**：
  1. 新增 `_can_use_structured(adapter, legacy_name, result_name)`：对所有 `ArmAdapter` / `GripperAdapter` 实现（除非实例显式覆写了旧方法），平台旧入口 `move_joints`、`move_cartesian`、`set_gripper_position` 统一复用 `*_result` 单次执行路径再映射旧返回类型（`bool` / `(bool, str)`），保证单次下发并完整保留 `ActionResult` 证据。
  2. 在 `_end_action_with_result` 中明确区分：零下发 `REJECTED` 不标记未决状态（不误杀正常停泊）；`TIMED_OUT` 及 `execution_stopped != TRUE` 的 `SUBMITTED/ACCEPTED/RUNNING/FAILED/UNKNOWN` 均按执行资源登记未决状态；`execution_stopped == TRUE` 的 `SUCCEEDED/CANCELLED` 仅清除对应资源。
  3. 对仅实现旧布尔接口或实例覆写旧方法的回退路径，`_end_action_with_legacy` 对在线状态下无法证明停止的同步 `False` 保守登记未决状态，不猜测具体错误原因。
- **新增回归**：`test_shutdown_policy.py` 新增 `test_12_legacy_sync_timeout_parity_and_zero_dispatch_rejection`，覆盖 `AliciaMArmAdapter` 关节/笛卡尔/夹爪旧接口超时禁止停泊与成功允许停泊、零下发 `REJECTED`（`NaN`）不误杀正常停泊、以及仅实现旧 `move_joints` 的第三方适配器兼容性与单次下发。

### 027 修订后全量离线复测结果（`C:\Robotic\runtime_logs`，`msdk`，`QT_QPA_PLATFORM=offscreen`）

- **Codex P0-03C 第三轮超时对照探针** `C:\Robotic\docs\reviews\p0_03c_timeout_probe.py`：**4/4 OK**（连续 3 次运行一致，原 3/4，未改动探针）
- **Codex P0-03C 第二轮增补探针** `C:\Robotic\docs\reviews\p0_03c_revision_probe.py`：**7/7 OK**（未改动探针）
- **Codex P0-03C 首轮独立探针** `C:\Robotic\docs\reviews\p0_03c_review_probe.py`：**9/9 OK**（未改动探针）
- **P0-03C 专项故障注入与回归（24/24 OK）**：
  - `test_shutdown_policy.py`：**12/12 OK**（原 11 + 新增 1）
  - `test_driver_shutdown_lifecycle.py`：**6/6 OK**
  - `test_v6_exit_cleanup.py`：**6/6 OK**
- **P0-03A 全套回归**（原 7 组 + 2 份 Codex 探针）：**85/85 OK**
- **P0-03B 全套回归**（驱动队列 19 + 桥接 7 + Studio 16 + 3 份 Codex 探针 19）：**61/61 OK**
- **触觉采集 Mock 自检** `collect_tactile_grasp_bench.py --mock --self-test`：**PASS**（5 条样本）
- **总计**：**190/190 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。
