# P0-03B 开发交付报告：底层驱动队列与动作生命周期管理

- **任务卡号**：P0-03B（交接 013 → 014）
- **日期**：2026-12-19
- **执行方**：Antigravity（主开发）
- **复核方**：Codex（待独立复核）
- **主仓路径**：`C:\Robotic`
- **当前状态**：019 第三轮退回修订完成，待 Codex 第四轮独立复核与正式签收（未签收，未触碰 P0-03C/D、未连接真机、未提交 Git）

---

## 1. 本次改动文件清单

| 文件 | 变更类型 | 变更摘要 |
|---|---|---|
| [apps/studio/drivers/command_queue.py](../../apps/studio/drivers/command_queue.py) | 新增 | 纯标准库双通道优先级队列 `DriverCommandQueue` 与 `QueuedCommand`：有界普通通道（满时显式拒绝新项）、无阻塞控制通道、单调取消代际 `_cancel_gen`、锁外安全回调派发、内部 `cmd_id` 与上层 `action_id` 关联轨迹 |
| [apps/studio/drivers/real_robot_worker.py](../../apps/studio/drivers/real_robot_worker.py) | 修改 | 接入 `DriverCommandQueue`；`send_joint_target`/`stream_joint_path`/`start_adaptive_grasp`/`release_adaptive_grasp` 返回受理布尔；`stop_adaptive_grasp`/`estop`/`shutdown` 走控制通道；`_send_latched_gripper_only` 返回真实下发 `bool`；修复取消标志被清空与异常吞回调；为 `adaptive_grasp`/`release` 绑定单次请求归属；重连清空旧队列。完整保留 `set_gripper_speed` 5~300 限幅与所有控制算法/参数 |
| [packages/robot_core/robot_core/adapters/alicia_m.py](../../packages/robot_core/robot_core/adapters/alicia_m.py) | 修改 | 最小桥接：满队列映射到 `ActionErrorCode.QUEUE_FULL`；下发前校验 `can_accept_command()` 防止满队列时 `stop_adaptive_grasp` 残留；透传 `action_id` 至底层轨迹；修复 `start_adaptive_grasp` 超时误读旧 `HOLDING` 与 `release` 未执行前误读旧 `IDLE`（零新增 Studio 依赖） |
| [apps/studio/tests/test_driver_queue_lifecycle.py](../../apps/studio/tests/test_driver_queue_lifecycle.py) | 新增 | 9 项驱动队列与生命周期离线故障注入测试（含 20 轮并发竞态压测） |
| [packages/robot_core/tests/test_alicia_queue_bridge.py](../../packages/robot_core/tests/test_alicia_queue_bridge.py) | 新增 | 5 项适配器-真实队列桥接测试（0 空位、1 空位原子性、`action_id` 透传、自适应抓/释放归属、5~300 限幅） |
| [packages/robot_core/README.md](../../packages/robot_core/README.md) | 修改 | 补充 P0-03B 驱动队列拒绝、控制通道优先与释放/抓取归属说明 |
| [docs/HANDOFF.md](../HANDOFF.md) | 修改 | 递增交接序号至 `014`，更新状态为待 Codex 独立复核并追加交接日志 |

---

## 2. 修复前旧行为离线复现轨迹（已执行）

在 `C:\Robotic\runtime_logs` 下用假设备直接驱动修复前的 `RealRobotController` 与 `AliciaMGripperAdapter` 复现 4 类核心缺陷：

1. **队列满静默丢弃**：连续提交 64 条 `send_joint_target` 后再提交第 65 条（`gripper=999.0`），返回值 `None`（调用方无感知），队头第 0 条（`gripper=100.0`）被静默挤出（剩余首项变为 `101.0`），且被挤出项回调调用次数 `evicted_cb_called=0`（等待方永久挂起至超时）。
2. **无设备假成功**：`_robot=None` 时 `_send_latched_gripper_only(300.0, 20.0)` 返回 `None`，原 `move_target` 外层保持 `ok_m=True` 并回调 `on_done(True)`。
3. **取消前清空标志导致旧命令继续执行**：`cancel_motion()` 置位 `_cancel_traj_evt=True` 后进入 `_execute_firmware_move`，方法入口 `self._cancel_traj_evt.clear()` 将标志清零，导致已取消指令仍发出 `set_robot_state`（`sent_count=1, ok=True`）。
4. **`release()` 误读旧 `IDLE`**：调用 `grip.release(g_open=950.0, wait=True, timeout_s=1.0)` 在 `0.0001s` 内直接返回 `state=IDLE`，此时 `adaptive_grasp_release` 仍滞留在 `_cmd_q` 中未被消费（`qsize_still_pending=1`）。

---

## 3. 五类动作与共享队列调用轨迹表

| 动作/命令类型 | 通道与入队行为 | 关联标识 | 执行与完成证据 | 取消/急停/异常归宿 |
|---|---|---|---|---|
| **关节运动** (`move_target` 含 `joints_deg`) | 普通通道（64 容量），满时返回 `False`（适配器映射 `REJECTED / QUEUE_FULL`，零 `set_speed` 副作用） | 内部 `cmd_id` + 透传上层 `ActionResult.action_id` | FK 拦截返回 `False`；执行检查 `_is_motion_aborted(cmd)`；驱动回调仅代表 `DRIVER_REPORTED` | 入队后取消零下发并唯一回调 `False`；执行中取消中断轮询/S 曲线；异常捕获后回调 `False` 不杀工作线程 |
| **笛卡尔路径** (`stream_path`) | 普通通道，满时返回 `False`（`REJECTED / QUEUE_FULL`） | `cmd_id` + 透传 `action_id` | 100 Hz S 曲线每拍检查 `_is_motion_aborted(cmd)`；无设备或短程夹爪发帧失败返回 `False` | 同上；`move_cartesian_result` 超时返回 `TIMED_OUT` 且 `execution_stopped=UNKNOWN` |
| **手动夹爪** (`stop_adaptive_grasp` + `move_target` 仅 `gripper`) | `stop_adaptive_grasp` 走控制通道不占普通槽位；`set_position_result` 先查 `can_accept_command()`，0 空位直接拒绝零残留，1 空位完整成功 | `cmd_id` + 透传 `action_id` | `_send_latched_gripper_only` 返回 `bool`；无设备/SDK `False`/异常均失败；0.35s 等待按 20ms 切片检查取消；最多 `DRIVER_REPORTED` | 异步 `wait=False` 满队列返回 `REJECTED / QUEUE_FULL`（绝不报 `SUBMITTED`）；等待取消/断联唯一回调 `False` |
| **自适应抓取** (`adaptive_grasp_start`) | 普通通道，满时返回 `False`（适配器返回 `SAFETY_STOP`） | `cmd_id`（关联 `_active_force_cmd`） | 仅当本次请求进入 `HOLDING / EMPTY / SAFETY_STOP` 时触发唯一回调；进入 `HOLDING` 后抓取动作结算，后台 50 Hz 持续保力独立运行 | 被新抓取取代、`stop`、`release`、`estop`、断联或超时均结束等待，不再误读旧 `HOLDING` |
| **松爪释放** (`adaptive_grasp_release`) | 普通通道，满时返回 `False`（适配器返回 `SAFETY_STOP`） | `cmd_id`（关联 `_active_release_cmd`） | 绑定本次请求 `on_done`；仅当本次进入 `RELEASING→IDLE` 或已张开并成功发帧后才回调 `True` | `wait=True` 不再误读入队前的旧 `IDLE`；取消/急停/超时/断联明确返回 `SAFETY_STOP` |
| **配置与自定义任务** (`enable` / `switch_mode` / `apply_mit_gains` / `refresh_hold` / `custom_task`) | 普通通道，满时返回 `False`；`custom_task` 纳入运动清退集合并支持 `on_done` | `cmd_id` | 异常捕获记录遥测，不导致工作线程退出 | 断联/关闭清理并通知等待方 |

---

## 4. 队列策略与兼容性说明

1. **拒绝新项而非静默挤出**：普通通道满（64）或已关闭时，`enqueue_normal` 立即非阻塞返回 `(False, None)` 并置 `last_reject_reason="queue_full"|"closed"`，已受理命令零丢失。
2. **双通道优先级**：`shutdown`、`estop`、`adaptive_grasp_stop` 走无界控制通道 `enqueue_control`，工作线程每次 `pop_next()` 严格先消费控制通道，确保满队列下急停与关闭绝不丢失、绝不排在旧动作之后。
3. **单调取消代际 `_cancel_gen`**：`cancel_motion`、`estop`、`shutdown` 递增代际并即时清退普通队列中的待执行运动项；执行阶段按 `cmd.enqueued_gen < _cancel_gen` 判断取消，彻底根治“清除全局取消标志后旧命令复活”。
4. **锁外派发回调**：所有终态回调先在锁内标记 `_settled=True` 并收集列表，释放锁后再逐一 `try/except` 调用，证明回调抛错不阻断其余通知且回调内重入不死锁。
5. **向后兼容**：
   - P0-03A 公共契约、既有测试与两份 Codex 独立探针零改动；
   - `send_joint_target` / `stream_joint_path` / `start_adaptive_grasp` / `release_adaptive_grasp` 保留所有既有位置与关键字参数（仅追加可选 `on_done` / `action_id`），返回 `bool` 兼容忽略返回值的旧 Studio/V6 调用方；
   - `set_gripper_speed` 5~300 限幅保持原样。

---

## 5. 离线测试命令与实测结果（全部已执行，退出码均为 0）

运行目录：`C:\Robotic\runtime_logs`；解释器：`C:\AGY\Miniconda3\envs\msdk\python.exe`（零硬件、零串口）。

| 测试入口 | 结果 | 说明 |
|---|---|---|
| `apps/studio/tests/test_driver_queue_lifecycle.py` | **9/9 OK**（1.259s，退出码 0） | 覆盖正常顺序与 `action_id` 轨迹、满队列拒绝、满队列急停/关闭、无设备/SDK 失败/异常、执行前取消零下发、回调抛错与重入不死锁、重连不重放、自适应抓/释放归属、**20 轮并发竞态压测** |
| `packages/robot_core/tests/test_alicia_queue_bridge.py` | **5/5 OK**（0.626s，退出码 0） | 覆盖 0 空位拒发零残留、1 空位原子成功、`action_id` 透传、抓取超时不返旧 `HOLDING`、释放不误读旧 `IDLE`、5~300 限幅 |
| P0-03A 原 7 组 + 两份 Codex 独立探针 | **85/85 OK**（退出码 0） | `test_action_result` 26/26、`test_alicia_gripper_semantics` 12/12、`test_device_requirements` 11/11、`test_architecture_boundaries` 7/7、`test_robot_core` 3/3、`test_task_admission` 7/7、`test_modular_grasp_stack` 4/4（CPU）、`p0_03a_review_probe` 11/11、`p0_03a_revision_probe` 4/4 |
| `projects/grasp/01_data_collection/scripts/collect_tactile_grasp_bench.py --mock --self-test` | **PASS**（5 条临时样本，退出码 0） | 压触采集 Mock 自检 |
| `apps/studio/tests/test_grasp_and_safety.py` | **3/3 PASS**（退出码 0） | MuJoCo 离线 MoveL/Arch/安全预检 |
| `apps/studio/tests/test_v4_modules.py`（`QT_QPA_PLATFORM=offscreen`） | **13/13 PASS**（退出码 0） | 含 `RealRobotController._execute_stream_path` 50 Hz 搬运补力、锁存防下坠、SysID、S 曲线与无头 Qt |

---

## 6. 已执行验证 vs 静态推断 / 未验证项

- **已执行验证**：上述全部 115 项离线用例与 20 轮并发竞态回归，均在 Windows / `msdk` 环境下通过真实 `DriverCommandQueue`、`RealRobotController` 分支与 `AliciaM*Adapter` 实际运行通过。
- **可中断边界（静态分析说明）**：若底层原厂 SDK 的单次阻塞调用（例如 `set_robot_state` / 串口读写）在驱动内部长时间挂起，Python 工作线程无法强行抢占阻塞中的原生 I/O；本卡保证在进入 SDK 调用前、返回后以及 20 ms 轮询/S 曲线节拍点立即响应取消/急停，并在超时时保持 `execution_stopped=UNKNOWN`。
- **未验证项**：未连接真实串口/Alicia-M 硬件/D405/压触传感器，未在 Ubuntu 或其他品牌真机上运行，未验证真机物理停止确认与 CUDAExecutionProvider 推理。

---

## 7. 回退范围与方法

1. 删除新增文件：`apps/studio/drivers/command_queue.py`、`apps/studio/tests/test_driver_queue_lifecycle.py`、`packages/robot_core/tests/test_alicia_queue_bridge.py`、`docs/reviews/P0_03B_DEVELOPMENT_REPORT.md`；
2. 还原 `apps/studio/drivers/real_robot_worker.py`、`packages/robot_core/robot_core/adapters/alicia_m.py`、`packages/robot_core/README.md` 的 P0-03B 增量（保留 P0-01/P0-02/P0-03A 及 `set_gripper_speed` 等既有改动）；
3. 恢复 `docs/HANDOFF.md` 至 013 状态。

---

## 8. 留给 P0-03C 与 P0-03D 的问题

- **留给 P0-03C（异常退出、急停与资源释放）**：
  - `RobotPlatform.__exit__` 与 `disconnect(park_first=...)` 在急停、断联、动作超时（`execution_stopped=UNKNOWN`）或持物状态下的停泊/松爪策略；
  - `adaptive_grasp_result` / `release_result` / `safe_park_result` 结构化结果封装与急停后禁止软件自动恢复运动的门禁。
- **留给 P0-03D（应用层失败传播与全链路回归）**：
  - V6 控制台（`interactive_hover_console.py`）的 `close` / `touch` / `pick` / `move` 等分支尚未全面消费动作返回值与 `ActionResult`，存在失败仍打印成功或继续推进序列的风险。

---

## 9. 交接 015 退回修订记录（B1–B5 修复与生产 `_worker_loop` 回归）

依据 [P0_03B_ENGINEERING_REVIEW.md](P0_03B_ENGINEERING_REVIEW.md)，本轮在**未修改 Codex 独立探针 `p0_03b_review_probe.py`** 的前提下，先复现 1/10（9 项失败），再逐项修复 B1–B5 并在生产 `_worker_loop` 路径补齐回归：

### A. B1–B5 修复前后对照

| 编号 | 修复前复现轨迹 | 修复方案 | 修复后实测 |
|---|---|---|---|
| **B1 · 取消与停止未阻断旧动作** | `cancel_during_release` 取消后仍继续发帧 8 次（568.4→781.2）；`stop_before_start_consumed` 控制通道先消费 stop，旧 `start_grasp` 仍被调用 1 次 | `cancel_motion()` 立即停止 `APPROACHING/PROBING/RELEASING`（保留 `HOLDING` 持物态）；`DriverCommandQueue.enqueue_control` 新增 `cancel_types`，`stop_adaptive_grasp()` 仅清退队列中旧 `adaptive_grasp_start` / `adaptive_grasp_release` 且不误伤其他命令与后续新抓取 | 取消后零继续松爪帧且 `HOLDING` 保持；`stop` 后旧抓取零启动、回调唯一触发 1 次，其他命令与后续新抓取正常 |
| **B2 · 失败目标残留与关节超时误报** | `failed_target_not_replayed_by_gripper` 拒绝 `[10]*6` 后夹爪帧仍重放 `[10,0,0,10,10,10]`；`joint_timeout_is_not_success` 内部轮询到期仍回调 `[True]` | `_execute_firmware_move` 改为仅在 `set_robot_state` 受理（未返回 `False` 且未抛异常）后更新 `_latched_target_deg`；`completed` 初值改为 `False`，仅在 `settle_ticks >= 3` 时置 `True` | 拒绝/异常均保留原锁存 `[0]*6`；关节轮询到期回调 `[False]` |
| **B3 · 释放结果未绑定必要帧结果** | `release_sdk_false` 必要帧返回 `False` 仍回调 `[True]`；`release_exception_notifies_before_shutdown` 退出清理前 `before_exit=[]` | `_step_adaptive_gripper_once` 延后清除 `_active_release_cmd` 至 `set_robot_state` 返回后；发帧返回 `False` 或抛异常时立即停止力控并在退出前结算唯一 `[False]` | `normal_release` 1 发帧 `[True]`；`sdk_false` 1 发帧 `[False]`；异常分支在退出清理前即收到 `[False]` |
| **B4 · 夹爪部分提交与 TypeError 重试** | `last_slot_interleaving` 并发抢占末槽位后 `control_qsize=1` 残留 stop；`no_retry_after_internal_typeerror` 捕获 `TypeError` 重试导致 650 被调用 2 次 | `RealRobotController` 标记 `stops_force_in_gripper_target=True`，手动夹爪走单次原子 `send_joint_target`（消费分支内原子停力控），拒绝时零控制队列残留；`AliciaMGripperAdapter.release` 改用 `inspect.signature` 预判 `on_done` 支持度，绝不捕获内部 `TypeError` 重试，且无回调旧控制器不以旧 `IDLE` 冒充成功 | 竞争末槽位拒绝时 `control_qsize=0`；内部 `TypeError` 仅调用 1 次且异常原样传播 |
| **B5 · 初始化失败遗漏已受理动作** | `worker_init_failure` 提前返回后队列非空且回调列表 `[]` | `_worker_loop` 初始化 `except` 分支立即结算活跃力控/释放、`fail_all_pending(reason="init_failed", close_normal=True)`、断开半初始化 `_robot` 并清连接态 | 队列清空、已受理等待方收到唯一 `[False]`、半初始化设备已断开、复位后可干净重连 |

### B. 修订后全量离线复测（`C:\Robotic\runtime_logs`，`msdk`，零硬件，全部退出码 0）
- **Codex 独立探针**（`p0_03b_review_probe.py`，未改动）：**修复前 1/10 → 修复后 10/10 OK**（0.842s）
- **生产 `_worker_loop` + 驱动队列测试**（`test_driver_queue_lifecycle.py`）：**14/14 OK**（原 9 项 + 新增 5 项直接驱动生产 `_worker_loop` 的 B1–B5 回归，1.844s）
- **Alicia 队列桥接测试**（`test_alicia_queue_bridge.py`）：**7/7 OK**（原 5 项 + 新增 2 项 B4 回归，0.803s）
- **P0-03A 原 7 组 + 两份探针**：**85/85 OK**（ARCH-01 零新增违禁依赖）
- **Studio 离线回归**：`test_grasp_and_safety.py` **3/3 PASS**，`test_v4_modules.py`（`QT_QPA_PLATFORM=offscreen`）**13/13 PASS**
- **触觉采集 Mock 自检**：**PASS**（5 条临时样本）
- **合计**：**132/132 通过 + 触觉 Mock 自检通过，剩余失败 0 项**。
- **文档更正**：已同步修订 `packages/robot_core/README.md`，明确区分 `cancel_motion` 直接清退与控制通道入队，并限定释放回调保证的适用边界。

---

## 10. 交接 017 二次退回针对性修订记录（R1–R3 修复前后轨迹与全量复测）

针对 Codex 017 二次复核报告（[P0_03B_REVISION_REVIEW.md](P0_03B_REVISION_REVIEW.md)）及增补探针（[p0_03b_revision_probe.py](p0_03b_revision_probe.py)，未作任何修改），逐项完成最小针对性修复与生产 `_worker_loop` 回归：

| 编号 | 修复前轨迹（复现结果） | 根因与修复要点 | 修复后轨迹与验证 |
|---|---|---|---|
| **R1** | `start_adaptive_grasp` 活跃且其 `on_done` 调用 `cancel_motion()`；`release_adaptive_grasp(506.0)` 出队后先结算旧抓取，再继续进入 `start_release` 并发送 `506.0` 且回调 `[True]`（探针：`([506.0], [True]) != ([], [False])`） | `_settle_active_force_cmd` / `_settle_active_release_cmd` 在锁外触发外部回调，回调内 `cancel_motion()` 推进 `_cancel_gen` 后，已出队但尚未执行的 `qcmd` 未复查取消状态。修复：在 `adaptive_grasp_start`、`adaptive_grasp_release` 及 `move_target` 夹爪接管路径结算旧动作之后、实际下发之前，统一复查 `self._is_motion_aborted(qcmd)`，已中止则以 `cancelled_during_handoff` 结算 `False` 并跳过所有 SDK 发送 | 探针 `test_cancel_from_superseded_grasp_callback` 两次复测通过（`targets=[]`, `events=[False]`）；`adaptive_grasp_start` 亦补齐 `_settle_active_release_cmd`；新增生产循环回归 `test_r1_reentrant_cancel_in_superseded_callback_aborts_next_cmd` 覆盖抓取->释放与释放->手动夹爪两条重入取消路径 |
| **R2** | `release_adaptive_grasp(900.0)` 处于 `RELEASING` 时提交手动夹爪 `send_joint_target(gripper=400.0)`，手动帧立即完成但旧释放直到工作线程退出才被 `fail_all_pending` 通知（探针：`[] != [False]`） | `move_target` 仅夹爪分支（`elif grip is not None:`）此前仅结算 `_active_force_cmd`，漏掉 `_settle_active_release_cmd(False, reason="manual_gripper")`。修复：无条件结算 `_active_force_cmd` 与 `_active_release_cmd`，停止 `_force_ctrl` 并同步遥测，随后复查 `_is_motion_aborted(qcmd)` 再发手动夹爪帧 | 探针 `test_manual_takeover_settles_release_before_exit` 两次复测通过（工作线程退出前已收到 `[False]`）；新增生产循环回归 `test_r2_manual_gripper_takeover_settles_active_release_before_worker_exit` |
| **R3** | MIT 轨迹 `stream_joint_path(..., gripper_end=650.0)` 末端 `_send_latched_gripper_only` 返回 `False`，但 `_execute_stream_path` 忽略返回值仍回调 `[True]`（探针：`[True] != [False]`） | `_execute_stream_path` 末尾 `gripper_end is not None` 及 `else` 保位帧分支均丢弃了 `_send_latched_gripper_only` 返回值。修复：在 `gripper_end is not None` 分支先结算并停止活跃力控/释放、复查 `_is_motion_aborted(cmd)`、接住 `_send_latched_gripper_only` 返回值赋值给 `completed`（仅成功时执行可中断 0.30s 等待）；在 `else` 末端保位帧分支同样检查 `_is_motion_aborted(cmd)` 并将发送返回值写入 `completed` | 探针 `test_stream_end_accepted` 与 `test_stream_end_rejected` 两次复测通过；新增生产循环回归 `test_r3_stream_path_gripper_end_and_final_hold_rejection_fail_path` 覆盖末端夹爪拒绝、接受与保位帧拒绝三场景 |

### 017 修订后全量离线复测结果（`C:\Robotic\runtime_logs`，`msdk`）

- **Codex 二次增补探针** `..\docs\reviews\p0_03b_revision_probe.py`：**5/5 OK**（原 2/5；连续两次运行结果一致，未改动探针）
- **Codex 首轮独立探针** `..\docs\reviews\p0_03b_review_probe.py`：**10/10 OK**（未改动探针）
- **驱动队列生命周期 + 生产循环回归** `..\apps\studio\tests\test_driver_queue_lifecycle.py`：**17/17 OK**（原 14 项 + 本轮新增 3 项 R1–R3 生产 `_worker_loop` 回归，含 20 轮并发竞态压测）
- **Alicia 队列桥接** `..\packages\robot_core\tests\test_alicia_queue_bridge.py`：**7/7 OK**
- **P0-03A 全套回归**（`test_action_result.py` 26 + `test_alicia_gripper_semantics.py` 12 + `test_device_requirements.py` 11 + `test_architecture_boundaries.py` 7 + `test_robot_core.py` 3 + `test_task_admission.py` 7 + `test_modular_grasp_stack.py` 4 + `p0_03a_review_probe.py` 11 + `p0_03a_revision_probe.py` 4）：**85/85 OK**
- **Studio 离线模块与安全测试**（`QT_QPA_PLATFORM=offscreen`，`test_grasp_and_safety.py` 3 + `test_v4_modules.py` 13）：**16/16 PASS**
- **触觉采集 Mock 自检** `collect_tactile_grasp_bench.py --mock --self-test`：**PASS**（5 条样本）
- **总计**：**140/140 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。

### 剩余风险与边界说明

- 以上验证均为 Windows `msdk` 离线假 SDK 与生产 `_worker_loop` 故障注入，**未连接真机串口**，亦未在 Ubuntu 实机环境复测。
- 阻塞于原生串口/底层 SDK I/O 内部尚未返回的调用无法在纯 Python 层强行抢占，需在 P0-03C（异常退出、急停与资源释放）及真机台架验收阶段继续验证。
- `move_target` 同时携带 `joints_deg` 与 `gripper` 且走固件小步进（非 MIT S 曲线）分支时，若此前仍残留活跃力控/释放，目前交由后续统一状态机/P0-03C 收口（本轮不扩大重构范围）。

---

## 11. 交接 019 第三轮退回修订记录（统一夹爪控制权接管与准备期取消门禁）

针对 Codex 019 第三轮独立复核报告（[P0_03B_THIRD_REVIEW.md](P0_03B_THIRD_REVIEW.md)）及增补探针（[p0_03b_handoff_probe.py](p0_03b_handoff_probe.py)，未作任何修改），完成统一机制设计与生产 `_worker_loop` 回归，不再将组合指令夹爪接管延期至 P0-03C：

### 11.1 统一架构设计

1. **统一夹爪控制权接管 `_takeover_gripper_control(cmd, *, reason, force_msg, stop_force_ctrl=True)`**：
   - 仅在动作通过准入检查（已连接/已使能/未中止）与安全校验（`check_fk_pose_safety` 未 `blocked`）之后、实际下发帧之前触发。
   - 先锁外唯一结算旧 `_active_force_cmd` 与 `_active_release_cmd`（支持回调内重入 `cancel_motion`/`estop`），再停止底层 `_force_ctrl` 并同步遥测，最后复查 `_is_motion_aborted(cmd)`；若在接管回调或并发取消中失效则返回 `False` 并禁止任何 SDK 发送。
   - 统一接入全部 6 处显式夹爪控制权入口：`adaptive_grasp_start`、`adaptive_grasp_release`、`move_target` 仅夹爪分支、`_execute_firmware_move` 含显式 `gripper` 分支（含固件与小步进）、`_execute_stream_path` 短路径（`total_deg < 0.35`）含 `gripper_end` 分支、`_execute_stream_path` 正常路径末端 `gripper_end` 分支。
   - **严格保护**：纯关节运动（`gripper is None` / `gripper_end is None`）不触发接管，`HOLDING` 持物状态与搬运保力语义原样保留；前置拒绝（未使能或 FK `blocked=True`）不触发接管，不意外打断力控。
2. **统一取消生效顺序与原子激活门禁**：
   - 在 `cancel_motion()`、`estop()`、`stop_adaptive_grasp()` 中，**先推进取消/停止代际**（`_cmd_queue.cancel_motion` / `enqueue_control(..., cancel_pending_motion=True)` / `_force_stop_gen += 1`），再锁外结算已登记的活跃命令并停止力控运动（`cancel_motion()` 仍保留 `HOLDING`）。
   - 在 `adaptive_grasp_start` 与 `adaptive_grasp_release` 中，将 `read_fast_cached_state()` 之后的取消检查与 `_force_ctrl.start_*` + `_active_*_cmd` 登记合并于 `self._lock` 临界区内原子完成；发帧前（`_send_latched_gripper_only`、`_execute_firmware_move`、`_execute_stream_path`、`_step_adaptive_gripper_once`）再次复核取消/停止代际。锁内绝不调用外部回调或阻塞式 SDK I/O。

### 11.2 R1–R2 修复前后调用轨迹

| 编号 | 修复前轨迹（复现结果） | 修复后轨迹与验证 |
|---|---|---|
| **R1** | `release_adaptive_grasp(900.0)` 活跃时，`move_target(joints_deg=q, gripper=400.0)` 走普通固件小步进分支发出 `400.0` 后，旧释放继续推进 13 帧（`538 -> ... -> 900.0`）覆盖新目标且双方均回调 `True` | 通过 FK 安全校验后，`_execute_firmware_move` 在发帧前调用 `_takeover_gripper_control` 结算旧释放为 `[False]` 并停止 `_force_ctrl`，仅发 `[400.0]` 且新动作回调 `[True]`；同步覆盖 MIT 短路径（`total_deg < 0.35`）接管、前置安全拒绝不打断 `HOLDING` 及纯关节保持 `HOLDING` |
| **R2** | `release_adaptive_grasp(506.0)` 出队后在 `read_fast_cached_state()` 期间由对端线程完成 `cancel_motion()`，读完返回后仍发送 `506.0` 并回调 `[True]` | `cancel_motion()` 先递增 `_cancel_gen`；读状态返回后在 `self._lock` 内复查 `_is_motion_aborted(qcmd)` 立即中止，不启动 `_force_ctrl`、不登记 `_active_release_cmd`、零发帧、唯一回调 `[False]`；同步覆盖 `start_adaptive_grasp` 读状态期间 `cancel_motion` 与 `stop_adaptive_grasp` |

### 11.3 019 修订后全量离线复测结果（`C:\Robotic\runtime_logs`，`msdk`）

- **Codex 第三轮增补探针** `..\docs\reviews\p0_03b_handoff_probe.py`：**4/4 OK**（连续 4 次运行结果完全一致，原 2/4，未改动探针）
- **Codex 第二轮增补探针** `..\docs\reviews\p0_03b_revision_probe.py`：**5/5 OK**（未改动探针）
- **Codex 首轮独立探针** `..\docs\reviews\p0_03b_review_probe.py`：**10/10 OK**（未改动探针）
- **驱动队列生命周期 + 生产循环回归** `..\apps\studio\tests\test_driver_queue_lifecycle.py`：**19/19 OK**（原 17 项 + 本轮新增 2 项共 7 子场景生产 `_worker_loop` 回归：`test_r1_019_combined_takeover_short_path_and_holding_protection`、`test_r2_019_cancel_during_prepare_read_aborts_release_and_grasp`）
- **Alicia 队列桥接** `..\packages\robot_core\tests\test_alicia_queue_bridge.py`：**7/7 OK**
- **P0-03A 全套回归**（原 7 组 + 两份未改动探针）：**85/85 OK**
- **Studio 离线模块与安全测试**（`QT_QPA_PLATFORM=offscreen`）：**16/16 PASS**
- **触觉采集 Mock 自检** `collect_tactile_grasp_bench.py --mock --self-test`：**PASS**（5 条样本）
- **总计**：**146/146 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。

### 11.4 剩余风险说明

- 以上验证仍基于 Windows `msdk` 离线假 SDK 与生产 `_worker_loop` 故障注入，**未连接真实机械臂串口**，未在 Ubuntu 实机环境复测。
- 已进入原生底层串口/SDK I/O 且尚未返回的阻塞调用无法在纯 Python 层强行中断，需在 P0-03C（异常退出、急停与资源释放）及真机台架验证阶段进一步确认。
