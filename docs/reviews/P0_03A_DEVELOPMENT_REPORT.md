# P0-03A 开发交付报告：统一动作执行结果与状态契约

- **任务卡号**：P0-03A（P0-03 第一子阶段）
- **日期**：2026-12-18
- **执行方**：Antigravity（主开发）
- **复核方**：Codex（待独立复核）
- **主仓路径**：`C:\Robotic`
- **当前状态**：011 针对性 R3 修订完成，待 Codex 最终复核与签收（未签收，未触碰 P0-03B/C/D、未连接真机、未提交 Git）

---

## 1. 本次实际修改与新增文件

| 文件 | 变更类型 | 变更摘要 |
|---|---|---|
| [packages/robot_core/robot_core/action_result.py](../../packages/robot_core/robot_core/action_result.py) | 新增 | 定义 `ActionStatus`、`CompletionLevel`、`ActionErrorCode`、`ActionSource`、`ExecutionStopped`、`ActionResult`、`ActionSettlement`、`wrap_legacy_bool_action` 及一致性/JSON 安全校验 |
| [packages/robot_core/robot_core/__init__.py](../../packages/robot_core/robot_core/__init__.py) | 修改 | 顶层导出 `ActionResult` 及配套枚举、常量与辅助函数 |
| [packages/robot_core/robot_core/interfaces.py](../../packages/robot_core/robot_core/interfaces.py) | 修改 | 在 `ArmAdapter` 与 `GripperAdapter` 新增非抽象默认方法 `move_joints_result`、`move_cartesian_result`、`set_position_result`（不破坏既有第三方适配器） |
| [packages/robot_core/robot_core/adapters/alicia_m.py](../../packages/robot_core/robot_core/adapters/alicia_m.py) | 修改 | 将 `AliciaMGripperAdapter.set_position` 抽出单一执行路径 `set_position_result`（使用 `ActionSettlement` 守卫终态），旧 `set_position` 委托调用保持 P0-01 全部语义与异常传播 |
| [packages/robot_core/robot_core/adapters/mock_sim.py](../../packages/robot_core/robot_core/adapters/mock_sim.py) | 修改 | `MockArmAdapter` 与 `MockGripperAdapter` 接入单一执行路径 `*_result`（`source=ActionSource.MOCK`），旧接口委托调用 |
| [packages/robot_core/robot_core/platform.py](../../packages/robot_core/robot_core/platform.py) | 修改 | 新增 `set_gripper_position_result`、`move_joints_result`、`move_cartesian_result` 与 `last_action_result`，保留全部旧公开 API |
| [packages/robot_core/tests/test_action_result.py](../../packages/robot_core/tests/test_action_result.py) | 新增 | 21 项独立离线单元测试，覆盖要求全部 22 个场景及额外反例 |
| [packages/robot_core/README.md](../../packages/robot_core/README.md) | 修改 | 补充 P0-03A 结构化动作结果使用示例、禁隐式 `bool` 说明与模块结构 |
| [docs/HANDOFF.md](../HANDOFF.md) | 修改 | 更新当前交接为 `008 / P0-03A / 待 Codex 独立复核` 并追加交接日志 |

未触碰文件范围：未修改 `apps/studio`、`projects/*`、MIT/力控/安全/标定参数、`.gitignore` 或任何既有未提交工作。

---

## 2. 架构设计及选择理由

1. **四维正交解耦**：将动作执行结果拆分为 `status`（调用/执行状态）、`completion_level`（完成证据等级）、`error_code`（机器可读错误码）与 `execution_stopped`（物理是否停止三态 `true / false / unknown`），避免用单个布尔值混用“已提交 / 已受理 / 驱动报告 / 物理到位”四种不同语义。
2. **禁止隐式布尔转换（`__bool__` 抛 `TypeError`）**：Python 普通对象默认 `bool(obj) is True`，极易导致 `if bot.set_gripper_position_result(...):` 将 `FAILED` 或 `TIMED_OUT` 误判为成功。显式禁用 `__bool__` 并提供 `succeeded`、`failed`、`submitted`、`accepted`、`is_call_terminal`、`is_execution_terminal`（别名 `is_terminal`）、`has_verified_feedback`，在开发期直接暴露误用。
3. **单一执行路径与零重复逻辑**：`AliciaMGripperAdapter`、`MockArmAdapter`、`MockGripperAdapter` 均由 `*_result` 承载唯一执行逻辑，旧接口仅做结果投影，确保同一动作绝不因结果转换而发送两次。未覆写 `*_result` 的第三方适配器自动复用 `interfaces.py` 中的 `wrap_legacy_bool_action`。
4. **轻量终态守卫 `ActionSettlement`**：用极简线程安全锁保证单次动作首次落定后不可被重复回调或超时后迟到回调覆盖，不为 P0-03B 提前引入复杂 Future/调度框架。
5. **可序列化与回放友好**：默认单调时钟 `clock_domain="monotonic"`、`schema_version="1.0"`、`details`/`feedback_evidence` 构造及导出均深拷贝隔离，递归拒绝 `NaN`/`Infinity`/`ndarray`/`bytes`，天然适配 P1 实验日志与 Replay。

---

## 3. `ActionStatus` 状态定义表

| 状态 | 值 | 含义 | 调用终态 (`is_call_terminal`) | 执行终态 (`is_execution_terminal`) |
|---|---|---|---|---|
| `UNKNOWN` | `"unknown"` | 无法确定执行结果 | `True` | `False` |
| `SUBMITTED` | `"submitted"` | 提交调用已返回，尚无控制器受理证据 | `True` | `False` |
| `ACCEPTED` | `"accepted"` | 控制器明确受理，尚未完成 | `True` | `False` |
| `RUNNING` | `"running"` | 已确认正在执行（非终态） | `False` | `False` |
| `SUCCEEDED` | `"succeeded"` | 在声明的 `completion_level` 下成功 | `True` | `True` |
| `FAILED` | `"failed"` | 已明确失败 | `True` | `True` |
| `REJECTED` | `"rejected"` | 执行前被拒绝（零执行） | `True` | `True` |
| `CANCELLED` | `"cancelled"` | 已明确完成取消 | `True` | `True` |
| `TIMED_OUT` | `"timed_out"` | 调用方等待超时（不等于物理停止） | `True` | `False` |

---

## 4. `CompletionLevel` 完成证据等级表

| 等级 | 值 | 含义 | 约束 |
|---|---|---|---|
| `NONE` | `"none"` | 无完成证据 | 拒绝/失败/超时常用 |
| `SUBMISSION` | `"submission"` | 仅有提交调用返回证据 | 仅匹配 `SUBMITTED`，不视为 `accepted` 或 `succeeded` |
| `CONTROLLER_ACK` | `"controller_ack"` | 控制器确认受理 | 匹配 `ACCEPTED` / `RUNNING` / `CANCELLED` |
| `DRIVER_REPORTED` | `"driver_reported"` | 驱动报告完成（不含物理反馈核验） | `Alicia-M` 当前固定延时回调与 `Mock` 同步动作止步于此 |
| `FEEDBACK_VERIFIED` | `"feedback_verified"` | 经真实传感器/编码器反馈验证到位 | 必须附非空 `feedback_evidence` |

---

## 5. `ActionErrorCode` 原因码

已全部实现并稳定枚举为小写字符串：
`NONE`、`NOT_CONNECTED`、`DEVICE_UNAVAILABLE`、`INVALID_ARGUMENT`、`NOT_ENABLED`、`SAFETY_REJECTED`、`QUEUE_FULL`、`SUBMISSION_FAILED`、`EXECUTION_FAILED`、`TIMEOUT`、`CANCELLED`、`EMERGENCY_STOP`、`COMMUNICATION_LOST`、`FEEDBACK_UNAVAILABLE`、`INTERNAL_ERROR`、`UNKNOWN`。

---

## 6. 合法与非法状态组合

在 `ActionResult.__post_init__` 中强制校验，非法组合立即抛出 `ValueError`（非法类型或大数组抛出 `TypeError`）：

- **合法典型组合**：
  - `SUCCEEDED` + `DRIVER_REPORTED` + `NONE` + 非空 `finished_at`
  - `SUCCEEDED` + `FEEDBACK_VERIFIED` + `NONE` + 非空 `feedback_evidence` + 非空 `finished_at`
  - `SUBMITTED` + `SUBMISSION` + `NONE` + `execution_stopped=UNKNOWN`
  - `ACCEPTED` + `CONTROLLER_ACK` + `NONE`
  - `RUNNING` + `CONTROLLER_ACK` + `NONE` + `finished_at=None` + `duration_s=None` + `cancel_requested=True/False`
  - `REJECTED` + `NONE` + 非 `NONE` 错误码 + `execution_stopped=TRUE/UNKNOWN`
  - `FAILED` + `NONE/SUBMISSION/CONTROLLER_ACK/DRIVER_REPORTED` + 非 `NONE` 错误码
  - `TIMED_OUT` + `NONE/SUBMISSION/CONTROLLER_ACK` + `TIMEOUT` + `execution_stopped=UNKNOWN/FALSE`
  - `CANCELLED` + 非 `FEEDBACK_VERIFIED` + 非 `NONE` 错误码（如 `CANCELLED` / `EMERGENCY_STOP`）
- **明确拒绝的非法组合**：
  - `SUCCEEDED` 配 `NONE/SUBMISSION/CONTROLLER_ACK`、缺 `finished_at` 或带非 `NONE` 错误码；
  - `FEEDBACK_VERIFIED` 缺非空 `feedback_evidence`；
  - `TIMED_OUT` 配 `execution_stopped=TRUE`、非 `TIMEOUT` 错误码或 `DRIVER_REPORTED/FEEDBACK_VERIFIED`；
  - `RUNNING` 伪造 `finished_at`/`duration_s`、声明 `execution_stopped=TRUE` 或带错误码；
  - `REJECTED` 缺错误码、`completion_level != NONE` 或 `execution_stopped=FALSE`；
  - `FAILED`/`CANCELLED` 缺错误码或声明 `FEEDBACK_VERIFIED`；
  - `SUBMITTED` 越级使用非 `SUBMISSION`，`ACCEPTED` 越级使用非 `CONTROLLER_ACK`；
  - `finished_at < started_at`、负 `duration_s`、`NaN`/`Infinity`、原始 `np.ndarray`/`bytes`。

---

## 7. 新接口使用示例

```python
from robot_core import ActionStatus, ExecutionStopped, RobotPlatform

with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
    bot.connect()

    # 1. 同步夹爪调用
    res = bot.set_gripper_position_result(240.0, speed=40.0, wait=True)
    if res.succeeded:
        print("完成等级:", res.completion_level.value, "来源:", res.source.value)
    elif res.status == ActionStatus.TIMED_OUT:
        assert res.execution_stopped != ExecutionStopped.TRUE
        print("等待超时，物理执行状态未知")
    else:
        print("失败:", res.status.value, res.error_code.value, res.message)

    # 2. 非等待提交（仅表达已提交）
    sub = bot.set_gripper_position_result(900.0, wait=False)
    assert sub.submitted and not sub.succeeded and not sub.accepted

    # 3. 序列化至实验日志
    payload = res.to_json()
```

---

## 8. 新旧 API 兼容说明

| 动作 | 旧接口（完整保留） | 新增结构化接口 | 兼容说明 |
|---|---|---|---|
| 夹爪位置 | `bot.set_gripper_position(pos, speed=None, wait=False) -> bool` | `bot.set_gripper_position_result(...) -> ActionResult` | `AliciaMGripperAdapter` 与 `MockGripperAdapter` 均走 `set_position_result` 单一路径，旧接口在 `wait=False` 返回 `res.submitted`，`wait=True` 返回 `res.succeeded` |
| 关节运动 | `bot.move_joints(...) -> bool` | `bot.move_joints_result(...) -> ActionResult` | `MockArmAdapter` 走单一路径；`AliciaMArmAdapter` 及第三方适配器默认经 `ArmAdapter.move_joints_result` 调用一次旧方法并如实标注 `UNKNOWN` 失败码 |
| 笛卡尔运动 | `bot.move_cartesian(...) -> Tuple[bool, str]` | `bot.move_cartesian_result(...) -> ActionResult` | `MockArmAdapter` 走单一路径；其余适配器默认经 `ArmAdapter.move_cartesian_result` 调用一次旧方法，不解析自然语言错误文本 |
| 其余动作 | `adaptive_grasp` / `release` / `safe_park` | 留待后续分批迁移（见第 12 节） | 本轮不改动其签名与行为 |

---

## 9. 已接入动作的实际成功判据

1. **`AliciaMGripperAdapter.set_position_result`**（`source=real`）：
   - `wait=False`：提交未显式返回 `False` → `SUBMITTED` + `CompletionLevel.SUBMISSION`（**不是 `SUCCEEDED`**）。
   - `wait=True`：8.0s 内收到首次 `on_done(True)` → `SUCCEEDED` + `CompletionLevel.DRIVER_REPORTED` + `execution_stopped=UNKNOWN`（当前驱动为发帧 + 固定 0.35s 延时，**未核验物理到位**）。
   - 失败回调 → `FAILED` + `EXECUTION_FAILED`；超时 → `TIMED_OUT` + `TIMEOUT` + `execution_stopped=UNKNOWN`；未连接 → `REJECTED` + `NOT_CONNECTED` + `execution_stopped=TRUE`；控制器/等待异常按 P0-01 契约向上传播。
2. **`MockGripperAdapter.set_position_result`**（`source=mock`）：
   - `wait=False` → `SUBMITTED` + `SUBMISSION`；`wait=True` → `SUCCEEDED` + `DRIVER_REPORTED`（显式标记 `source=mock`）；未连接/非法参数 → `REJECTED`。
3. **`MockArmAdapter.move_joints_result` / `move_cartesian_result`**（`source=mock`）：
   - 区分 `NOT_CONNECTED`、`NOT_ENABLED`、`INVALID_ARGUMENT`（均为 `REJECTED`）；`wait=False` → `SUBMITTED`；`wait=True` → `SUCCEEDED` + `DRIVER_REPORTED`。
4. **未覆写 `*_result` 的旧适配器**（通过 `interfaces.py` 默认回退）：
   - `wait=False` 且 `ok=True` → `SUBMITTED` + `SUBMISSION`；`wait=True` 且 `ok=True` → `SUCCEEDED` + `DRIVER_REPORTED`；`ok=False` → `FAILED` + `ActionErrorCode.UNKNOWN`（不臆测失败原因）。

---

## 10. 实际运行的离线测试命令与结果

- **运行环境**：`C:\AGY\Miniconda3\envs\msdk\python.exe`（工作目录 `C:\Robotic\runtime_logs`，全程零真机连接）
- **复现命令**（PowerShell 5.1）：
  ```powershell
  $py = 'C:\AGY\Miniconda3\envs\msdk\python.exe'; $root = 'C:\Robotic'
  Set-Location "$root\runtime_logs"
  foreach ($t in @(
    "$root\packages\robot_core\tests\test_action_result.py",
    "$root\packages\robot_core\tests\test_alicia_gripper_semantics.py",
    "$root\packages\robot_core\tests\test_device_requirements.py",
    "$root\packages\robot_core\tests\test_architecture_boundaries.py",
    "$root\packages\robot_core\tests\test_robot_core.py",
    "$root\projects\grasp\03_inference_deploy\scripts\test_task_admission.py",
    "$root\projects\grasp\03_inference_deploy\scripts\test_modular_grasp_stack.py"
  )) { & $py -X utf8 -B $t -v; if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE } }
  ```
- **实测结果（7/7 全部通过，退出码 0）**：
  1. `test_action_result.py`：**21/21 OK**（0.006s，覆盖全部 22 项场景与反例）
  2. `test_alicia_gripper_semantics.py`：**12/12 OK**（0.022s，P0-01 无回归）
  3. `test_device_requirements.py`：**11/11 OK**（0.005s，P0-02 无回归）
  4. `test_architecture_boundaries.py`：**7/7 OK**（0.173s，ARCH-01 零新增违禁静态导入）
  5. `test_robot_core.py`：**3/3 PASS**（无 UI/SDK 隔离、YAML 装配、7-DOF 热插拔）
  6. `test_task_admission.py`：**7/7 OK**（12.213s，P0-02 项目准入无回归）
  7. `test_modular_grasp_stack.py`：**4/4 PASS**（V6 离线全栈无回归；注：本机 ONNX Runtime 无 CUDAExecutionProvider，使用 CPUExecutionProvider，与既有基线一致）

---

## 11. 尚未解决的风险（留待后续阶段）

1. **驱动层夹爪物理到位未核验**：`RealRobotController` 的纯夹爪 `move_target` 分支仍是发帧后固定 `time.sleep(0.35)` 再回调 `on_done(True)`，无编码器/电流/触觉反馈闭环，因此真机夹爪目前只能达到 `DRIVER_REPORTED`，不能升格为 `FEEDBACK_VERIFIED`。
2. **队列满静默丢弃与取消语义未闭环**：`RealRobotController._enqueue` 在 `queue.Full` 时会静默丢弃队头旧命令，导致等待方无法收到失败回调而只能超时（属于 P0-03B）。
3. **异常退出与持物停泊策略**：`RobotPlatform.__exit__` 与 V6 `finally` 的持物/急停/状态未知清理策略尚未按动作终态收口（属于 P0-03C）。
4. **V6 上层未消费全部动作返回值**：`interactive_hover_console.py` 的 `close`、`pick` 等分支仍存在忽略布尔返回或直接打印成功的情况（属于 P0-03D）。
5. **其余动作的结构化迁移**：`AliciaMArmAdapter.move_joints` / `move_cartesian`、`adaptive_grasp`、`release`、`safe_park` 尚未改为原生 `*_result` 单一路径（其中 `move_joints_result` / `move_cartesian_result` 目前经 `interfaces.py` 默认回退封装）。

---

## 12. 对 P0-03B、P0-03C、P0-03D 的建议

- **P0-03B（队列、超时、取消与并发控制）**：
  - 将 `RealRobotController._enqueue` 改为显式返回入队受理状态（队满返回 `REJECTED / QUEUE_FULL` 而非静默丢弃旧指令），并引入 `action_id` 关联每个入队项与回调；
  - 将 `AliciaMArmAdapter.move_joints_result` / `move_cartesian_result` 迁移为原生单一路径，区分 `SAFETY_REJECTED`、`NOT_ENABLED`、`CANCELLED`、`TIMEOUT`、`EXECUTION_FAILED`；
  - 区分“发送取消请求（`cancel_requested=True`）”与“驱动确认停止（`CANCELLED` + `execution_stopped=TRUE`）”。
- **P0-03C（异常退出、急停与资源释放）**：
  - 基于 `last_action_result` / `execution_stopped` 制定 `disconnect(park_first=...)` 与 `__exit__` 清理矩阵：急停、断联、超时或状态未知时禁止自动停泊或自动松爪；
  - 为 `adaptive_grasp_result` / `release_result` / `safe_park_result` 建立统一结果契约，确保可重入断开与清理错误可观测。
- **P0-03D（应用层失败传播与全链路回归）**：
  - 在 V6 控制台（`close` / `touch` / `pick` / `move`）与采集脚本中统一消费 `*_result`（强制显式检查 `res.succeeded`，失败/超时立即中止后续动作链并输出结构化原因码与 `action_id`）。

---

## 13. 回退范围及方法

本卡完全自包含于 `packages/robot_core/` 与本交付文档：
1. 删除新增文件：`packages/robot_core/robot_core/action_result.py`、`packages/robot_core/tests/test_action_result.py`、`docs/reviews/P0_03A_DEVELOPMENT_REPORT.md`；
2. 还原以下 5 个文件的 P0-03A 增量（保留 P0-01/P0-02 及此前未提交改动）：`packages/robot_core/robot_core/__init__.py`、`interfaces.py`、`adapters/alicia_m.py`、`adapters/mock_sim.py`、`platform.py`、`packages/robot_core/README.md`；
3. 恢复 `docs/HANDOFF.md` 至 007 状态并保留失败用例记录。

---

## 14. 交接 009 退回修订记录（R1–R3 修复与 H1–H3 采纳）

依据 [P0_03A_ENGINEERING_REVIEW.md](P0_03A_ENGINEERING_REVIEW.md)，本轮修订在**未修改 Codex 独立探针 `p0_03a_review_probe.py`** 的前提下，完成了全部 3 项阻断问题（R1–R3）与全部 6 项加固建议（H1–H3）的修复与回归：

### A. 阻断问题修复（R1–R3）
- **R1 · 等待超时不再被判为执行终态**：
  - `action_result.py`：`wrap_legacy_bool_action` 将未知原因的旧 `False` 改为 `ActionStatus.UNKNOWN` + `ActionErrorCode.UNKNOWN`（`is_execution_terminal=False`，`execution_stopped=UNKNOWN`），未知 `False` 不再单独证明物理执行结束。
  - `adapters/alicia_m.py`：为 `AliciaMArmAdapter.move_joints_result` 与 `move_cartesian_result` 建立单一执行路径并复用 `_dispatch_with_callback`，严格检查 `done.wait(timeout=timeout_s)` 返回值；超时返回 `TIMED_OUT / TIMEOUT / execution_stopped=UNKNOWN / is_execution_terminal=False`，旧 `move_joints`/`move_cartesian` 委托其返回兼容 `bool`/`(bool, str)`。
- **R2 · 提交被明确拒绝绝不报成功，且同一 `action_id` 唯一落定**：
  - `adapters/alicia_m.py`：`_dispatch_with_callback` 在提交函数返回前暂存同步回调；若底层返回 `False` 则丢弃暂存回调并落定 `REJECTED / SUBMISSION_FAILED`，同时屏蔽后续迟到回调（兼容原驱动返回 `None`）。
  - 消除原 `alicia_m.py` 超时临界点重复构造第二份 `ActionResult` 的静态疑点：超时与回调均经由同一个 `ActionSettlement.settle(...)` 落定，同一 `action_id` 永远只产生一份结果。
- **R3 · 参数被拒绝前零下发、零状态变更**：
  - `interfaces.py`、`adapters/alicia_m.py`、`adapters/mock_sim.py`：在任何下发或内部状态修改前先校验所有数值参数（目标维度与有限性、速度、夹爪值、清障高度、非负有限 `timeout_s`）；非法参数直接返回 `REJECTED / INVALID_ARGUMENT`，保证零下发、零状态篡改。

### B. 加固建议处理（H1–H3，全部本轮采纳，无延期）
- **H1 · 停止证据（1 项，已采纳）**：未连接、未配置或发送前拒绝仅表示本次未下发，无法证明物理硬件已停止。已在 `alicia_m.py`、`mock_sim.py`、`interfaces.py`、`platform.py` 中统一改为 `execution_stopped=ExecutionStopped.UNKNOWN`，并用 `details["dispatched"] = False` 单独表达本次未下发（避免 P0-03C 清理逻辑误判物理已停）。
- **H2 · 换臂维度（1 项，已采纳）**：`MockArmAdapter.move_joints_result` 与 `move_cartesian_result` 改为严格校验长度等于 `self._dof`（与 3），多一轴、少一轴均返回 `REJECTED / INVALID_ARGUMENT` 且保持关节状态不变，不再静默截断。
- **H3 · 证据不可变与严格回放（4 项，全部采纳）**：
  1. `feedback_evidence` 与 `details` 在 `ActionResult` 内部递归冻结为 `MappingProxyType` + `tuple`，外部 `.clear()` 抛 `AttributeError`/`TypeError`，且 `to_dict()`/`from_json()` 往返相等；
  2. 同时提供 `started_at`、`finished_at`、`duration_s` 时严格校验 `math.isclose(duration_s, finished_at - started_at, rel_tol=1e-6, abs_tol=1e-6)`，拒绝冲突时长；
  3. `ActionResult` 与 `from_dict` 严格要求 `cancel_requested` 为原生 `bool`，拒绝 `"false"` 等字符串布尔值；
  4. `from_dict` 强制要求存在非空字符串 `action_id`，回放缺失时不自动编造新 ID。

### C. 修订后实测结果（前后对比，零失败）
- **Codex 独立探针**（`..\docs\reviews\p0_03a_review_probe.py`，未修改）：**修复前 1/11 → 修复后 11/11 OK**（0.028s，退出码 0）
- **原 7 组离线回归**（`C:\Robotic\runtime_logs`，`msdk`，零硬件）：
  - `test_action_result.py`：**25/25 OK**（新增 `test_23`–`test_26` 覆盖 R1–R3、H1–H3）
  - `test_alicia_gripper_semantics.py`：**12/12 OK**
  - `test_device_requirements.py`：**11/11 OK**
  - `test_architecture_boundaries.py`：**7/7 OK**（ARCH-01 零新增违禁静态导入）
  - `test_robot_core.py`：**3/3 PASS**
  - `test_task_admission.py`：**7/7 OK**
  - `test_modular_grasp_stack.py`：**4/4 PASS**（CPUExecutionProvider）
- **剩余失败**：0 项。

---

## 15. 交接 011 针对性 R3 参数校验修订记录

依据 [P0_03A_REVISION_REVIEW.md](P0_03A_REVISION_REVIEW.md)，本轮仅针对 R3 输入校验缺口做最小修正（未改动两份 Codex 独立探针）：

1. **区分必填与可选数值**（[interfaces.py](../../packages/robot_core/robot_core/interfaces.py)）：
   - 新增 `_parse_required_finite`、`_parse_optional_finite`、`_parse_timeout_s`、`_parse_required_finite_seq`，明确拒绝必填参数（`pos_0_1000`、`arch_clearance_m`、`timeout_s`）及关节/笛卡尔序列元素为 `None`，同时保留可选参数（`speed`、`gripper`、`gripper_end`）的 `None` 语义。
2. **下发与状态变更前完成转换与副本生成**（`interfaces.py`、`adapters/alicia_m.py`、`adapters/mock_sim.py`）：
   - 在任何控制器调用（含 `set_speed`）或内部状态写入前一次性完成参数校验并生成已验证的 `list[float]` / `float` 副本，拒绝时统一返回 `REJECTED / INVALID_ARGUMENT`，`details["dispatched"] = False`，`execution_stopped = ExecutionStopped.UNKNOWN`，零副作用。
3. **跨平台运行时等待上限检查**：
   - `_parse_timeout_s` 使用运行时 `float(threading.TIMEOUT_MAX)` 作为上限（不写死平台常量），在下发前拦截超限等待值，避免先发送再触发 `OverflowError`。
4. **修订后复测结果（`C:\Robotic\runtime_logs`，`msdk`，零硬件，全部 85/85 通过）**：
   - 首轮独立探针（`p0_03a_review_probe.py`，未改动）：**11/11 OK**（0.016s）
   - 增补独立探针（`p0_03a_revision_probe.py`，未改动）：**修复前 1/4 → 修复后 4/4 OK**（0.001s）
   - 原 7 组离线回归：**70/70 通过**（`test_action_result.py` **26/26 OK**，新增 `test_27` 覆盖全部 R3 入口；`test_alicia_gripper_semantics.py` 12/12；`test_device_requirements.py` 11/11；`test_architecture_boundaries.py` 7/7；`test_robot_core.py` 3/3；`test_task_admission.py` 7/7；`test_modular_grasp_stack.py` 4/4，CPUExecutionProvider）。
   - **剩余失败**：0 项。
