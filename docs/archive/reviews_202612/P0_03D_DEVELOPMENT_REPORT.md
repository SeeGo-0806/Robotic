# P0-03D 开发交付报告：V6 应用层失败传播与全链路回归

- **任务卡号**：P0-03D（交接 029 → 030）
- **日期**：2026-12-19
- **执行方**：Antigravity（主开发）
- **复核方**：Codex（待独立复核）
- **主仓路径**：`C:\Robotic`
- **版本说明**　下文第 1–4 节为 Antigravity 原始交付。031 [第一轮复核](P0_03D_ENGINEERING_REVIEW.md)退回后，负责人指定 Codex 直接修订。后续行为及回退以第 5 节为准。

---

## 1. V6 命令与动作调用证据对照表

| 命令 / 入口 | 前置条件 | 底层动作（单次下发） | 成功证据 | 失败后禁止行为 | 失败状态与输出 |
|---|---|---|---|---|---|
| `zone scan` | `require_ready()`、未中断 | `move_joints_result(OBS_JOINTS_DEG)` | `ActionStatus.SUCCEEDED` + 深度帧有效 + 边界有效 | 禁止采样深度、禁止 `save_scan_zone_to_yaml`、禁止更新 `work_bounds` | `FAILED zone:scan` + `✗ [zone:scan]` + `TaskExecutionRecord(succeeded=False)` |
| `move park` | `require_ready()`、未中断 | `bot.safe_park()` | 返回 `True` 且未中断 | 禁止打印已停泊、禁止成功横幅 | `FAILED move:PARK` + `✗ [move:PARK]` |
| `move scan` / `scan` / `home` | `require_ready()`、未中断 | `move_joints_result(OBS_JOINTS_DEG)` | `ActionStatus.SUCCEEDED` | 禁止设置 `AT SCAN POSE` 或打印 `✓ 已回高空观察位` | `FAILED move:SCAN` / `FAILED scan` + `✗` |
| `move <target>` | 安全区 + IK + `require_ready()` | `move_joints_result(q_m)` | `ActionStatus.SUCCEEDED` | 禁止打印 `✓ 已平滑移至` | `FAILED move:<tag>` + `✗` |
| `open` / `张爪` | `require_ready()`、未中断 | `bot.release(wait=True)` | `connected=True` 且 `force_ctrl_state=="IDLE"` | 禁止将 `state["gripper"]` 覆写为目标开度、禁止打印 `✓ 夹爪已张开` | `FAILED open` + `✗ [open]` |
| `auto_close` / `ac` | `require_ready()`、未中断 | `bot.adaptive_grasp()` | `connected=True` 且 `force_ctrl_state=="HOLDING"` | `EMPTY`/`SAFETY_STOP`/断联禁止打印 `✓` | `FAILED auto_close` + `✗ [auto_close]` |
| `close [val]` | `require_ready()`、未中断 | `set_gripper_position_result(val, wait=True)` | `ActionStatus.SUCCEEDED` | 禁止更新 `state["gripper"]` 为目标值、禁止打印 `✓ 手动慢速合爪` | `FAILED close` + `✗ [close]` |
| `touch` / `lift` | 已有 `last_pose`（touch）+ IK + `require_ready()` | `move_joints_result(...)` | `ActionStatus.SUCCEEDED` | 禁止设置 `TOUCH`/`LIFTED` 横幅或打印 `✓` | `FAILED touch` / `FAILED lift` + `✗` |
| `_locate_and_refine` | `require_ready()`、未中断 | `locate_lift_scan` + `look2_refine_move` | 对应 `move_joints_result` 均 `SUCCEEDED` | 任一移动失败禁止等待采样或打印 `✓ [Look-2 精修]` | 立即返回 `(None, StepOutcome)` 阻断上层 `pick`/`hover` |
| `pick <tgt> [rank]` | 定位 + 6-DoF 规划 + `require_ready()` | 9 步顺序：`pre_grasp` → `grasp_descend` → `adaptive_grasp` → `lift` → `transfer` → `place_descend` → `release` → `retract` → `return_scan` | 每步运动 `SUCCEEDED`；抓取严格 `HOLDING`；释放严格 `connected + IDLE` | 任一步失败/超时/取消/`EMPTY`/`SAFETY_STOP` 立即中止所有后继步骤；禁止自动松爪/停泊/恢复运动；禁止打印 `全流程抓放完成` | `FAILED pick:<tgt>#<rank>: <step>` + `✗` + 记录 `failed_step`/`action_id`/`steps_completed`/`last_trusted_feedback` |
| `<tgt> [rank]`（悬停） | 定位 + IK + `require_ready()` | `move_joints_result(q_f)` | `ActionStatus.SUCCEEDED` | 禁止打印 `✓ 已悬停在` | `FAILED hover:<tgt>#<rank>` + `✗` |
| `estop` / `Esc` / 信号 | 无前置限制 | `bot.estop()` + `_drain_cmd_queue()` | 递增 `cmd_epoch`、锁存 `interrupted` 与 `inhibit_exit_motion` | 禁止队列中残留命令继续执行、禁止退出自动停泊 | `STOPPED` + 明确提示软件急停不等同于物理安全确认 |

---

## 2. 修复前离线复现证据与改动文件清单

### 2.1 修复前实测（`C:\Robotic\runtime_logs`，`msdk`）

向 V6 注入 `set_gripper_position=False`、`safe_park=False`、`move_joints=False`，依次送入 `close 300`、`move park`、`scan`、`quit`，修复前仍全部打印虚假成功：
- `✓ 手动慢速合爪 -> 300 (速度 sg=40，可用 sg 10 调更慢)`
- `✓ 已平滑回到安全停泊位（继续保持在线）。`
- `✓ 已回高空观察位`

### 2.2 本次改动文件清单

| 文件 | 变更类型 | 变更摘要 |
|---|---|---|
| [projects/grasp/03_inference_deploy/scripts/v6_task_runner.py](../../projects/grasp/03_inference_deploy/scripts/v6_task_runner.py) | 新增 | V6 应用层结构化步骤判定与任务记录辅助模块：`StepOutcome`、`TaskExecutionRecord`、`snapshot_trusted_feedback`、`evaluate_action_result`、`evaluate_grasp_outcome`、`evaluate_release_outcome`、`record_task_result` |
| [projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py](../../projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py) | 修改 | 全部业务命令接入结构化结果判定与失败阻断；`pick` 9 步逐一校验；`estop`/`Esc`/信号清空残留命令队列并递增 `cmd_epoch`；`_cmd_worker` 捕获意外异常并抑制退出运动；保留 `--dry-run` 模拟标识与既有 `test_task_admission.py` 兼容性 |
| [projects/grasp/03_inference_deploy/scripts/test_v6_failure_propagation.py](../../projects/grasp/03_inference_deploy/scripts/test_v6_failure_propagation.py) | 新增 | 8 项 P0-03D 离线故障注入与正常对照测试（覆盖单步命令失败、`zone scan` 阻断、`pick` 5 个故障点逐步阻断、`pick` 9 步正常对照、`hover`/Look-2 失败、`estop` 清队、`dry-run` 与 `TaskExecutionRecord` JSON 契约） |
| [projects/grasp/03_inference_deploy/INTERFACES.md](../../projects/grasp/03_inference_deploy/INTERFACES.md) | 修改 | 补充第五节：V6 应用层失败传播与 `TaskExecutionRecord` 契约说明 |

---

## 3. 全量离线复测结果（`C:\Robotic\runtime_logs`，`msdk`，`QT_QPA_PLATFORM=offscreen`）

- **本轮新增 P0-03D 故障注入测试**：
  - `C:\Robotic\projects\grasp\03_inference_deploy\scripts\test_v6_failure_propagation.py`：**8/8 OK**（退出码 0）
- **原有已签收基线全量回归（190/190 OK，退出码 0）**：
  - P0-03A 套件（原 7 组 + 2 份 Codex 探针）：**85/85 OK**
  - P0-03B 套件（驱动队列 19 + 桥接 7 + Studio 16 + 3 份 Codex 探针 19）：**61/61 OK**
  - P0-03C 套件（专项 12 + 6 + 6 + 3 份 Codex 探针 9 + 7 + 4）：**44/44 OK**
- **触觉采集 Mock 自检**：`collect_tactile_grasp_bench.py --mock --self-test`：**PASS**（5 条样本，退出码 0）
- **总计**：**198/198 离线单元测试 + 触觉 Mock 自检全部通过，失败 0 项**。

---

## 4. 剩余风险与回退范围

- **未测范围**：以上均为 Windows `msdk` 离线假设备与模拟视觉输出测试；未连接真实 Alicia-M 串口、D405 相机与电子皮肤，未在 Ubuntu 实机及真实物理碰撞/滑落场景验证。
- **回退范围**：可独立删除 `v6_task_runner.py` 与 `test_v6_failure_propagation.py`，并还原 `interactive_hover_console.py` 与 `INTERFACES.md` 的本卡增量，零影响已签收的 P0-03A/B/C 核心层与驱动层代码。

## 5. 交接 032 · Codex 接管修订 · 2026-12-20

先核对工作树与 031 摘要，再运行原探针，复现 4 项失败。直接在 V6 上修改，未更改核心包、驱动、模型、标定或安全参数。

- `interactive_hover_console.py` 统一文本、窗口、信号和队列急停入口。通过短锁协调首次请求与退出，驱动调用在锁外。输入线程不等待业务线程。已排队的业务逐条拒绝，退出与急停仍可用。设备检查返回后再次核查中断。
- `v6_task_runner.py` 新增 `CommandProgress` 与 `StepOutcome.blocks_motion`，区分失败后禁止自动停泊与未决状态下禁止新业务。命令异常及设备失效复用原任务起点、目标、步骤和进度。原报告中清空整个队列、记录通用 command_exception 的做法已替换。
- `test_v6_failure_propagation.py` 保留原 8 项，增加 7 项。覆盖阻塞时急停与去重、未知结果跨设备禁行、零下发拒绝、触觉准入前降级和中途掉线、释放异常、四条单命令隔离验证。时间断言使用可控时钟区分命令开始和异常时刻。
- 仅撤回 032 时按这三个文件的修订范围恢复 030 版本并同步文档，保留原测试、探针及其他工作区改动。不要按第 4 节删除整个模块。撤回会重新引入 031 的四个反例，重新验收前停用相应路径。

后续接入请看 [V6 接口说明](../../projects/grasp/03_inference_deploy/INTERFACES.md)。开发与自复核分别记录，见[验收记录](P0_03D_ACCEPTANCE.md)。
