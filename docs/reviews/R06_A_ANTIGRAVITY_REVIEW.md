# 052 · R06-A 规划阶段桌面净空整改独立交叉审查报告

> 审查方：Antigravity（独立交叉审查工程师）  
> 被审查对象：Codex 完成的 R06-A（`052` [R06_A_TABLE_RECOVERY.md](file:///C:/Robotic/docs/reviews/R06_A_TABLE_RECOVERY.md)），任务书见 [R06_A_ANTIGRAVITY_BRIEF.md](file:///C:/Robotic/docs/reviews/R06_A_ANTIGRAVITY_BRIEF.md)  
> 唯一主仓：`C:\Robotic`  
> 交接序号：`052`  
> 审查日期：2026-12-22  
> 证据目录：`C:\Robotic\runtime_logs\antigravity_r06a_review_052\`  
> 审查性质：**严格只读离线复核**（零修改代码、测试、标定、安全参数、交接板或历史证据；零连接硬件、零真实 SDK I/O、零 GUI 启动、零 Git 写操作）

---

## 最终审查结论

**`B. 有条件同意，需要补充整改`**

- **R06-A 本轮核心目标（`CR-01` 指尖上升绕过腕部防撞、`CR-15` 左右指尖漏读、`table_recovery` 显式脱离防旁路、`AliciaMArmAdapter` 规划拒绝零提交）独立复核全部通过**，允许作为**离线基线**继续推进 `R06-B`，**不放行执行层、真机实验、正式发包或 P3**。
- 给出 **`B`（有条件同意）** 而非 `A` 的原因：在本次 **R06-A 已触及或直接关联的规划与 Studio 直控路径** 中，独立实测发现了若干真实缺口——包括 **`NE-10`（S1：Studio 无规划直控仅查终点，放过真实 CPU MuJoCo 途中 `-59.9 mm` 腕部穿桌）**、**`NE-09`（S2：`sim_workers.py:680-683` 忽略 `_accept_direct_joint_target` 的 `False` 返回仍停力控并改写夹爪目标）**、**`NE-04A`（S2：`plan_joint_sync` 放行超软限位起点 `46.0°`）**、**`NE-08`（S2：`max_step_jump_deg=NaN` 禁用奇异跳变保护）**、**`NE-02`（S2：`check_fk_pose_safety` 对错维/非数值 `q_rad` 抛未捕获异常）** 及 **`NE-11`（S2：`main_window.py` 真机直控先改目标后预检且缺起点检查）**。这些项**不推翻 `CR-01`/`CR-15` 规划拦截本身的修复有效性**，但需在 `R06-B` 或收口前明确补齐/隔离。

---

## 1. 基线、文件摘要与只读完整性核验

| 项目 | 实测值 |
| :--- | :--- |
| Git `HEAD` | `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d` |
| `git status --short -uall` 行数（审查前/后） | `242` / `242`（`Compare-Object` 差异 **`0`**） |
| `runtime_logs/r06a_052/hardware.json` 保护文件 | `11` 份校验，**`HW_CHANGED=0`** |
| `packages/robot_core/robot_core/safety_guard.py` | `4d53215ba4b8714ba9f89f81b38277a67537c2bea36049c58bf236e40825225e` |
| `packages/robot_core/robot_core/trajectory_planner.py` | `757c05f72636587701d1c4a0e093d8400c7678604e520e7b97ccb7009c53fa4e` |
| `apps/studio/sim/sim_workers.py` | `e3ae73cb88a0d290b46df8bb49afee401cbdeae280fb7c7be4c4278184f93a34` |
| `apps/studio/ui_qt/main_window.py` | `dd9d24b81e...`（完整值见 [baseline_hashes.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/baseline_hashes.json)） |
| `packages/robot_core/tests/test_table_guard.py` | `f0c65edfd0...`（完整值见 `baseline_hashes.json`） |
| `packages/robot_core/tests/wheel_table_guard.py` | `0c539b5990...`（完整值见 `baseline_hashes.json`） |
| `packages/robot_core/tests/test_table_recovery.py` | `133af2365a...`（完整值见 `baseline_hashes.json`） |
| `apps/studio/tests/test_grasp_and_safety.py` | `adbd5358f1...`（完整值见 `baseline_hashes.json`） |
| 原包 `robot_core-1.0.2-py3-none-any.whl` | `11e5cbccb8e1e4c106f668e5b8339b466af04d96ef99011ef0d427c679cf7980` |
| 临时包 `robot_core-1.0.2+review.52-py3-none-any.whl` | `5eeb7dea2b968a47f173f0515a7326962bfc85b9a7d083d2551ff9d01b0aa9a3` |

*（注：审查过程中未修改任何既有文件；全部临时脚本、venv 与日志均在 [antigravity_r06a_review_052](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052)。）*

---

## 2. 独立验证矩阵（严格区分运行口径）

### 2.1 真实 CPU MuJoCo 正运动学（复用 `msdk` 数值库，隔离加载被测 `robot_core`）

使用冻结模型 `runtime_logs/p2044_before/{model.mjb,guard.json,qpos.npy}` 与合成 `0 m` 桌面，分别在**三个独立进程**中加载 `old`（原版 `1.0.2`）、`review`（临时安装 `1.0.2+review.52`，核验每个 `.py` 与 wheel 及源码逐字节一致）与 `source`（当前工作树），阻断所有设备 SDK 导入。证据：[mujoco_compare_old.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/mujoco_compare_old.json)、[mujoco_compare_review.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/mujoco_compare_review.json)、[mujoco_compare_source.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/mujoco_compare_source.json)。

| 用例 | 原版 `1.0.2` | 临时包 `1.0.2+review.52` | 当前源码 |
| :--- | :--- | :--- | :--- |
| **Codex 14 点 `q0, q1`**（指尖 `124.89→130.00 mm`，腕部 `50.48→27.70 mm`，10 点越界） | `enabled=True/False` 均 **`ok=True`（14 点）** | `enabled=True/False` 均 **`ok=False`、`idx=4`（`link5=43.37 mm`）、双路径空** | 同左 |
| **`codex_14pt` 安全起点传 `table_recovery=True`** | —（无此参数） | **`ok=False`**（`起点无需脱离`） | 同左 |
| **本轮新增独立反例 `NEW_MUJOCO_01`**（seed `20261223`, idx `24746`, 6 段/7 点，指尖 `80.19→97.45 mm`，腕部 `48.54→31.25 mm`，5 点越界） | `enabled=True/False` 均 **`ok=True`（7 点）** | `enabled=True/False` 均 **`ok=False`、`idx=2`（`link5=42.37 mm`）、双路径空** | 同左 |
| **本轮新增独立反例 `NEW_MUJOCO_02`**（seed `20261223`, idx `254`, 起点腕部 `87.44 mm`、终点 `141.94 mm` 均安全，中点腕部 **`-59.93 mm`** 穿桌） | `plan_joint_sync` 在 `idx=7/80` 拦截（指尖 `-4.9 mm`） | `plan_joint_sync` 在 `idx=7/80` 拦截（`right_tip_site=-4.86 mm`） | 同左（**但 Studio `_accept_direct_joint_target` 放行，见 `NE-10`**） |

### 2.2 受控 FK/IK 探针（隔离进程，阻断设备/Studio/MuJoCo 硬件路径）

证据：[controlled_probe_results.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/controlled_probe_results.json)（脚本：[probe_r06a_controlled.py](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/probe_r06a_controlled.py)）。

| 验证类别 | 独立断言与实测结果 | 结论 |
| :--- | :--- | :--- |
| `CR-15` 左右顺序互换 | `(1, -7)` 与 `(-7, 1)` 均得 `min_clearance_mm=-7.0`、2 条告警 | **通过** |
| 五点同时越界 | 独立手算 `clearance_mm` 与 `margin_mm` 误差 `< 1e-9 mm`，告警 `5` 条，`to_dict()` 含全部 5 点，旧 `min_clearance_mm=-3.5`（双指真实最小） | **通过** |
| 首点越界 + 后点失读/无效 | 5 部件 × `{missing, nan, inf, -inf, None}` 共 25 项全部返回 `blocked=True, invalid_input=True` 且报错点名故障部件*（注：合成探针用 `np.array([0,0,True])` 时 NumPy 自动将 `bool` 转为 `float64(1.0)`，属夹具类型强转而非产品缺陷，未计入产品问题）* | **通过** |
| 阈值边界 | `(2.0, 2.0, 45.0, 45.0, 45.0)` 放行；`tip=1.9999`、`wrist=44.9999` 均阻断 | **通过** |
| 非零桌高 | `0.037`, `0.0`, `-0.05` 精确放行/阻断；**`-0.0104` 在精确边界因 IEEE-754 误差偏严阻断**（见 `NE-NOTE-1`） | **安全（偏严）** |
| `inspect_mujoco_runtime` | 腕低触发 `WRIST_TABLE_COLLISION`、指尖低触发 `TIP_BELOW_TABLE`、`NaN` 关节与 `NaN` 部件均 `blocked=True, invalid_input=True` | **通过** |
| `_table_error` 缺值兜底 | `None`、空 `SafetyReport()`、缺 `clearance_mm`、缺 `margin_mm`、`blocked` 不一致、`min_clearance_mm=None` 全部拦截 | **通过** |
| `NE-03` 独立于 `block_unsafe` | 直接 `SafetyGuard(..., block_unsafe_commands=False)` 调用 `check_table_clearance` 仍返回 `blocked=True` | **通过** |
| 四模式一致性（`joint`/`MoveJ`/`MoveL`/`Arch`） | `safety_block_enabled=True/False` 下：起点违规、途中腕降（`idx=2`）、不对称双指（`idx=1`）全部拒绝且 `q_path_rad==[]`、`xyz_path==[]`；正常路径均 `ok=True` | **通过** |
| 适配器零下发 | `AliciaMArmAdapter.move_cartesian_result`（`MoveJ`/`MoveL`/`Arch` × 腕降/双指/NaN = 9/9）均返回 `REJECTED` / `SAFETY_REJECTED` / `dispatched=False`，假控制器 `stream_joint_path` 与 `send_joint_target` 调用计数均为 **`0`** | **通过** |
| `table_recovery` 防旁路 | **16 类反例 × 4 模式 = 64/64 全部拒绝**（含 `False`、`1`、`"true"`、`None`、`[True]`、`block_enabled=False/1`、安全起点、`0`/`-0.5`/`0.3`/`0.3+1e-13`、健康点退化、新增越界、恢复后再越界、终态未清） | **通过** |
| `table_recovery` 多部件正例 | 初始 4 部件同时越界且第 5 部件 `link6=50.0` 健康，前 3 步全部越界部件均改善 `> 0.3 mm` 且 `link6` 保持不退化，第 3 步全清后第 4 步允许 `link6` 回落至 `48.0 >= 45.0`：**`joint`/`MoveJ`/`MoveL`/`Arch` 4/4 普通拒绝、`table_recovery=True` 通过** | **通过** |

### 2.3 干净隔离虚拟环境（无 `msdk`、无 `mujoco`、无 Studio、无 `.pth`）

在全新 `venv_review_52` 中离线安装 `robot_core-1.0.2+review.52-py3-none-any.whl`：
- `pip check`：`No broken requirements found.`
- 禁用包检查：`present_forbidden: []`，无 `robotic_workspace.pth`，`robot_core.__file__` 严格指向 `venv_review_52\Lib\site-packages\robot_core\__init__.py`。
- Codex `wheel_contract.py`：**`13/13 OK`**；`wheel_table_guard.py`：**`8/8 OK`**。
- 本轮独立干净环境探针 [probe_clean_venv_review52.py](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/probe_clean_venv_review52.py)：**`PASS`**（验证了 `CR-15` 互换、`CR-01` 四模式拦截及四模式多部件正例恢复）。

### 2.4 Studio 直控与抓取仿真（独立复测，无 GUI 启动）

- **提取真实 `_accept_direct_joint_target` 探针**（[studio_direct_probe.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/studio_direct_probe.json)）：8/8 基础场景符合预期（安全通过；腕低/指尖低/起点低/失读/`NaN` 均拒绝且不改写 `target_joints`、不清轨迹）。**但发现了 `NE-09` 与 `NE-10` 两个真实缺陷**（见第 3 节）。
- **独立复跑 `test_grasp_and_safety.py`**（[grasp_sim_retest.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/grasp_sim_retest.txt)）：退出码 `0`。红方块 `X: 0.280→0.399 m`（下沉 `0.02 mm`，最低指尖 `0.2 mm`，双指力 `7466 mN`），`Arch` 回搬 `0.399→0.221 m`；三物体抬升 `13.1/13.6/13.4 cm`。
- **核查 Codex 是否通过改测试掩盖问题**：**未发现恶意削弱或删减断言**。
  - `test_grasp_and_safety.py` 的 `_plan_after_closing` 明确断言了“普通搬运必须先被拒绝且路径为空”，才允许仿真夹具显式请求 `12 mm` 竖直脱离，并把脱离段纳入下沉与最低指尖统计，原 2 mm 阈值未降低；但如 Codex 自己说明，夹紧瞬间的低位起点（`~0.19 mm`）依然存在。
  - `test_table_guard.py:210-213` 与 `wheel_table_guard.py:154-157` 仅把原本已无法穿过新增起点检查的 Mock 占位对象补齐为完整合法起点 `TableSafetyReport`，属于配合新契约的合理夹具更新，且仍严格断言 `broken in plan.reason` 与路径为空。
- **生产调用扫描**：全仓检索 `table_recovery` 确认**没有任何生产代码启用 `table_recovery=True`**（仅 `apps/studio/tests/test_grasp_and_safety.py:71` 与 `packages/robot_core/tests/test_table_recovery.py`）。

---

## 3. 新发现问题与缺口清单

| 编号 | 严重度 | 是否阻断 `052` | 文件与行号 | 简要说明 |
| :--- | :--- | :--- | :--- | :--- |
| **`NE-10`** | **S1** | **条件整改项**（不推翻 `CR-01` 规划拦截，但在 R06-B/直控前必须处理） | [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L482-L501) | Studio 无规划直控仅检查起点和终点姿态，放过真实 CPU MuJoCo 途中 `-59.93 mm` 腕部穿桌 |
| **`NE-09`** | **S2** | **条件整改项** | [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L679-L684) | `set_state` 忽略 `_accept_direct_joint_target` 的 `False` 返回值，关节被拒后仍停止力控并改写 `target_gripper` |
| **`NE-11`** | **S2** | **条件整改项** | [main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L1609-L1628) | 真机直控 `_dispatch_joint_or_gripper` 先覆写 `latest_target_deg` 再做 FK 预检，缺少起点净空检查，且忽略 `sync_plan=True` |
| **`NE-04A`** | **S2** | **条件整改项** | [trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L365-L393) | `plan_joint_sync` 未检查起点 `q0` 是否满足软限位，放行 `q0=46.0°`（超出 `45.0°` 软限位） |
| **`NE-08`** | **S2** | **条件整改项**（并入 `CR-12`） | [trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L322-L327) | `max_step_jump_deg=NaN` 静默禁用奇异关节跳变保护 |
| **`NE-02`** | **S2** | 非阻断（建议顺手收口） | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L351-L358) | `check_fk_pose_safety` 对空/短/字符串 `q_rad` 抛未捕获 `ValueError`/`TypeError` |
| **`NE-01`** | **S3** | 非阻断 | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L323) | `TableSafetyReport(**vars(joints))` 浅拷贝 `alerts` 列表，导致改写调用方传入的 `SafetyReport` |
| **`NE-05`** | **S3** | 非阻断（设计备忘） | [trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L150) | 极小越界（`-0.2 mm`）一步直接回到安全区（`+0.05 mm`，增量 `+0.25 mm`）被判 `脱离进度不足`（偏严但安全） |
| **`NE-07`** | **S3** | 非阻断 | [trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L201) | 非法 `mode="InvalidMode"` 被静默改写为 `"MoveL"` 而非拒绝 |
| **`NE-NOTE-1`** | **S3** | 非阻断（设计备忘） | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L328-L338) | `table_z_m=-0.0104` 恰好等于下限时因 IEEE-754 误差偏严阻断 |

### 关键新问题详情

- **`NE-10` [S1]**：
  - **复现方法**：使用 `NEW_MUJOCO_02`（`mujoco_compare_source.json`）的 `qa, qb`，调用 `sim_workers._accept_direct_joint_target(qb)`。
  - **预期 vs 实际**：预期拒绝（或明确限制只能经 `plan_joint_sync` 移动）；实际 **`plan_joint_sync` 在第 `7/80` 段拦截（`right_tip_site=-4.86 mm`，中点腕部 `-59.93 mm`）**，而 **`_accept_direct_joint_target(qb)` 返回 `True`**。
  - **影响**：仿真界面通过 `set_state(sync_plan=False)` 或拖动滑块/绿球时，两个安全姿态之间仍可能走过腕部/指尖穿桌的中间轨迹。
  - **建议**：在 `sim_workers.py` 明确限制直控仅用于极小步微调（例如跨度 `< 2°`），大跨度一律强制走 `plan_joint_sync`；或在 UI 明确标注“直控不含途中碰撞预检”。

- **`NE-09` [S2]**：
  - **复现方法**：静态审查 `sim_workers.py:679-684`：
    ```python
    else:
        _accept_direct_joint_target(q_rad)
        if cmd.get("gripper") is not None:
            force_ctrl.stop()
            target_gripper = float(np.clip(cmd["gripper"], 0.0, 1000.0))
    ```
  - **预期 vs 实际**：当关节目标因碰撞被拒时，组合命令不应静默停掉持物力控并改写夹爪目标（否则可能意外松爪！）。实际未检查返回值。
  - **建议**：`if _accept_direct_joint_target(q_rad) and cmd.get("gripper") is not None:`。

- **`NE-11` [S2]**：
  - **位置**：`apps/studio/ui_qt/main_window.py:1609-1628`。
  - **问题**：① 第 1610 行在 `check_fk_pose_safety` 之前就覆写了 `self.latest_target_deg`（失败未回滚）；② 未调用 `check_table_clearance` 核验当前起点；③ `sync_plan=True` 参数在真机分支完全被忽略；④ 未消费 `self.real_ctrl.send_joint_target` 的队列拒绝返回值却始终 `return True`。

- **`NE-04A` [S2]**：
  - **复现方法**：`probe_r06a_controlled.py` 中 `plan_joint_sync([46°, 0, 0, 0, 0, 0], [0°]*6)`。
  - **预期 vs 实际**：预期拒绝超软限位起点或显式限幅校验；实际返回 **`ok=True`** 且 **`q_path_rad[0][0] = 46.0°`**（超出 `45.0°` 软限位）。Codex 的 `test_unchecked_joint_sample_never_returned` 仅测了 `k=1` 仍越界的情形，漏掉了 `k=1` 落回软限位内的情况。
  - **建议**：在 `plan_joint_sync` 开头核验 `q0` 是否在软限位内（或在明确允许从越界角回退时显式记录）。

- **`NE-08` [S2]（归属 `CR-12`）**：
  - **复现方法**：`plan_cartesian([0]*6, [0.21, 0, 0.10], mode="MoveL", max_step_jump_deg=float("nan"))`，IK 返回 `34.4°` 跳变。
  - **实际**：正常 `14.0°` 时拒绝，传 `NaN` 时返回 **`ok=True`**。
  - **建议**：在 `plan_cartesian` 入口统一用 `finite_number` 校验 `step_m`、`arch_clearance_m`、`max_step_jump_deg` 均为正有限数。

- **`NE-02` [S2] & `NE-01` [S3]**：
  - `check_fk_pose_safety` 对 `[]` / `[0,0,0]` / `["bad"]*6` 抛出未捕获 `ValueError`/`TypeError`，应前置检查返回 `_invalid(...)`。
  - `TableSafetyReport(**vars(joints))` 应写 `alerts=list(joints.alerts)`（深/浅隔离列表），避免原地篡改调用方 `SafetyReport`。

---

## 4. 明确区分：R06-A 范围 vs 仍开放的后续风险

- **已在 R06-A 关闭（本轮验证有效）**：
  - `CR-01`（规划层指尖微抬绕过 `WRIST_TABLE_COLLISION`、`999` 兜底、普通路径关闭拦截绕过桌下）
  - `CR-15` 中双指检查不完整与提前 `break` 部分
  - `AliciaMArmAdapter` 规划拒绝后零路径提交与 `SAFETY_REJECTED` 语义
- **仍开放、不属于 R06-A 且继续阻断真机/正式发包（下一阶段 `R06-B`+）**：
  - `CR-05`（S0）：`RealRobotController._execute_stream_path` 执行期零 FK 复检、直接提交流式路径与 `POS` 降级绕过
  - `CR-03`（S0）：`set_mit_gains` 传入 `NaN` 进入 MIT 控制帧、`check_and_clamp_joints_deg` 漏放 `NaN`
  - `CR-02`（S1）：`apply_workspace_bounds` 不相交区间围栏倒置
  - `CR-04`（S1）：`read_limits` 关系校验缺失与 `SafetyGuard.__init__` 绕过校验
  - `CR-06`（S1）：普通 `_execute_firmware_move` 遥测失读复用过期缓存误报到位
  - `CR-07`（S1）：`grasp_pose_estimator.py` 重复解析器缺 `table_z_offset_m` 静默回退 `0.0`
  - `CR-11`（S1）：`robot_pack.py` 与 `main_window.py` 导出脚本的异常退出默认停泊/松爪 `900.0`
  - `CR-08`（S2 SemVer 升主版）、`CR-09`（Ubuntu 预检仍锁 `1.0.1`）、`CR-10`（模板 `env_guard.py` 限制 venv 目录名）、`CR-12`（含 `NE-08`、`grid_step_m=0`）、`CR-13`/`CR-14`（构建锁定与升级脚本有效配置对照）
  - **未验证风险**：真实硬件接触与桌面标定误差、采样点之间的连续轨迹包络、FW108 串口 I/O 阻塞、原生 Ubuntu 24.04 运行环境。

---

## 5. 框架完整性、可移植性与工程性专项评估（非阻断 · 渐进收敛优先）

遵照负责人在本次审查中的明确方向：**项目整理是在已有好用成果上的持续优化，目标是“越优化越清晰”，而不是推倒重来或越改越复杂。** 按这一准绳评价 Codex 的 R06-A 改动：

### 5.1 做得好的“收敛”点（值得保持）
1. **单一判定收口清晰**：新增 `SafetyGuard.check_table_clearance`（约 33 行）把原先分散在 FK 与运行时的双指/腕部检查合并成同一份实现，用 `TableSafetyReport` 承载结构化余量，**比改前更短、更清晰、消除了重复逻辑**。
2. **共享 `_table_error` 规则**：将 `MoveJ`/`MoveL`/`Arch`/`plan_joint_sync` 四条路径统一到同一个 `_table_error` 纯函数，没有在四个分支各写一套补丁。
3. **保留既有兼容与零侵入**：没有改动旧的 `min_clearance_mm` UI 语义，没有新增破坏性依赖，没有在生产路径偷开 `table_recovery`。

### 5.2 需要警惕的“复杂化 / 分散化”苗头（给 R06-B/C 的工程建议）
1. **避免补丁式增加新参数与开关组合**：当前 `plan_cartesian` 同时存在 `safety_block_enabled` 与 `table_recovery` 两个正交但互相约束的布尔开关。后续 `R06-B` 整改时，**不要继续往现有函数签名里叠加第 3、第 4 个开关**，保持接口最小、语义单一。
2. **优先收敛“重复的校验与反馈门控”，而不是提前拆包重写**：
   - `safety_config.py` 与 `mujoco_dry_run.py`、`grasp_pose_estimator.py` 的多套配置校验 → 合并复用现有 `safety_config.py`；
   - `_confirm_park` 的新鲜度检查与 `_execute_firmware_move` 的到位检查 → 抽出一个轻量的共享新鲜度 helper；
   - `robot_core` 现有模块在未引入第二台真实机械臂前**不建议大拆大搬**，只需在已有好成果上把边界理清、重复删掉。
3. **给后续 `R06-B` 的最小收敛顺序建议**：
   - **第一批**：修 `CR-05`（执行期预检与版本绑定）+ `CR-03`（MIT 增益/关节 `NaN` 阻断）+ 本报告的 **`NE-09`/`NE-10`/`NE-04A`/`NE-08`**；
   - **第二批**：合并 `CR-02`/`CR-04`/`CR-06`/`CR-07`/`CR-11`（复用已有函数，减少平行实现）；
   - **第三批**：按 `CR-08`/`CR-09`/`CR-10`/`CR-13`/`CR-14` 收口发布、文档与任意命名 venv 可移植性，**再做一次第二方独立复核**。

---

## 6. 复现路径与证据文件

- 报告：[R06_A_ANTIGRAVITY_REVIEW.md](file:///C:/Robotic/docs/reviews/R06_A_ANTIGRAVITY_REVIEW.md)
- 证据目录：[antigravity_r06a_review_052](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052)
  - [baseline_hashes.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/baseline_hashes.json) / [git_status_before.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/git_status_before.txt) / [git_status_after.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/git_status_after.txt)
  - [controlled_probe_results.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/controlled_probe_results.json)
  - [mujoco_compare_old.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/mujoco_compare_old.json) / [mujoco_compare_review.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/mujoco_compare_review.json) / [mujoco_compare_source.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/mujoco_compare_source.json)
  - [studio_direct_probe.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/studio_direct_probe.json)
  - [grasp_sim_retest.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/grasp_sim_retest.txt)
  - [clean_52_independent_probe.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/clean_52_independent_probe.json) / [clean_52_wheel_contract.stderr.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/clean_52_wheel_contract.stderr.txt) / [clean_52_wheel_table_guard.stderr.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_052/clean_52_wheel_table_guard.stderr.txt)
