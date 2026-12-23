# R06-A 第二轮独立交叉复核报告（交接 `054`）

- **审查方**：Antigravity（独立交叉审查工程师）
- **审查对象**：Codex 提交的 `054` R06-A 补充整改（[R06_A_SUPPLEMENT_054.md](file:///C:/Robotic/docs/reviews/R06_A_SUPPLEMENT_054.md)）及临时安装包 `robot_core-1.0.2+review.54-py3-none-any.whl`
- **任务书依据**：[R06_A_REVIEW_BRIEF_054.md](file:///C:/Robotic/docs/reviews/R06_A_REVIEW_BRIEF_054.md)（严格先基于当前源码独立设计攻击性反例，后阅读补充整改报告）
- **独立证据目录**：[antigravity_r06a_review_054](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/)
- **本轮结论**：**B. 有条件同意 R06-A 离线签收，仍需针对性补充小修（重点：`NEW-54-01B` 合法零位微超调锁死）**

> [!IMPORTANT]
> 本轮严格保持对主仓现有源码、标定、参数、历史证据、文档及 Git 状态的**零修改**；未连接真实机械臂、串口、相机或触觉设备，未调用原生 SDK I/O，未启动 GUI，未进入 R06-B / P3 / Ubuntu 实机验收。

---

## 1. 审查范围、工作树基线与完整性核验

### 1.1 Git 与完整性快照

| 检查项 | 实测结果 | 证据文件 |
|---|---|---|
| `HEAD` | `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d` | [head_before.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/head_before.txt) |
| `git status --short -uall`（审查前 / 后） | `247` 条 / `247` 条，**差异 `0` 条** | [git_status_before.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/git_status_before.txt)、[git_status_after.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/git_status_after.txt) |
| `r06a_054/manifest.json` 15 份改动文件 SHA-256 | **15/15 完全匹配**（0 差异） | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/hashes_before.json) |
| `r06a_054/hardware.json` 11 份现役受保护文件 SHA-256 | 审查前 **11/11** 匹配，审查后 **11/11** 不变 | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/hashes_before.json) |
| 历史正式包 `robot_core-1.0.2-py3-none-any.whl` SHA-256 | `11E5CBCCB8E1E4C106F668E5B8339B466AF04D96EF99011EF0D427C679CF7980`（匹配） | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/hashes_before.json) |
| 临时验证包 `robot_core-1.0.2+review.54-py3-none-any.whl` SHA-256 | `80A26C232F7E49DC07686F165768BAE6111846CD89187A6130B42693CFACBECD`（匹配） | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/hashes_before.json) |
| 独立隔离器拦截记录 `blocked_attempts` | 所有探针均为 `[]`（零硬件/SDK/GUI 尝试导入） | `clean_venv_probe.json` / `mujoco_*.json` / `studio_dispatch.json` |

### 1.2 三层验证环境边界

本轮严格区分三类离线证据，不混淆适用范围：

1. **纯净隔离 venv（无 `msdk`/`mujoco`/`studio`/`shared`/`PySide6`/`alicia_m_sdk`/`synriard`/`.pth`）**：离线从 [deps](file:///C:/Robotic/runtime_logs/p201/deps) 普通安装 `robot_core-1.0.2+review.54-py3-none-any.whl`。
2. **`msdk` CPU MuJoCo 复算（冻结 [p2044_before](file:///C:/Robotic/runtime_logs/p2044_before/) 模型与 `0.0 m` 合成桌高）**：分别针对 `worktree`、`wheel54`（`venv_review_54\Lib\site-packages`）、`wheel102`（解包对照）运行同一探针。
3. **Studio AST 抽取闭包 + 假控制器/假队列测试**：直接从工作树 [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py) 与 [main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py) 通过 AST 提取真实函数与控制分支运行，不依赖 Qt 事件循环，也不代表已验证独立安装完整 Studio。

---

## 2. 上一轮（`052`/`053`）问题关闭核查表

以下逐项结论均基于本轮独立实测（未直接复用 Codex 测试结论）：

| 编号 | 问题描述 | 本轮独立核查结果 | 关键实测证据 | 状态 |
|---|---|---|---|---|
| **NE-10** | Studio 普通直控绕过路径检查，途中撞桌/压腕 | **双入口已拦截 + 500 Hz 插值逐点兜底**。`NEW_MUJOCO_01` 第 `2/6` 段 `link5=42.37 mm` 拒绝；`NEW_MUJOCO_02` 第 `7/80` 段 `right_tip_site=-4.86 mm` 拒绝；`sync_plan=False/True` 及多种 `measured≠cmd_joints` 滞后组合均拒绝。绕过入口直接注入 500 Hz 更新分支后，`01` 于第 `21/11/8` 候选（速度 30 / 60 / mocap 2.4）停住，`02` 于第 `119/60/47` 候选停住，所有已放行中间点五部件余量均 ≥ 0 且 `target_joints` 回锁至末个安全 `cmd_joints`。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L106-L331) | **已关闭** |
| **NE-09** | 关节拒绝后仍停力控、改夹爪、抢控制权 | 全部拒绝组合（`01`/`02` × `sync_plan=False/True` × 滞后姿态，以及 `valid_j_nan_g`、`valid_j_bool_g`、`valid_j_str_g`、`invalid_7j_valid_g`、`invalid_nan_j_valid_g`、`invalid_bool_j_valid_g`）均满足：`panel_owns_pose=False`、`target_gripper=123.0`、`target_joints` 未变、`force_ctrl.stop()==0`、`traj_runner.load/clear()==0`。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L118-L363) | **已关闭** |
| **NE-11** | `main_window.py` 提前改缓存、忽略队列拒绝与 `sync_plan`、缺遥测新鲜度校验 | 正常路径：`sync_plan=False/True` 均先调 `plan_joint_sync` 且保留固件 `send_joint_target`；`MoveL`/`Arch` 走 `stream_joint_path`；仅夹爪不读遥测、不改 `latest_target_deg`。异常路径：未使能、断开、`tel=None`、`ts=0`/`9.85`/`9.8999`/`10.01`/`NaN`/`Inf`/`True`/`"10.0"`、`angles_deg` 为 `None`/5轴/7轴/`NaN`/`bool`、规划耗时 `0.12 s > 0.10 s`、队列满返回 `False` 均返回 `False` 且零下发、缓存与 `code_edit` 不变。仿真队列满对 `set_state`/`set_ik_xyz` 失败关闭并保留旧指令，允许 `estop` 抢占。 | [studio_dispatch.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/studio_dispatch.json#L3-L233) | **已关闭**（注：附带发现 3 项非阻断细节 `NEW-54-05A/B/C`） |
| **NE-04A / 04B** | `46° → 44°`（软限 `±45°`）起点未校验即放行 | `plan_joint_sync`、`MoveJ`、`MoveL`、`Arch` 均于 `failed_index=0` 返回 `ok=False`、`path_len=0`、`起始关节超出软限位`；兼容检查 `0° → 46°` 仍正常限幅到 `45.0°`。对比历史 `1.0.2`：放行 `46° → 44°`（`ne04_46_to_44_joint_ok=true`）。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L6-L36)、[mujoco_wheel102.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_wheel102.json#L23) | **已关闭**（但引发新问题 **`NEW-54-01B`**，见第 6 节） |
| **NE-07** | 无效 `mode` 被静默当作 `MoveL` | `"bad"`、`""`、`None`、`123`、`"movel"` 均返回 `ok=False`、`无效运动模式`。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L37-L58) | **已关闭** |
| **NE-08** | `max_step_jump_deg=NaN/+Inf` 等参数绕过 | `step_m`、`arch_clearance_m`、`max_step_jump_deg`、`max_step_deg` × 9 种非法值（`NaN`/`±Inf`/`0`/`-1`/`True`/`False`/`"3"`/`None`）共 **36/36** 全部拒绝。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L59-L62) | **已关闭** |
| **NE-02** | 空/1D/3D/5D/7D/嵌套/布尔/字符串向量截断或强转 | 14 类非法向量（含 `np.array([True]*6)`）在 `finite_vector`（纯净 venv 16/16）、`check_fk_pose_safety`（`msdk` 14/14）、`plan_joint_sync` 与 `plan_cartesian` 均严格拒绝。 | [clean_venv_probe.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/clean_venv_probe.json#L25-L140)、[mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L63-L66) | **已关闭** |
| **NE-01** | `TableSafetyReport` 与输入 `SafetyReport` 共享 `alerts`/关节列表别名 | 修改返回的 `tbl_rep.alerts` 和 `tbl_rep.clamped_joints_deg[0]=999.0` 不影响原 `base_rep`；对象引用独立。 | [clean_venv_probe.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/clean_venv_probe.json#L141)、[mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L67) | **已关闭** |
| **NE-05** | `table_recovery` 严格进步门槛未被削弱 | `-0.20 → +0.05` 与精确 `0.0 → +0.30` 均以 `脱离进度不足` 拒绝；合法逐步抬升放行。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L68-L74) | **保持未削弱** |
| **NE-06** | `table_recovery` 终点仍越界拦截 | 终点 `link4=39.00 mm < 45.00 mm` 于 `failed_index=4` 拒绝。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L75-L79) | **保持未削弱** |
| **NE-03** | `safety_block_enabled=False` 仍不可绕过桌面/腕部检查；原 14 点反例 | `joint`/`MoveJ`/`MoveL`/`Arch` 禁用围栏后仍于 `failed_index=1` 拒绝；052 原 14 点合成反例在 `True`/`False` 下均于 `failed_index=3`（第 4 点）拒绝。 | [mujoco_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/mujoco_worktree.json#L80-L103) | **保持未削弱** |
| **NE-NOTE-1** | 负桌高 `-0.0104 m` 浮点边界 | 精确边界 `margin_mm` 为 `0.0`，`+1 µm` 边界为 `~0.001 mm`，二者在 `check_table_clearance` 均正常通过（无放宽）。 | [clean_venv_probe.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_054/clean_venv_probe.json#L146-L164) | **保持未削弱** |

---

## 3. 本轮独立实测证据（按三层环境分列）

### 3.1 纯净隔离 venv（`venv_review_54`，无 `mujoco` / `studio` / `.pth`）

| 测试项 | 结果 | 备注 |
|---|---|---|
| `pip install --no-index --find-links runtime_logs\p201\deps` | 退出码 `0` | 普通 wheel 安装，无 `--no-deps`、无 editable |
| `pip check` | 退出码 `0` | `No broken requirements found.` |
| `robot_core.__file__` 导入来源 | `...\venv_review_54\Lib\site-packages\robot_core\__init__.py` | `inside_venv_site=true`，版本 `1.0.2+review.54` |
| 禁现包扫描 (`studio`/`shared`/`mujoco`/`PySide6`/`alicia_m_sdk`/`synriard`) | 全部 `null` | 无任何工作区/GUI/SDK 泄漏 |
| `wheel_contract.py` | **13/13 通过** | 退出码 `0` |
| `wheel_table_guard.py`（stdin `-I -B -` 模式） | **8/8 通过** | `Ran 8 tests in 0.190s`（直接以文件路径运行按设计提示 `Use verify_wheel.py in msdk`） |
| `probe_clean_venv.py` | 退出码 `0` | 28/28 `.py` 字节级一致；25/25 后期非法部件值（含 Python `bool`）压过早期碰撞；`trajectory_planner` 缺失 `mujoco` 报错清晰 |
| 额外观察：`check_fk_pose_safety` 无 `mujoco` 调用 | 抛 `ModuleNotFoundError` | `safety_guard.py:365` 在 `finite_vector` 前执行 `import mujoco`（S3） |
| 额外观察：`check_and_clamp_joints_deg` / `sanitize_real_command` 对 7 轴/NaN | 仍截断前 6 轴 | `check_and_clamp_joints_deg([nan,...])` 返回 `level=ok, blocked=False`；`sanitize_real_command` 已拦截 `NaN` 但对 7 轴返回 `traj_len=1`（S3，见第 6 节） |

### 3.2 `msdk` CPU MuJoCo 对照（`p2044_before` + `0.0 m` 合成桌高）

| 场景 / 反例 | 历史 `1.0.2` | 工作树 `worktree` | 临时包 `1.0.2+review.54` |
|---|---|---|---|
| `NEW_MUJOCO_01` (`plan_joint_sync`, `enabled=True/False`) | 均放行 (`ok=True`) | 均第 `2/6` 段拒绝 (`link5=42.37 mm`) | 均第 `2/6` 段拒绝 (`link5=42.37 mm`) |
| `NEW_MUJOCO_02` (`plan_joint_sync`, `enabled=True/False`) | `True` 第 7 段拒 / `False` 放行 | 均第 `7/80` 段拒绝 (`right_tip=-4.86 mm`) | 均第 `7/80` 段拒绝 (`right_tip=-4.86 mm`) |
| `NEW_MUJOCO_01` 绕过入口直驱插值停机点（30 / 60 / mocap 2.4） | 无逐点防护 | 第 `21 / 11 / 8` 候选拦截，已放行最小腕高 `45.062 / 45.062 / 45.418 mm` | 完全一致 |
| `NEW_MUJOCO_02` 绕过入口直驱插值停机点（30 / 60 / mocap 2.4） | 无逐点防护 | 第 `119 / 60 / 47` 候选拦截，已放行最小指尖 `2.174 / 2.174 / 2.315 mm` | 完全一致 |
| `NE-04`：`46° → 44°` | 放行 (`ok=True`) | 4 模式全在 `failed_index=0` 拒绝 | 完全一致 |
| **`NEW-54-01A`**：软限边界 `rad→deg→rad` 往返 | 未测 | `0` 拒绝 | `0` 拒绝 |
| **`NEW-54-01B`**：合法 Home `J2=0.0005°` 微抖动 → ready | 未测 | `clamp` 返回 `ok`，但 **`plan_joint_sync` / `plan_cartesian` 均被拒绝** | 完全一致 |
| **`NEW-54-01B`**：真实 `mj_step` 回零 250 步沉降 → ready | 未测 | `max J2=+0.03983°`, `max J3=+0.07252°`, 末态 `J2=+0.03037°`, `J3=+0.03849°` → **`plan_joint_sync` 拒绝锁死** | 完全一致 |
| **`NEW-54-02`**：轨迹运行中抬高桌高 `0.0 → 0.18 m` | 未测 | `traj_runner.active` 分支继续输出 `10/10` 违例指令（最低余量 `-176.46 mm`） | 完全一致 |
| **`NEW-54-03`**：`mocap_ik` 拖动被拒后 `panel_owns_pose` | 未测 | 第 `778` 行在 `_accept_direct_joint_target`（第 `805` 行）前已置 `False` | 完全一致 |
| **`NEW-54-04`**：逐子步 FK CPU 开销（2,000 次） | 未测 | 均值 `122.36 µs` / P95 `149.11 µs` / P99 `197.43 µs`（`mj_step` 均值 `34.30 µs`），8 子步占 16 ms 帧 **`6.12%`** | 均值 `123.07 µs` / P95 `148.17 µs` / P99 `235.04 µs`（`mj_step` `32.74 µs`），占 **`6.15%`** |

### 3.3 Studio 假闭包 / 假控制器 / 假队列测试（`main_window.py`）

- 真实模式正常入队：6 种组合（`joint_sync_False/True`、`gripper_only`、`cart_MoveL/Arch/MoveJ`）全部按预期分流；`joint_sync_False/True` 实测 `latest_target_deg` 均为 `np.rad2deg(np.deg2rad([1,2,3,4,5,6]))`（与 `[1,2,3,4,5,6]` 差 `~4.4e-16°`，`allclose=True`）。
- 遥测异常/过期/未来时间/非法维度：16 组用例在关节与笛卡尔两个入口 **16/16 拒绝**，零下发，缓存与 `code_edit` 零改动。
- 规划期间耗时超过 `100 ms`（`0.12 s`）：关节入口与笛卡尔入口均拒绝下发；但笛卡尔入口静默返回未调用 `_override_safety_banner`（见 `NEW-54-05B`）。
- **新增反例 `NEW-54-05A`**：仿真模式下 `_dispatch_cartesian([0.28, 0.0, 0.14, nan], "MoveL", 0.05)` 与 `xyz={0: 0.28, 1: 0.0, 2: 0.14}` 均被 `check_cartesian_target` 接受并入队 `cmd_q`；且 `block_unsafe=False` 时 `[0.28, 0.0, -0.05]` 也通过 `c_rep.blocked` 入队（后续依赖 worker 端规划器拦截）。
- **新增反例 `NEW-54-05C`**：队列满导致 `_dispatch_joint_or_gripper` 返回 `False` 后，`_jog_joint` 仍向状态栏写入 `"⌨ 步进 J1 +1.0° → +1.0°"`，`_jog_gripper` 仍写入 `"⌨ 夹爪微调 → 580"`。

### 3.4 既有离线回归复跑

| 测试套 | 命令/条件 | 结果 |
|---|---|---|
| [test_table_recovery.py](file:///C:/Robotic/packages/robot_core/tests/test_table_recovery.py) | `msdk` + `PYTHONPATH` 含 `packages/robot_core/tests` | **15/15 通过**（`0.065s`） |
| [test_table_guard.py](file:///C:/Robotic/packages/robot_core/tests/test_table_guard.py) | `msdk -I -B` | **11/11 通过**（`0.626s`） |
| [test_architecture_boundaries.py](file:///C:/Robotic/packages/robot_core/tests/test_architecture_boundaries.py) | `msdk -I -B` | **7/7 通过**（`0.181s`） |
| [test_studio_motion_gate.py](file:///C:/Robotic/apps/studio/tests/test_studio_motion_gate.py) | `msdk -I -B` | **3/3 通过**（`0.127s`） |

> 附注：`test_table_recovery.py` 以 `from test_table_guard import limits` 导入同级测试文件，若直接从仓库根以 `python -I` 运行会报 `ModuleNotFoundError: No module named 'test_table_guard'`（非产品代码缺陷）。

---

## 4. 工作树源码与临时包 `1.0.2+review.54` 一致性核验

- **包内 `.py` 字节级一致性**：wheel ZIP、已安装 `venv_review_54\Lib\site-packages\robot_core`、工作树 `packages\robot_core\robot_core` 三方共 **28 份 `.py` 文件，0 差异（100% 字节一致）**。
- **包内非 `.py` 成员**：仅 `dist-info/{METADATA,RECORD,WHEEL,top_level.txt}` 及 `robot_core/profiles/mock_robot_dev.yaml`，无现役标定、无 `hardware/` 文件、无绝对路径泄漏。
- **行为一致性**：`mujoco_worktree.json` 与 `mujoco_wheel54.json` 在 `synthetic`、`mujoco_pairs`、`ne09_invalid_combos` 及 `NEW_54_01A/01B/02/03` 上 **100% 相等**。

---

## 5. 架构合理性专项评估（面向“渐进收敛 / 越优化越清晰”）

1. **`robot_core` 复用情况**：良好。`sim_workers.py` 与 `main_window.py` 均直接复用 `robot_core.safety_guard.finite_vector`、`robot_core.safety_config.finite_number` 及 `TrajectoryPlanner`，没有在 Studio 中复制一份独立的桌高碰撞算法。
2. **重复安全逻辑评估**：总体可控。`sim_workers.py` 中 `_accept_direct_joint_target`（第 494–502 行）调用 `_checked_joint_plan` 后再次调用 `safety.check_fk_pose_safety` 属于轻微冗余（规划器已检查末点），但不构成架构污染，可在后续收敛时顺手简化。
3. **过度设计与复杂度**：无过度抽象。改动集中在校验、原子提交、起点检查和逐点兜底，保持最小变更原则，没有引入额外框架层或全局状态。
4. **500 Hz 实时性开销**：实测逐子步 FK 平均 `122–123 µs`（约 `3.6× mj_step`），8 子步合计约 `0.98 ms`，占 16 ms 帧预算 **6.1%–6.2%**（含 `mj_step` 合计 **~7.8%**）。对当前桌面 CPU 仿真无显著瓶颈，且仅在直控未完成收敛时触发；未来若迁移低算力平台或高自由度模型，可在“关节变化超过小阈值”时再调用 FK。
5. **跨平台与可移植性**：核心 `robot_core` 已通过纯净 venv 隔离验证（零 Windows 绝对路径、零 Studio/SDK 依赖），继续符合后续 Ubuntu 移植和科研项目复用方向。

---

## 6. 本轮新发现问题分级清单

| 编号 | 严重等级 | 文件与行号 | 复现与输入 | 预期结果 | 实际结果 | 影响 | 最小渐进整改建议 | 是否阻断 `054` |
|---|---|---|---|---|---|---|---|---|
| **NEW-54-01B** | **S1** | [trajectory_planner.py](file:///C:/Robotic/packages/robot_core/robot_core/trajectory_planner.py#L173-L176)（对比 [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L236)） | `probe_mujoco_adversarial.py --source worktree`；① 合法 Home 微抖动 `[0, 0.0005°, 0, 0, 0, 0]` → `[0, -75°, -65°, 0, -40°, 0]`；② `p2044_before` 命令 `[0]*6` 后 `mj_step` 250 步沉降（`J2=+0.0304°`, `J3=+0.0385°`）→ ready | 保持拒绝 `46°→44°` 等真实越限，但不应因回零位（`J2/J3=0°`）的微小伺服超调/传感器抖动锁死向软限内侧恢复的规划 | `SafetyGuard.check_and_clamp_joints_deg` 返回 `ok`，但 `_start_error` 零容差直接拒绝，导致机械臂被困在合法 Home 附近无法移开 | **本轮 `054` 新增逻辑引入的真实可用性/可靠性回归**，在仿真与真机回零静差下均可触发 | 在 `_start_error` 中允许与 `SafetyGuard` 对齐的小容差 **或** 明确区分“严重超限（如 >`0.1°` 或超出硬限）”与“回零微超调且目标朝软限内侧单调回归”，并对 `46°→44°` 继续严格拒绝；同时补充回归测试覆盖 `J2/J3=+0.04° → ready` 与 `46°→44°` | **是（建议修复后签收 A）** |
| **NEW-54-05A** | **S2** | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L277-L281)、[main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L1686-L1689) | `probe_studio_dispatch.py`；`sim` 模式下传入 `xyz=[0.28, 0.0, 0.14, nan]`、`xyz={0:0.28, 1:0.0, 2:0.14}`；或在 `block_unsafe=False` 时传入 `[0.28, 0.0, -0.05]` | 在入口即拒绝非法维度/类型和低于 `TABLE_Z_FLOOR` 的目标，不入队畸形载荷 | 均返回 `True` 并写入 `cmd_q`（后续依赖仿真 worker 兜底） | 边界校验不一致，增大错误载荷入队概率 | 在 `check_cartesian_target` 复用 `finite_vector(xyz, 3, "xyz")`；在 `main_window.py:1687` 同步拦截 `TABLE_Z_FLOOR` / `invalid_input` | 建议顺手小修（可与 `NEW-54-01B` 同批） |
| **NEW-54-02** | **S2** | [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L674-L688)、[sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L848-L851) | `probe_mujoco_adversarial.py --source worktree`；加载 `z_min=0.0802 m` 的合法 `MoveJ` 后调用 `apply_workspace_bounds(..., z_table_m=0.18)`，步进真实 `traj_runner.active` 分支 | 桌高动态抬升后应立即清除或重新校验在途轨迹，不得继续下发低于新桌面的指令 | `traj_runner.active` 分支继续输出 `10/10` 违例指令，最小余量 `-176.46 mm` | 工作区切换期间的运行期安全空窗（直控分支已防护，轨迹分支未防护） | 在 `set_active_workspace` 中若 `traj_runner.active` 则先 `clear()` 并锁存当前 `cmd_joints`（或归入 R06-B 统一运行期复核） | **否（归入 R06-B 运行期防护）** |
| **NEW-54-03** | **S3** | [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L778-L805) | 静态 AST 验证 + `mocap_ik` 拖动逻辑 | 仅在 `_accept_direct_joint_target` 返回 `True` 后再放弃 `panel_owns_pose` | 第 `778` 行提前将 `panel_owns_pose` 置为 `False` | 轻微 UI 协同状态偏差，不影响运动安全 | 将 `panel_owns_pose = False` 移到 `accepted` 为 `True` 之后 | 否 |
| **NEW-54-05B** | **S3** | [main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L1708-L1709) | `probe_studio_dispatch.py`；`plan_cartesian` 耗时 `0.12 s` | 与 `_dispatch_joint_or_gripper:1645-1647` 一致地提示横幅 `起点反馈已过期` | 静默返回 `False`，未调用 `_override_safety_banner` | 操作员难以获知指令为何未执行 | 增加一行 `_override_safety_banner("danger", "起点反馈已过期", 3.0)` | 否 |
| **NEW-54-05C** | **S3** | [main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L906-L907)、[main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L913-L914) | `probe_studio_dispatch.py`；`send_joint_target` 返回 `False` 时调用 `_jog_joint` / `_jog_gripper` | 仅在分发返回 `True` 时更新状态栏步进提示 | 返回 `False` 时仍显示 `"⌨ 步进 J1 +1.0° → +1.0°"` / `"⌨ 夹爪微调 → 580"` | 轻微状态栏误导 | 外包 `if self._dispatch_joint_or_gripper(...):` | 否 |
| **OBS-54-01** | **S3** | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L365) | `probe_clean_venv.py`；在无 `mujoco` 的纯净 venv 中调用 `check_fk_pose_safety(None, None, bad)` | 理想情况先做输入校验再导入可选依赖（或文档注明 `mujoco` 前置） | 先 `import mujoco` 抛出 `ModuleNotFoundError` | 非安全问题；纯净 venv 正常调用方不应调 FK | 文档说明或调整 `finite_vector` 至 `import mujoco` 之前 | 否 |
| **OBS-54-02** | **S3** | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L228)、[safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L537) | `probe_clean_venv.py`；7 轴输入或 `NaN` 传入旧接口 | 长期方向应统一使用 `finite_vector(q, 6)` | `check_and_clamp_joints_deg` 与 `sanitize_real_command` 仍截断前 6 轴（后者已拦 `NaN`） | 旧兼容接口残留，未影响本轮规划/直控主链 | 列入后续收敛清单，避免本轮扩大范围 | 否 |

---

## 7. R06-A 范围与 R06-B 及后续开放风险边界

- **属于 R06-A 范围（本轮收口）**：桌高/腕部五部件统一净空判定、显式脱离规则、规划与 Studio 直控/调度入口安全闭环、参数与报告隔离、`NEW-54-01B` 合法零位微超调回归修复、以及建议顺手收口的 `NEW-54-05A` 入口向量校验。
- **属于 R06-B 及后续范围（本轮明确未覆盖、不因此否定 R06-A）**：
  - 真机流式执行（`stream_joint_path`）与固件单点 MoveJ（`send_joint_target`）期间的动态桌面复核与取消竞态；
  - `NEW-54-02` 在途轨迹遇动态工作区/桌高变更的运行期清轨策略；
  - 连续实体包络与夹爪随动几何（当前仍为 5 个离散参考点）；
  - 真机传感器时间戳新鲜度（当前 `main_window.py` 校验的是主机轮询 `perf_counter()` 时间戳，不能证明下位机采样新鲜度）；
  - 完整 Qt GUI 事件循环联调、真实硬件 I/O、Ubuntu 实机验收与 P3。

---

## 8. 最终结论与签收建议

- **最终结论**：**B. 有条件同意 R06-A 离线签收，仍需针对性补充小修。**
- **判定理由**：
  1. 上一轮 `052`/`053` 全部 9 项问题（`NE-10`、`NE-09`、`NE-11`、`NE-04A/04B`、`NE-08`、`NE-02`、`NE-01`、`NE-07`）均已在本轮三层独立实测中确认关闭，且 `NE-05`、`NE-03`、`NE-06` 与负桌高浮点边界未被削弱，`worktree` 与 `1.0.2+review.54` 28/28 字节级一致、架构清晰无过度设计。
  2. 但本轮独立构造的 **真实 CPU MuJoCo 回零沉降反例 `NEW-54-01B`** 实证：本轮新增的零容差 `_start_error` 会在合法 Home 位（`J2/J3=0°`）发生 `~0.03°–0.07°` 正常伺服/仿真超调后**锁死向安全位回归的路径**。这是一个小而明确、修复成本极低的 R06-A 回归缺陷。
- **建议动作**：Codex 针对 `NEW-54-01B` 做最小渐进修复（推荐同时顺手处理 `NEW-54-05A`），补充“合法零位微超调回归 + `46°→44°` 仍拒”的单元测试后，即可升级为 **A（同意 R06-A 离线签收）** 并推进 R06-B。
