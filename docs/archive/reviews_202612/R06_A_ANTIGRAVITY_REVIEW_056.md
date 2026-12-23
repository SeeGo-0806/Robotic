# R06-A 第三轮独立交叉复核报告（交接 `056`）

- **审查方**：Antigravity（独立交叉审查工程师）
- **审查对象**：Codex 完成的 R06-A 最终补修（[R06_A_FINAL_056.md](file:///C:/Robotic/docs/reviews/R06_A_FINAL_056.md)）及临时安装包 `robot_core-1.0.2+review.56-py3-none-any.whl`
- **任务书依据**：[R06_A_REVIEW_BRIEF_056.md](file:///C:/Robotic/docs/reviews/R06_A_REVIEW_BRIEF_056.md)（严格先基于源码与上一轮发现自行设计测试，再对照 `R06_A_FINAL_056.md`）
- **独立证据目录**：[antigravity_r06a_review_056](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/)
- **本轮最终结论**：**A. 同意 R06-A 正式离线签收**

> [!IMPORTANT]
> 本轮严格只读，未修改任何现有源码、标定、配置、硬限位、历史证据、交接板或 Git 状态；未连接真实设备或调用原生 SDK I/O；未启动完整 GUI；未进入 R06-B、Ubuntu 实机验收或 P3。

---

## 1. 审查范围、工作树基线与完整性核验

| 检查项 | 实测结果 | 证据 |
|---|---|---|
| `HEAD` | `ba76d199bdb30798d84eef0a91ed869ebe8d0c7d` | [head_before.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/head_before.txt) |
| `git status --short -uall`（前 / 后） | `251` / `251`，**差异 `0` 条** | [git_status_before.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/git_status_before.txt)、[git_status_after.txt](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/git_status_after.txt) |
| `r06a_056/manifest.json` SHA-256 | **18/18 完全匹配** | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/hashes_before.json) |
| `r06a_056/hardware.json` 受保护现役文件 | 审查前 **11/11**、审查后 **11/11** 不变 | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/hashes_before.json) |
| `robot_core-1.0.2` / `review.54` / `review.56` SHA-256 | 三份 wheel **3/3 完全匹配**（`review.56` = `9E331476...B6ECC89A`） | [hashes_before.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/hashes_before.json) |
| 离线隔离拦截记录 `blocked_attempts` | 全部探针为 `[]` | `mujoco_056_*.json` / `studio_056.json` |

### 三层验证环境边界

1. **纯净隔离 venv**（[venv_review_56](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/venv_review_56/)）：离线普通安装 `1.0.2+review.56`，无 `msdk`/`mujoco`/`studio`/`shared`/`PySide6`/`alicia_m_sdk`/`synriard`/`.pth`。
2. **`msdk` CPU MuJoCo 数值复算**：冻结 `p2044_before`（`0.0 m` 合成桌高），分别对 `worktree` 与 `wheel56` 运行同一探针，且三方（`wheel54`/`worktree`/`wheel56`）独立子进程执行 `dump()` 比对。
3. **Studio AST 抽取闭包 + 假控制器/假队列**：提取真实函数与分支运行，未启动 Qt 主窗口或事件循环。

---

## 2. 重点专项复核：`NEW-54-01B` 回零硬限安全语义

负责人已明确：**不得放宽任何硬限位**；本轮验收不要求机械臂自动跨越硬限位脱困。

| 测试项 | 输入 / 条件 | 预期 | 实测（`worktree` & `wheel56` 完全一致） | 结论 |
|---|---|---|---|---|
| 精确零位 | `[0]*6 → ready` (`[0, -75, -65, 0, -40, 0]`) | 允许规划 | `ok=True` | **通过** |
| J2/J3 微小正向越界 | `1e-9°`、`0.0005°`、`0.04°` × `{joint, recovery, MoveL, Arch, MoveJ}` | 第 0 点严格拒绝，报硬限与轴号角度，原始起点未裁剪，路径为空 | **30/30** 全部于 `failed_index=0` 拒绝，`raw_unmutated=true`，含 `硬限位` 与对应轴号/角度 | **通过** |
| 多轴同时越界 | `J2=+0.01° & J3=+0.02°`；`J2=+0.01° & J1=-151°` | 优先报硬限，列出全部硬越界轴 | 前者报 `J2=+0.01°、J3=+0.02°`，后者优先报 `硬限位（J2=+0.01°）` | **通过** |
| 硬下限越界 | `J1=-157.5°`、`J2=-180°`、`J5=-90.1°` | 全部 5 模式拒绝 | **15/15** 全部于 `failed_index=0` 拒绝，`raw_unmutated=true` | **通过** |
| 合成 `46° → 44°`（软限 `±45°`/硬限 `±70°`） | 4 模式 | 严格拒绝并报 `软限位` | `joint/MoveJ/MoveL/Arch` 4/4 于 `failed_index=0` 拒绝 | **通过** |
| 普通 `mj_step` 回零沉降 | `p2044_before`，6 轴初态 `-0.05 rad`，目标 `0`，步进 250/500/1000/2000 | 持续越硬限时持续拒绝 | 4 检查点 `J2=+0.03037°..+0.03043°`、`J3=+0.03849°..+0.03842°`，**4/4 拒绝** | **通过** |
| Studio 默认重力补偿回零沉降 | `apply_servo_mode_gains(MIT, kp=150, kd=2)` + `step_with_gravity_comp`，步进 250/500/1000/2000 | 未越硬限时通过；如浮点微正越界则严格拒绝 | 250 步 `(-0.00853°, -0.00946°)` **通过**；500 步 `(-0.00002°, -0.00003°)` **通过**；1000 步 `(-0.0°, -0.0°)` **通过**；**2000 步 `J2=+3.77128e-16°` 被严格拒绝**（见 `OBS-56-01`） | **通过（零豁免印证）** |
| 同一规划器恢复 | 先拒 `J2=+0.03037°, J3=+0.03849°`，再分别传 `[0]*6` 与 `ready/2` | 无锁死状态、无自动重放，新合法请求立即通过 | `rejected_bad=true`、`recovered_at_zero=true`、`recovered_at_mid=true` | **通过** |
| UI 真机模式恢复 | 遥测 `J2=+0.04°` 拒 → 更新合法 `[0]*6` 后新发请求 | 拒绝期间零下发、缓存不变；恢复后单次下发 | `ui_01b_ok=true`（`zero_sends_after_bad=true`, `single_send_after_good=true`） | **通过** |

**仿真与真机区分说明**：以上 CPU 步进差异仅反映冻结 MuJoCo 模型在未补偿 vs Studio 默认补偿下的稳态符号差异；**未连接真机**，真实电机零点静差、编码器噪声与机械限位余量仍需后续现场核验。

---

## 3. 上一轮其余问题关闭核查与本轮新增反例

### 3.1 `054`/`055` 问题关闭表

| 编号 | 复核结果 | 关键证据 | 状态 |
|---|---|---|---|
| **NEW-54-05A** | 核心 `check_cartesian_target`（含 `block_unsafe=False`）与界面 `_dispatch_cartesian` 均严格拒绝 `4d_nan`、`dict`、`bool`、`inf`、`len2`、`below_table`、`below_table_and_xy`；合法输入通过且列表副本隔离（调用方事后改 `xyz[2]=-0.05` 不影响入队载荷）。 | [clean_venv_056.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/clean_venv_056.json#L96-L153)、[studio_056.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/studio_056.json) | **已关闭** |
| **NEW-54-03** | 运行真实 `sim_workers.py` 的 `ball_moved` 分支：拒绝时 `panel_owns_pose` 保持 `True`，接受时切为 `False`。 | [mujoco_056_worktree.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/mujoco_056_worktree.json#L203-L206) | **已关闭** |
| **NEW-54-05B** | `plan_cartesian` 耗时 `120 ms` 时返回 `False`、零下发，并调用 `_override_safety_banner` 显示 `"起点反馈已过期"`。 | [studio_056.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/studio_056.json) | **已关闭** |
| **NEW-54-05C** | 假控制器返回 `False` 时 `_jog_joint` / `_jog_gripper` 的 `statusBar.showMessage` 调用次数为 `0`；返回 `True` 时为 `2`。 | [studio_056.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/studio_056.json) | **已关闭** |
| **OBS-54-01** | 无 `mujoco` 的纯净 `venv_review_56` 中：16 类非法向量与硬越界 `[0, +0.01°, 0, 0, 0, 0]` 调用 `check_fk_pose_safety` 均返回结构化 `SafetyReport`（不抛 `ModuleNotFoundError`）；合法 `[0]*6` 按预期抛出 `ModuleNotFoundError: No module named 'mujoco'`。 | [clean_venv_056.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/clean_venv_056.json#L25-L28) | **已关闭** |
| **OBS-54-02** | `check_and_clamp_joints_deg` 与 `sanitize_real_command` 对 `len5`/`len7`/`nan`/`inf`/`bool`/`str`/`nested` 全部失败关闭（`blocked=True`, `invalid_input=True`, `traj=[]`）；硬越界起/终点均报 `HARD_JOINT_LIMIT` 且 `traj=[]`；硬限内纯软超（`J1=151°`）仍正确限幅至 `150.0°`（`blocked=False`）。 | [clean_venv_056.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/clean_venv_056.json#L29-L95) | **已关闭** |

### 3.2 本轮新增独立反例

| 编号 | 场景 | 预期 | 实测 | 结论 |
|---|---|---|---|---|
| **NEW-56-01** | ① 合法起点下发硬越界终点（`J2=+0.5°`、`J1=+160°`）；② 硬越界起点（`J2=+0.04°`）下发组合 `joints+gripper` vs 仅 `gripper` | 终点硬越界拒绝且零副作用；硬越界起点组合指令拒绝且零副作用，仅夹爪允许动作但不动关节 | 全部符合（`combined_rejected_zero_side_effects=true`, `gripper_only_accepted_joints_unchanged=true`） | **通过** |
| **NEW-56-02** | `sim_workers._execute_planned_cartesian`（`MoveL`/`Arch`/`MoveJ` 带 `gripper_after=500`）的非对称滞后：`measured` 硬越界/`cmd_joints` 合法，以及反之 | 均拒绝，零 `traj_runner.load`、零 `force_ctrl.stop`、夹爪目标不变；双合法正常通过 | **9/9** 全通过 | **通过** |
| **NEW-56-03** | `_dispatch_cartesian` 与 `check_cartesian_target` 传入超大整数 `10**400`（触发 `float()` `OverflowError` 路径） | 结构化拒绝，无未捕获异常 | `sim_exc=null`, `real_exc=null`, `blocked=true`, `invalid_input=true` | **通过** |

---

## 4. `050` 回归摘要变化专项取证与安装包一致性

### 4.1 `050` 摘要差异独立取证（[digest_050_diff.json](file:///C:/Robotic/runtime_logs/antigravity_r06a_review_056/digest_050_diff.json)）

在 3 个隔离 `msdk` 子进程中分别执行 `test_alicia_planning_boundary.dump(use_core=True)`：

- `wheel54` 摘要：`48132a0c047804888b72adf1eeb74e04ccdee17d6c0590bdabb8751d339cf966` — **与历史 [before_probe.txt](file:///C:/Robotic/runtime_logs/r06_050/before_probe.txt) 100% 一致**。
- `worktree` 摘要：`a24f63368b166889baec5495006cb4e3ca68f216128821665cf41645f3971e26`。
- `wheel56` 摘要：`a24f63368b166889baec5495006cb4e3ca68f216128821665cf41645f3971e26` — **`worktree == wheel56`**。
- 全结构逐项对比（`34` 份报告 / `5` 份规划 / `46` 档速度）：
  - **变动报告键仅 2 项**：`["j1_4", "j2_4"]`（分别是 `J2=+1.0°` 与 `J3=+1.0°`）。
  - **字段级差异**：均为 `blocked: false → true`、`alerts[0].code: SOFT_JOINT_LIMIT → HARD_JOINT_LIMIT`，`clamped_joints_deg` **完全未变**。
  - **规划差异**：`[]`（0/5 变化）。
  - **速度表差异**：`[]`（0/46 变化）。

**取证结论**：变化 **100% 源自硬限位保护强化**，不存在修改测试预期以掩盖功能退化的情况。

### 4.2 `1.0.2+review.56` 包一致性与离线套件复跑

- **字节级一致性**：wheel ZIP、已安装 `venv_review_56\Lib\site-packages\robot_core`、工作树 `packages\robot_core\robot_core` 三方 **28/28 份 `.py` 文件 0 差异**；无 `studio`/`shared`/`hardware`/绝对路径泄漏。
- **纯净 venv**：`pip check` 通过，`wheel_contract.py` **13/13**，`wheel_table_guard.py` **8/8**，禁现包扫描全部 `null`。
- **工作树 vs `wheel56` 行为一致性**：`new_54_01b`、`new_56_01`、`new_56_02_cart_lag`、`new_54_03_mocap` 及 `non_regression`（除基准计时外）**100% 相等**。
- **核心既有防护复跑**：`NEW_MUJOCO_01`（第 2/6 段拒绝，直驱第 `21` 候选停住）、`NEW_MUJOCO_02`（第 7/80 段拒绝，直驱第 `119` 候选停住）、原 14 点合成反例（第 `3` 索引/第 4 段拒绝）、正常 `Arch` 路径（`ok=True`）。
- **既有离线测试套**：`test_table_recovery.py` **18/18**、`test_table_guard.py` **11/11**、`test_architecture_boundaries.py` **7/7**、`test_studio_motion_gate.py` **6/6**、`test_grasp_and_safety.py` **ALL PASS**。

---

## 5. 架构合理性与性能复核

- **`robot_core` 统一核心**：`start_error`、`finite_vector`、`check_cartesian_target`、`check_and_clamp_joints_deg` 均收敛于 `robot_core.safety_guard`，Studio 仅调用不重复造轮子；保持跨平台与独立安装兼容性。
- **复杂度与可维护性**：改动克制清晰，无多余框架层或全局状态；所有 `hard/soft` 限位判断语义一致。
- **性能**：1,000 次 FK 检查均值 `78.3 µs`（工作树）/ `81.6 µs`（`wheel56`），P99 `96.41 µs`，8 子步占 16 ms 帧约 **`3.92%`**，**无性能退化**（较 `054` 的 `~117–123 µs` 持平或更低）。

---

## 6. 残余 S3 观察与 R06-B 开放风险登记（均不阻塞 R06-A）

| 编号 | 等级 | 归属 | 位置 | 事实说明 | 建议 |
|---|---|---|---|---|---|
| **OBS-56-01** | **S3** | R06-A 观察（不阻断） | [safety_guard.py](file:///C:/Robotic/packages/robot_core/robot_core/safety_guard.py#L237) | Studio 重力补偿（`kp=150, kd=2`）2000 步沉降时出现 IEEE-754 末位噪声 `J2=+3.77128e-16°`，`start_error` 严格按硬限拒绝。符合“硬限零豁免”要求；仅作工程提示 | 在真机/仿真 UI 提示中明确区分“微小编码器/浮点噪声导致的超硬限”与大角度越限，排查时先核对实测零位标定而非放宽硬限 |
| **OBS-56-02** | **S3** | UI 细节（不阻断） | [main_window.py](file:///C:/Robotic/apps/studio/ui_qt/main_window.py#L1127-L1128) | `_on_lesson_jog_joint_delta` 在 `_dispatch_joint_or_gripper` 返回 `False` 时仍向状态栏打印微调提示（`1` 次） | 下次触及教程页时补上 `if self._dispatch_joint_or_gripper(...):` |
| **NEW-54-02** | **S2** | **R06-B 首项** | [sim_workers.py](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L674-L688)、[848-851](file:///C:/Robotic/apps/studio/sim/sim_workers.py#L848-L851) | 工作区/桌高动态抬升后，已加载的 `traj_runner.active` 轨迹继续输出违例指令 | R06-B 首个阻断用例：切换约束时使旧轨迹失效并核对当前状态 |
| **R06-B 范围** | — | **R06-B** | 执行层 | MIT 流式控制、POS 降级、执行期动态桌高/硬限复核、连续实体包络、真实下位机传感器时间戳新鲜度、Ubuntu 实机与 P3 | 按下节建议顺序推进 |

---

## 7. 最终结论与 R06-B 开发建议

### 最终结论
**A. 同意 R06-A 正式离线签收。**

R06-A 规划与入口安全防护层在三轮独立交叉审查后已形成完整闭环：硬限零豁免语义清晰、上一轮全部 6 项问题及观察点均已关闭、3 项本轮新反例全通过、`050` 摘要变化经取证 100% 源自硬限强化、`1.0.2+review.56` 与工作树 28/28 字节级一致且无硬件/工作区泄漏。

### 对 R06-B 执行层安全整改的建议

1. **首个阻断用例 — 动态约束变更（`NEW-54-02`）**：在 `set_active_workspace`（及真机侧等效接口）更新桌高/围栏时，原子撤销在途 `traj_runner` / 流式轨迹，锁存安全目标并重新核对当前状态；若当前姿态已低于新桌面，明确告警并仅允许显式合规动作。
2. **统一执行期安全检查边界**：将 `stream_joint_path`（MIT 100 Hz 流控）与固件单点 MoveJ / POS 降级路径纳入同一套“逐段/关键帧净空 + 原始硬限 + 取消竞态”验收矩阵，确保 `safety_guard` 仍作为唯一判定核心。
3. **补齐时间源与状态栏一致性**：区分“主机轮询 `perf_counter()`”与“下位机采样时间戳”；顺手收口 `OBS-56-02`（教程页步进提示），并在 UI 层对 `OBS-56-01` 类零位微越界给出清晰排查引导。
4. **保持小步收敛与可移植发布节奏**：待 R06-B 离线签收后，再决定是否统一升级正式 `robot-core` 版本号（如 `1.0.3` 或 `1.1.0`）并推进 Ubuntu 24.04 同 wheel 验收，之后再评估 P3 真实抓取基线。
