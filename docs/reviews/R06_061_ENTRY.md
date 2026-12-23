# R06-061 · entry 组（G1 Stage 5 抓取入口 & M2 运动桥接）离线整改交付记录

日期：2026-12-23 · 分组：`entry`（G1 / M2） · 仅离线代码与隔离测试交付（无设备连接、无真机授权）

> **运行状态说明（Headless 约束）**：本次派工处于无命令 headless 模式，按派工要求仅使用文件读写/编辑工具完成源码、启动器 04、测试与文档交付，**未在本地执行终端命令或实跑测试**；全量隔离测试与 Git 核对交由 Codex 独立执行。

---

## 1. 交付文件清单（严格限定在 entry 组允许范围）

| 文件 | 变更类型 | 说明 |
|---|---|---|
| `projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py` | 修改 | 彻底移除原厂 SDK/D405 直连与退出自动张爪/回零；`allow_abbrev=False` + `--dry-run`/`--execute` 互斥；`--execute` 在任何硬件/文件初始化前返回退出码 `4`；默认 `--dry-run` 接入现有 P1 只读回放链（合成样本或已提交 `--replay-trial`） |
| `projects/grasp/03_inference_deploy/scripts/test_stage5_grasp_entry.py` | 新增 | `msdk` 隔离进程专项测试（静态 AST 边界、互斥/反缩写、`--execute` 硬阻断、P1 合成/已提交回放、中断零动作与信号恢复、启动器 04 静态核对） |
| `projects/auto_real2sim/02_safe_auto_capture/capture_core/motion_backend.py` | 修改 | 保留 `allow_real_robot=False` 默认硬锁与严格布尔校验；`SegmentMotionPlan` 新增可选 `workspace_gen`（为 `None` 时 `to_spec_dict()` 字节完全不变）；`StudioRealRobotMotionAdapter.execute_segment` 禁止未绑定计划接受执行期 `workspace_gen` 补贴、禁止覆盖已绑定代际、拒绝未显式声明 `workspace_gen` 的控制器接口（含仅 `**kwargs`/裸 Mock），并在 `stream_joint_path` 返回 `False` 时立即返回 `False` |
| `projects/auto_real2sim/02_safe_auto_capture/tests/test_m2_motion_bridge_guard.py` | 新增 | `msdk` 隔离进程专项测试（硬锁与严格布尔、未绑定旧计划拒发与执行期传当前代际禁止补贴零调用回归、过期代际拒发不补贴、TOCTOU 并发切换即时失败、入队 `False` 即时失败且不触发 `cancel_motion`、已绑定同代际透传、更正后的冻结规划 SHA-256 与旧 3 参/`**kwargs`/裸 Mock 拒发校验） |
| `workspaces/launchers/run_task.ps1` | 修改（仅 04 / `grasp-dry`） | 仅修改菜单项 `[5]` 文案与 `"grasp-dry"` 分支：调用 Python 前显式拦截 `--execute` / `-e` / `--e*` / `/execute`（退出码 `4`）、`--port` / `--p*`（退出码 `2`）及非 `--dry-run` 的 `--d*` 缩写（退出码 `2`），并透传 `$LASTEXITCODE` |
| `projects/auto_real2sim/README.md` | 修改 | 同步记录 M2 `StudioRealRobotMotionAdapter` 硬锁、代际绑定、入队拒绝即时失败与新增测试入口 |
| `docs/reviews/R06_061_ENTRY.md` | 新增 | 本交付记录 |

未改动交接板（`docs/HANDOFF.md`）、路线图（`docs/ROBOTIC_ROADMAP.md`）、旧证据、现役配置/标定/动力学文件、`packages/robot_core/`、`apps/studio/` 或 V6 脚本。

---

## 2. 对应 060 审查问题修复摘要

### 2.1 G1：Stage 5 (`run_grasp_pipeline.py`) 与启动器 `04` (`run_task.ps1` `grasp-dry`)
- **禁止直发与隐式连接设备**：删除 `alicia_m_sdk` 与 `pyrealsense2` 导入及 `create_robot` / `initialize_mit_gains` / `set_robot_state` / `set_pose` / `set_gripper_target` / `go_home` / `rs.pipeline().start()` 调用。
- **执行入口前置硬拒绝**：`validate_stage5_args()` 在加载任何数据、模型或硬件前执行；`--execute` 固定返回 `EXIT_EXECUTE_BLOCKED = 4` 并明确说明原因。
- **参数互斥与反缩写**：`build_argparser()` 启用 `allow_abbrev=False` 并使用 `add_mutually_exclusive_group()` 互斥 `--dry-run` 与 `--execute`；`run_pipeline()` 亦二次拦截编程构造的冲突 `Namespace`；拒绝在离线模式传入 `--port`、`--onnx`（避免虚报实时 ONNX 推理预览）或同时传入 `--replay-trial` 与 `--synthetic-case`。
- **启动器 04 纵深防护**：`run_task.ps1` 的 `"grasp-dry"` 分支在启动 Python 前阻断 `--e*`/`-e`/`/execute`（`exit 4`）、`--p*`（`exit 2`）和模糊 `--d*` 缩写（`exit 2`），不修改其他任务分支。
- **禁止中断张爪回零**：移除 `finally` 中的 `set_gripper_target("open", ...)` 与 `go_home(...)`；信号处理器仅置中止标志并在主线程退出时恢复原处理器，中断路径零硬件调用、零自动运动。
- **诚实可用的离线预览**：默认 `--dry-run` 复用既有 P1 只读回放链（`ReplayBackend` + `FrozenDetection` + `offline_location.locate` + `estimate_grasp_from_mask`），支持内置 6 类合成样本（`--synthetic-case`）和已提交的 P1 试验目录（`--replay-trial`，强制核验 `COMMITTED` 与 SHA-256），可选 `--save-vis` / `--json` / `--show`，显式标明 `hardware_touched: false`、`real_execution_allowed: false`。

### 2.2 M2：`capture_core/motion_backend.py`（含 061-M2 退修闭环）
- **保留默认硬锁**：`StudioRealRobotMotionAdapter` 保持 `allow_real_robot: bool = False` 默认锁定，并增加严格布尔类型检查（禁止字符串/整数真值误解锁）；锁定检查位于最前，零控制器调用。
- **禁止把旧计划贴新代际与执行期补贴**：
  - `SegmentMotionPlan` 与 `plan_segment` 支持可选非负整数 `workspace_gen`（规划时刻显式绑定；未传时为 `None`，`to_spec_dict()` 输出与历史冻结 SHA-256 完全一致）；
  - 未绑定计划（`plan.workspace_gen is None`）**严禁接受执行期 `workspace_gen` 参数补贴**：调用 `execute_segment(plan, workspace_gen=...)`（即使传入控制器当前代际）直接抛出 `ValueError`（`last_reject_reason="workspace_gen_stamp_forbidden"`），零下发调用、零入队；
  - 当接入工作区代际感知控制器（提供整数 `workspace_gen` 或 `stream_joint_path` 显式声明 `workspace_gen` 参数）时，若计划未绑定 `workspace_gen`，直接抛出 `ValueError`（`last_reject_reason="missing_workspace_gen"`），绝不读取控制器当前 `workspace_gen` 补贴；
  - 禁止通过 `execute_segment(plan, workspace_gen=...)` 用不同代际覆盖计划已有 `workspace_gen`（`last_reject_reason="workspace_gen_override_forbidden"`）；已绑定计划传入相同代际仍予保留；
  - 执行已绑定 `workspace_gen` 的计划时，要求底层 `stream_joint_path` **显式声明可按关键字传入的 `workspace_gen` 参数**；仅接收 `**kwargs`、旧 3 参函数或裸 `Mock` 等未显式支持代际校验的接口一律抛出 `RuntimeError`（`last_reject_reason="controller_workspace_gen_unsupported"`），零下发调用；
  - 若计划绑定代际与控制器当前代际不符，立即返回 `False`（`last_reject_reason="workspace_gen_mismatch"`），不入队、不等待超时；
  - 代际相符时把计划原绑定 `workspace_gen` 透传给 `stream_joint_path(..., workspace_gen=bound_gen)`，由控制器队列原子锁防范并发 TOCTOU 切换。
- **入队拒绝立即失败**：检查 `stream_joint_path(...)` 返回值，当 `accepted is False` 时立即记录 `last_reject_reason` 并返回 `False`，不再空等 `timeout_s`（>= 10s）或误触发 `cancel_motion()`。
- **既有兼容与冻结摘要校验**：Codex 已核实派工前原 `motion_backend.py` 文件 SHA-256 为 `243D038DEBEE7A5567722E29715DE0CE19287612ACF957FBB361D4FC5310CCDC`，独立重算派工前后 12 组 `serialized` 字节完全一致，正确 SHA-256 摘要为 `a178f4c9d3417d959ff75f9fb61ebcd733044f0e10a1858955f98c2249873d89`。新测试 `FROZEN_M2_PLANS_SHA256` 与本报告已同步更正；静态零 `studio`/`apps` 导入约束与旧 3 参 Mock 对未绑定计划的兼容语义均完整保留，未弱化任何既有断言。

---

## 3. 建议由 Codex 执行的独立隔离复测命令

```powershell
Set-Location C:/Robotic/runtime_logs
$py = 'C:/AGY/Miniconda3/envs/msdk/python.exe'
$out = (New-Item -ItemType Directory -Force ("r06_061/entry/codex_verify_" + [guid]::NewGuid().ToString('N'))).FullName

# 1. 新增 G1 / M2 专项隔离测试（均应退出 0 且 BLOCKED []）
foreach ($t in @(
    'projects/grasp/03_inference_deploy/scripts/test_stage5_grasp_entry.py',
    'projects/auto_real2sim/02_safe_auto_capture/tests/test_m2_motion_bridge_guard.py'
)) {
    $env:TMP = $env:TEMP = (New-Item -ItemType Directory -Force (Join-Path $out ([IO.Path]::GetFileNameWithoutExtension($t)))).FullName
    & $py -I -S -B -X utf8 p202_045/matrix.py $t
    if ($LASTEXITCODE -ne 0) { throw "FAILED: $t" }
}

# 2. M2 既有边界与冻结 SHA-256 回归（不弱化原断言）
Set-Location C:/Robotic/projects/auto_real2sim/02_safe_auto_capture
& $py -B -X utf8 tests/test_m2_motion_boundary.py -v
& $py -B -X utf8 tests/test_m2_motion_boundary.py --isolated

# 3. 启动器 04 (run_task.ps1 grasp-dry) 参数拦截与默认离线预览验证
Set-Location C:/Robotic/runtime_logs
powershell -NoProfile -ExecutionPolicy Bypass -File C:/Robotic/workspaces/launchers/run_task.ps1 grasp-dry --execute    # 预期退出码 4
powershell -NoProfile -ExecutionPolicy Bypass -File C:/Robotic/workspaces/launchers/run_task.ps1 grasp-dry --ex         # 预期退出码 4
powershell -NoProfile -ExecutionPolicy Bypass -File C:/Robotic/workspaces/launchers/run_task.ps1 grasp-dry --dry        # 预期退出码 2
powershell -NoProfile -ExecutionPolicy Bypass -File C:/Robotic/workspaces/launchers/run_task.ps1 grasp-dry --port COM9  # 预期退出码 2
powershell -NoProfile -ExecutionPolicy Bypass -File C:/Robotic/workspaces/launchers/run_task.ps1 grasp-dry --json       # 预期退出码 0，hardware_touched=false
```

---

## 4. 局限与未覆盖范围

1. **本次未执行任何命令/测试**：受本次 headless 无命令策略限制，上述代码与测试尚未实跑，需由 Codex 独立运行全量复测验证。
2. **无真机授权与实测**：Stage 5 `--execute` 保持硬阻断（退出码 4），M2 `StudioRealRobotMotionAdapter` 保持 `allow_real_robot=False` 硬锁；本交付不证明真机通信、D405 实采、手眼实测精度、物理急停或真机夹持安全性。
3. **Stage 5 离线预览边界**：当前仅接入既有 P1 冻结掩码/合成回放，未启用实时 ONNX 推理预览（传入 `--onnx` 会明确拒绝，不虚报功能）；未来若需重新开放 Stage 5 真机抓取，须在统一控制器（`RobotPlatform` / `RealRobotController`）基础上另行设计、评审并单独验收。
4. **04 批处理外壳未修改**：按派工范围仅修改 `workspaces/launchers/run_task.ps1` 的 `04`（`grasp-dry`）逻辑，未改动 `workspaces/launchers/04_真机目标抓取预览_msdk.bat`（其本身仅转发调用 `run_task.ps1 grasp-dry`）。
