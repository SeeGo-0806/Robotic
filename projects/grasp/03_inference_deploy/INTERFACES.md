# 视觉识别 & 6-DoF 抓取姿态预测 可插拔接口规范

## Stage 5 离线入口（061）

04 启动器沿用旧文件名。当前 run_grasp_pipeline.py 默认使用 P1 合成样本，--replay-trial 可读取已提交的 P1 记录，--save-vis 可选保存预览图。预览使用冻结掩码，未连接相机、机械臂或在线模型。--execute 在设备初始化前返回 4，冲突参数、缩写、端口或指定 ONNX 返回 2，预览失败或中断返回 3。旧版实时预览和 SDK 直控不再由此入口提供。V6、独立相机采集和其他脚本不继承本入口的隔离保证。详见 [061 独立复核](../../../docs/reviews/R06_061_CODEX.md)。

## P2-02 · 控制器装配

V6 与旧悬停脚本使用 `robot_core.alicia_workspace.load_safety()` 和 `build_workbench_model()`。旧悬停、S 曲线和辨识入口由 `create_controller(safety)` 构造控制器。评分来自 `robot_core.sweep_metrics`。辨识任务和增益写回仍依赖 Studio。旧脚本的 dry-run 可能访问设备，离线验证请用[隔离测试命令](../../../docs/reviews/P2_02_04_CONTROLLER_INTEGRATION.md)。

## P1-03 · 只读回放

[快照转换](scripts/replay_snapshot.py) 提供 ReplayBackend 和 readonly，原 replay_backend 导入路径保持兼容。实验模板复用同一套快照、P1 记录读取及几何计算，独立安装不需要视觉预测器。完整算法复算仍使用 location_replay.py。详见 [049](../../../docs/reviews/P2_03_STUDIO_REPLAY.md)。

`scripts/replay_backend.py` 提供只读 `get_snapshot()`、冻结分割结果和仅替换 XY 的对照预测器。`scripts/location_replay.py` 在独立进程中执行，输出到 `runtime_logs/replay/`，见[复算与独立参考误差](../../../docs/reviews/P1_03_REPLAY_BASELINE.md)。

## P1 · 离线定位和单次记录

`scripts/offline_location.py` 的 `locate(snapshot, binding, frame, policy, now_s, pixel)` 返回基座系表面点（米）。输入须满足相机身份与安装版本一致、已校正且对齐彩色的米制深度、明确的 `T_base_link6` 与 `T_link6_cam_cv`、同域且新鲜的采样。失败抛出带原因的 `ValueError`。该检查仅供离线复算，未接入运动入口。

`scripts/verify_location_records.py` 使用合成掩码和现有 `MaskDepthTopDownPredictor`，分别保存表面点和下探后的抓取中心。`location_record.RunWriter.submit` 接收已分离且交出所有权的输入，返回 False 表示队列满。仅在离线编排结束时调用一次 `finish()` 等待落盘并检查错误。`--read` 只读 `runtime_logs/runs` 内的合成记录，不读取当前默认标定。`COMMITTED` 仅标记文件写完，成功与否另看事件与指标。见[坐标表、样例与复查命令](../../../docs/reviews/P1_OFFLINE_034.md)。

## P0-02 任务设备判定

V6 明确读取 `camera.name`（现有默认 `wrist_d405`，Mock 用 `wrist`），不再取字典第一路。工作台 `wrist_camera` 需标记为已标定、挂在 link6 且具备有效刚体变换。新档案用 `camera_name` 对应逻辑名。历史无名称档案仅接受原 D405 型号、适配器和逻辑名组合。此判定未证明相机序列号或换装状态，P1 继续核验。

V6 只读预演不要求臂和夹爪，正常运行需两者。腕部 RGB-D 必需，触觉降级不妨碍预览；真机或 Mock 执行 pick 和 auto_close 需双指。项目暂取 0.5 秒最大帧龄，按主机单调时钟计算，实机需重新测量。等待推理超时不回退到上一目标。复检失败阻止下一条动作，不能撤销已开始的指令。触觉采集使用独立需求，不依赖相机。

见 [项目级 Mock 验收](scripts/test_task_admission.py) 和 [核心接口示例](../../../packages/robot_core/README.md)。

本目录 (`C:\Robotic\projects\grasp\03_inference_deploy\`) 已完成三层完全解耦：

```text
[视觉识别 BasePerceptionModel] ──(DetectionResult)──▶ [抓取姿态预测 BaseGraspPredictor] ──(GraspPose6D)──▶ [控制台 & 6-DoF IK] ──▶ [底层 Layer-1 robot_core.RobotPlatform]
```

- **换识别对象 / 换视觉模型**：改 `models/` 或 `configs/perception_profiles.yaml`，上层控制台与抓取逻辑**零改动**；
- **换抓取姿态预测算法（如 6-DoF 点云 / 倾斜抓取 / GraspNet）**：继承 `BaseGraspPredictor`，输出标准 `GraspPose6D`，控制台与运动执行**零改动**；
- **调压触力控策略 / 换机械臂硬件**：全部收口在底层 `C:\Robotic\packages\robot_core\` 与 `apps/studio/`，本层直接调用 `bot.adaptive_grasp()` 与 `bot.release()`。

---

## 一、如何接入新训练的视觉识别模型 (`BasePerceptionModel`)

### 方式 1：新训练的 YOLO-Seg ONNX 模型（零代码，推荐）

1. 将导出的 `<name>.onnx` 与 `<name>_meta.json` 放入：
   `C:\Robotic\projects\grasp\03_inference_deploy\models\`
2. `<name>_meta.json` 推荐格式：
   ```json
   {
     "names": { "0": "cup", "1": "bottle", "2": "apple" },
     "class_aliases": { "杯子": "cup", "水瓶": "bottle", "苹果": "apple" }
   }
   ```
3. 启动控制台时带 `--select` 在交互菜单中手动选择，或直接 `--model <name>`，或在运行中输入：
   ```text
   model list
   model use <name>
   model conf 0.35
   ```
   控制台会自动刷新识别词表与中英文别名，立刻支持输入 `cup 1`、`pick bottle 1`！

### 方式 2：自定义 Python 检测/分割/开放词汇模型

1. 复制模板 `perception/template_perception.py`，继承 `perception.base.BasePerceptionModel` 并实现：
   ```python
   def predict(
       self,
       rgb: np.ndarray,
       depth_m: Optional[np.ndarray] = None,
       intrinsics: Optional[Dict[str, Any]] = None,
   ) -> List[DetectionResult]:
       ...
   ```
   - `DetectionResult(class_id, class_name, confidence, bbox_xyxy, mask=None, extras={})`
   - 若模型只输出检测框（`mask=None`），默认俯抓预测器 `mask_depth_topdown` 会自动采用内缩椭圆回退掩码，同样可用！
2. 在 `configs/perception_profiles.yaml` 中注册：
   ```yaml
   models:
     my_vlm_v1:
       adapter: "perception.my_detector:MyDetector"   # 也支持绝对路径 "C:/.../my_det.py:MyDetector"
       description: "我的自定义识别模型"
       params:
         conf_threshold: 0.40
   ```

---

## 二、如何接入独立的 6-DoF 抓取姿态预测器 (`BaseGraspPredictor`)

### 核心输入输出契约

- **输入 (`GraspObservation`)**：
  - `rgb`: `(H, W, 3)` uint8 彩色图
  - `depth_m`: `(H, W)` float32 对齐深度图（米）
  - `intrinsics`: `{"width", "height", "fx", "fy", "cx", "cy"}`
  - `T_base_link6`: `(4, 4)` 当前机械臂 `link6` 位姿
  - `calib_ctx`: 手眼外参 `T_link6_cam_cv`、桌面高度 `z_table_m`、固定工作区 `work_bounds`
  - `detections`: 上游 `BasePerceptionModel` 输出的 `List[DetectionResult]`（若做端到端 RGB-D/点云抓取，将类属性 `requires_detections = False` 即可跳过上游识别）
- **输出 (`List[GraspPose6D]`)**：
  - `T_base_grasp`: `4×4` 齐次矩阵（`grasp_center` 在 `base_link` 下的位姿）：
    - 列 0 (`+X`)：两指开合/闭合方向（Closing Axis）
    - 列 1 (`+Y`)：`+Z × +X`
    - 列 2 (`+Z`)：夹爪接近方向（Approach Axis；俯抓为 `[0, 0, -1]`；斜抓/侧抓可对齐表面法向反方向）
    - 列 3 (`p`)：夹持中心位置 `(x, y, z)` (m)
  - 强烈推荐使用工具函数 `predictors.base.make_grasp_pose_from_axes(pos_m, approach_axis, closing_axis)` 自动正交化，保证 `det(R) = +1`。
  - `width_mm`、`score`、`pre_grasp_dist_m`、`z_top_m`、`is_feasible`、`detection_index`、`extras`。
  - 支持对同一物体返回多个按 `score` 排序的候选姿态（Top-K），上层 IK + `SafetyGuard` 会自动选出第一个无碰撞、不撞限位的可行解！

### 接入步骤

1. 复制 `predictors/template_predictor.py` 实现 `BaseGraspPredictor` 子类；
2. 任选一种方式启用：
   - 修改 `configs/grasp_deploy_config.yaml` 中的 `plugins.default_predictor`（或加入 `extra_predictors`）；
   - 启动命令行传 `--predictor path/to/my_pred.py:My6DofPredictor` 或 `--select`；
   - 控制台运行中实时热切换：`predictor use path/to/my_pred.py:My6DofPredictor`。

---

## 三、控制台常用指令速查 (V6)

| 分类 | 指令 | 说明 |
| --- | --- | --- |
| **插件切换** | `model list` / `model use <名\|路径>` / `model conf 0.35` | 查看或热切换视觉识别模型、调置信度 |
| **预测器切换** | `predictor list` / `predictor use <名\|module:Class>` | 查看或热切换 6-DoF 抓取姿态预测器 |
| **快捷安全位** | `move space` / `move park` / `scan` | 回固定安全区正中心(12cm) / 停泊不退出 / 高空观察位 |
| **自由移动** | `move o - - -2` / `move a 25 -5 [12]` | 相对偏移(cm) / 绝对坐标(cm，缺 z 走安全高) |
| **速度调节** | `sa <5~50>` / `sg <5~300>` | 机械臂速度 / 手动夹爪慢速（默认 40，可低至 5） |
| **视觉抓放** | `<类名> 1` / `pick <类名> 1` | 悬停目标上方 / 6-DoF 规划 + 底层 `robot_core.adaptive_grasp()` + 独立压触 V3 夹稳实证 & 抬升留存复核 |
| **单步调试** | `touch` / `close [val]` / `auto_close` / `open` / `lift` / `tare` | 慢速手动合爪 vs 底层 L1 压触抓（带独立压触夹稳校验，超时 15s） / 压触归零 |
| **安全恢复** | `back` / `back park` | 触发运动锁止后，人工核查现场安全即可一键停止力控、张爪并平滑退回高空观察位（或停泊位）解除锁止，无需重启 |
| **安全区域** | `zone scan` / `zone x1 x2 y1 y2` / `zone reset` | 在 `scan` 视角下锚定固定物理安全区 |

> **运行特性说明（2026-12-23）**：
> - **GPU 运动期实时识别**：当 `onnxruntime-directml` / CUDA 生效时，机械臂运动期间保持后台实时识别不暂停（仅在纯 CPU 回退模式时暂停以防抢占 MIT 控制线程）。
> - **独立压触夹稳门禁 (`TactileHoldProof`)**：`auto_close`、`pick` 准入与抬升留存复核统一采用**多帧中值防抖**（5 帧 ~100 ms 中值 / 准入 3 帧重试），免疫单帧惯性或通信跳变；兼容软物 `~140 mN` 稳抓，同时可靠拦截空抓 `0 mN` 或起吊真滑脱；只读查询 `help` / `list` 任何时候不受运动锁止影响。

---

## 五、V6 应用层失败传播与任务记录契约（P0-03D：`scripts/v6_task_runner.py`）

- **结构化动作证据消费**：V6 控制台所有运动（`move` / `scan` / `zone scan` / `touch` / `lift` / `hover` / `pick`）与手动夹爪（`close`）均优先调用 `RobotPlatform` 结构化 `*_result` 单次执行路径，仅 `ActionStatus.SUCCEEDED` 判为步骤成功；`FAILED`、`REJECTED`、`TIMED_OUT`、`CANCELLED`、`SUBMITTED`、`ACCEPTED`、`RUNNING`、`UNKNOWN` 一律阻断后继依赖步骤且不打印成功提示。
- **抓放严格判据**：
  - `auto_close` 与 `pick` 抓取步骤仅当 `GripperState.connected == True` 且 `force_ctrl_state == "HOLDING"` 时允许进入搬运，`EMPTY` / `SAFETY_STOP` / 断联立即中止；
  - `open` 与 `pick` 释放步骤仅当 `GripperState.connected == True` 且 `force_ctrl_state == "IDLE"` 时确认释放完成，失败时不覆写 `state["gripper"]`。

### 后续开发接口（交接 032，供 Antigravity 和 Codex 共用）

入口为 [interactive_hover_console.py](scripts/interactive_hover_console.py)，判据与记录见 [v6_task_runner.py](scripts/v6_task_runner.py)。本次保留 RobotPlatform API 和 TaskExecutionRecord 现有字段。以下为 V6 内部约定。

| 扩展点 | 接入要求 |
|---|---|
| 新业务命令 | 命令线程为每条业务创建 `CommandProgress`。确定目标后写入 `name`，调用可能失败的操作前更新 `step`。用 `require_ready(step)` 检查准入，阻塞调用返回后再检查中断。仅成功后追加 `completed`。 |
| 动作失败 | 交给 `_fail_task` 并结束本次命令，禁止执行依赖步骤。它会禁止本会话退出时自动停泊。`StepOutcome.blocks_motion` 再判断是否锁住后续业务。普通零下发拒绝、在线空抓不单独锁住后续独立命令。超时、未知、未确认停止、急停或未决异常会锁住，不能靠下一条运动消除。 |
| 软件急停 | 文本 `stop`、`estop`、`急停` 在输入端直达 `_request_estop`。Esc、信号和队列兼容入口复用同一路径。先锁存再通知驱动，重复请求不重复下发。业务线程逐条拒绝残留命令，保留退出入口。禁行后需人工核查，重启前不自动恢复。软件请求不能证明物理停止。 |
| 任务证据 | `state["last_task_record"]` 与 `state["task_history"]` 为会话内记录。读取 `to_dict()` 或 `to_json()`。失败时保留任务名、原单调时钟起点、已完成步骤、失败步骤、原因、可用动作 ID 和反馈。被锁拦截的后续命令只提示拒绝，不覆盖原失败。持久化实验档案留给 P1。 |

继续开发前复跑[离线验收命令](../../../docs/reviews/P0_03D_ACCEPTANCE.md)。保持 `--mock`、假视觉源与假控制器，单独使用 `--dry-run` 仍可能访问串口。
