# `robot_core` — 跨机器 / 跨接口 / 跨系统机器人底层控制底座（Layer 1）

## 061–063 工作树控制器

[独立复核](../../docs/reviews/R06_061_CODEX.md)覆盖工作区切换、跨代规划、单点围栏和 MIT 逐帧姿态。流式路径禁止非 MIT 自动降级到末点，入场及每 5 帧检查设备反馈，失读后终止当前流。动作回调只表示对应软件结果，不保证设备物理停止。旧安装包不含本次修改。仅限离线复核，未放行真机。

## Windows 离线安装 · 1.0.2

[051 wheel 与复现](../../docs/reviews/R06_WHEEL_WINDOWS.md) 包含 050 的配置防护，仍可复现 CR-01，仅用于离线对照。直接构造 SafetyGuard 须显式传入校验后的桌高。默认完整运行 `tests/verify_wheel.py` 时，同一份安装还会执行 D405、Synria 假采集及 `tests/wheel_table_guard.py`，结果在 evidence.json 的 `extra_checks`。1.0.1 不含该修复。

## R06-B2 工作树 · 待 Codex 复核

[R06-B2 开发报告](../../docs/reviews/R06_B2_DEVELOPMENT_REPORT.md)。新增无 UI/无 SDK 模块 `robot_core.workspace_transition`（`WorkspaceBounds`、`FeedbackSample`、`WorkspaceSwitchResult`、`validate_post_switch_feedback`）。`SafetyGuard.resolve_workspace_bounds()` 拒绝不相交交集；`evaluate_pose_under_workspace()` 在不改变现役围栏的前提下核验原始实测姿态。`DriverCommandQueue` 引入 `workspace_gen` 代际与 `begin_workspace_switch()` 阻断门禁；`RealRobotController.switch_workspace()` 实现 7 阶段禁入、软件取消确认、新鲜设备反馈校验（`physical_stop_confirmed` 恒为 `False`，不代表物理停稳）、姿态重验与显式恢复，并支持可选 `wall_clock`/`mono_clock` 注入（等待同时受真实 `time.monotonic()` 约束）。

## R06-A 工作树 · 待交叉复核

[054 补修与复测](../../docs/reviews/R06_A_SUPPLEMENT_054.md)。Alicia-M 的 FK 和规划入口要求一维六轴有限数值，越软限的规划起点在序号 0 拒绝。仅支持 MoveJ、MoveL、Arch。步长、跳变阈值和拱高必须为正有限数。

[056 最终补修与复现](../../docs/reviews/R06_A_FINAL_056.md)。`SafetyGuard.start_error` 接收六轴弧度。原始反馈超硬限时拒绝本次规划，重新获得合法反馈后需发起新请求。硬限内目标沿用软限裁剪，超硬限目标返回 `blocked=True`，不得下发裁剪值。笛卡尔目标只接受三个有限数，桌面下限强制拦截。当前临时复核包为 1.0.2+review.56。

[052 复现与限制](../../docs/reviews/R06_A_TABLE_RECOVERY.md)。有效的桌面检查返回 `TableSafetyReport`。`clearance_mm` 为各点相对桌面的有符号高度，`margin_mm` 为各自扣除下限后的余量。`min_clearance_mm` 仅表示双指最低值。非法输入可能只返回带 `invalid_input` 的 `SafetyReport`，必须拒绝。

`plan_joint_sync` 和 `plan_cartesian` 默认要求起点与采样点均合规。`safety_block_enabled=False` 不能绕过桌面检查。仅离线仿真测试在已越界时显式传 `table_recovery=True`，要求检查开启、每个仍违规点每步改善超过 0.3 mm、脱离期间其余点不退化、终点合规。生产入口未启用此选项。规划预检不覆盖直接送入控制器的流式路径。

## P2-01 · Ubuntu 24.04 离线验收准备

[固定 046 wheel 的打包、预检与复现](../../docs/reviews/P2_01_UBUNTU_PREFLIGHT.md)。`tests/verify_ubuntu_wheel.py` 复用 046 原件与 Mock 契约，依赖另备目标 Linux 缓存。未签收 Ubuntu。

## P1-01 · 快照时间与设备身份

`ArmState`、`GripperState`、`CameraFrame`、`TactileFrame` 保留原位置参数与旧 `timestamp`。新增仅限关键字的 `sample_time_s` / `clock_domain`（采样秒数与时钟域）、`received_at_s` / `received_clock_domain`（接收秒数与时钟域），缺证据用 `None` / `unknown`。`CameraFrame.serial_number` 缺省为空，D405 仅转发上游提供的值。

`get_snapshot()` 依次读取，保留已有接收时间，缺失时以主机 `host.perf_counter` 补记本次读到状态的时间，不改原缓存。`RobotSnapshot.timestamp` 是汇总时间，不能当作曝光或关节采样时间。`to_state_dict()` 同步导出这些字段。Mock 用主机单调秒数模拟采样。跨主机、重启后和未知时钟均不可直接相减。

见[离线校验与复测](../../docs/reviews/P1_OFFLINE_034.md)。P2-02 第 2 项已另建 Windows 测试 wheel，使用摘要区分同版本产物。

## P2-02 · Alicia-M 安全判定与轨迹规划

`robot_core.safety_guard.SafetyGuard(cfg, table_z_m=...)` 接受完整配置字典和桌面高度（米）。核心判定不负责文件读写。旧 `studio.core.safety_guard.SafetyGuard.load()` 严格校验工作区文件，仍可使用原有保存方法。`robot_core.trajectory_planner.TrajectoryPlanner(model, safety)` 需要 MuJoCo，保留 MoveL、Arch、MoveJ 和旧 Studio 导入。见[离线签收与复现](../../docs/reviews/P2_02_02_PLANNING_ACCEPTANCE.md)。

[R06 桌高防护](../../docs/reviews/R06_TABLE_GUARD.md) 要求直接构造时显式传入有限的 `table_z_m`，允许合法负偏移。模拟零点须显式选择。文件装配要求 `workbench.table_z_offset_m`、安全必需字段和启用的 `collision_monitor.block_unsafe_commands`。错误返回来源与字段，禁止以零补缺。局部工作区不能降低全局桌高与净空。遇 `INVALID_SAFETY_INPUT` 必须停止规划。

## P2-02 · D405 采集与帧语义

`robot_core.realsense_d405` 提供独立的采集线程、内参和反投影。`realsense_d405` 适配器保留 `CameraFrame`，可在档案参数指定 `serial_number`。使用真实相机需 pyrealsense2，基础导入无需该依赖、Studio 或 OpenCV。Studio 原模块保留深度伪彩预览。

`received_at_s` 为主机收到帧集的单调秒数，`timestamp` 为处理后主机时间。低层包中 `color_stamp`、`depth_stamp` 各自保留原始 SDK 读数与时钟域，缺失时为 None。标准帧未建立同域采样时刻，保持 `sample_time_s=None`。断流退出或停止后清空上一帧。重复启动、首帧超时与缺依赖行为见 [D405 离线签收](../../docs/reviews/P2_02_03_D405_ACCEPTANCE.md)。

## P2-02 · Synria 60 点触觉

`robot_core.synria_tactile.TactileDriverWorker` 按指采集，`robot_core.synria_mapping.taxel_coordinates(side)` 返回左右指各自的 60×2 名义坐标（mm）。基础导入和坐标转换只需基础包依赖。Studio 原驱动路径继续转发，热图和网格渲染留在界面。新项目用 `synria_60pt` 适配器和显式端口档案。

读取 `TactileFrame` 时先看 `connected_left/right`。成功读取 60 个有限数值才有该侧的 float32 mN 数据，全零也有效。失读侧以零占位，不能当作无接触。任一侧有效时 `connected` 为真，需要双指时声明 `TactileRequirement(require_both_fingers=True)`。两侧均无效时 `source="disconnected"` 且力特征 `valid=False`。连续 25 次失读后停止轮询该指，恢复需先停再启。

`timestamp` 取本轮有效侧中较早的主机接收时间（`perf_counter` 秒），无有效侧时为 0 且 `received_at_s=None`。设备采样时刻未知。见[测试命令与离线验收边界](../../docs/reviews/P2_02_03_SYNRIA_ACCEPTANCE.md)。

## P2-02 · 控制器离线检查

[控制器装配与 Windows 安装复测](../../docs/reviews/P2_02_04_CONTROLLER_INTEGRATION.md)。源码工作区使用 `robot_core.alicia_workspace.create_controller(safety)`。Studio 的 `RealRobotController(safety)` 和 `from_workspace()` 仍可用。安装版由调用者显式提供依赖，示例仅构造对象。

```python
from robot_core.adapters.alicia_m import AliciaMArmAdapter
from robot_core.alicia_scene import build_workbench_model

def make_arm(port, safety, xml_path, scene_config):
    return AliciaMArmAdapter(
        port=port, safety=safety,
        scene_factory=lambda: build_workbench_model(xml_path, scene_config),
    )
```

`safety` 必须是核心 SafetyGuard 或其子类。场景工厂返回匹配的 MuJoCo 模型和独占数据，包含 joint1 至 joint6、grasp_center 和 link6。模型与数据首次使用时创建，初始化失败可以重试。可选 `dynamics_manager` 由调用者提供。不要在设备 YAML 内序列化 Python 对象。上层通过同一平台共享机械臂和夹爪控制器。

[动力学档案和 FK 的对照与命令](../../docs/reviews/P2_02_04_DYNAMICS_FK.md)。`robot_core.alicia_dynamics.DynamicsProfileManager(yaml_path)` 需要显式路径，Studio 的同名类保留原默认位置。`robot_core.alicia_fk.update_fk_fields(model, data, q_rad)` 在调用方提供的 MuJoCo 数据上写入六轴弧度，返回抓取点、link6 位置与旋转矩阵。

[指令队列与复现命令](../../docs/reviews/P2_02_04_QUEUE_SLICE.md)。`robot_core.command_queue` 提供 DriverCommandQueue、QueuedCommand 与 MOTION_COMMAND_TYPES，原 Studio 路径转发同一组对象。隔离入口 `--queue-only` 可屏蔽 Studio 和硬件依赖单独检查队列。

[原 14/18 基线](../../docs/reviews/P2_02_04_CONTROLLER_BASELINE.md) · [修复结果和完整复现](../../docs/reviews/P2_02_04_CANCEL_PARK_FIX.md)。在 `runtime_logs` 用 msdk 运行 `python -I -S -B -X utf8 ../packages/robot_core/tests/controller_baseline.py`。默认 18 项，`--group edges` 另测边界，`--group regression` 运行相关回归。

`RealRobotController.cancel_motion()` 现返回 bool。True 表示软件取消已确认，False 表示在途发送未确认，不可报告已停止。停泊成功要求发送后连续三条新鲜、有效、到位的关节反馈，清理完成不代表停泊已确认。

## 新项目如何声明设备需求（P0-02）

在已有实验入口中使用下例。`wrist` 是 Mock 档案的逻辑名，换设备时由实验配置传入相应名称。平台负责连接和状态检查，项目负责标定绑定、物理约束和每步执行前的判定。

~~~python
from robot_core import CameraRequirement, RobotPlatform, TaskDeviceRequirements, TactileRequirement

preview = TaskDeviceRequirements(
    cameras=(CameraRequirement("wrist", require_depth=True, max_frame_age_s=0.5),),
    tactile=TactileRequirement(required=False, max_frame_age_s=0.5),
)
with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
    result = bot.connect_with_requirements(preview)
    if not result.ok:
        raise RuntimeError((result.reasons, result.cleanup_errors))
    print("可选降级", result.degraded_optional)
    current = bot.check_readiness(preview)
    if not current.ok:
        raise RuntimeError(current.reasons)
    print("预览数据可用")
~~~

- `require_arm`、`require_gripper` 默认关闭。只请求任务用到的设备。若夹爪依赖机械臂，两个都声明。`connect(requirements=...)` 兼容二元解包，结构化证据见 `last_connect_result`。旧式 `connect(connect_cameras=True)` 仍把传感器当作可选项，不能单凭总布尔值启动依赖它们的动作。
- 按 `failed_required`、`degraded_optional` 和 `reasons` 判断。首帧超时可查 `details["last_reason"]`。传感器时间戳须与主机 `time.perf_counter()` 同域，阈值是实验参数。轮询时限不抢占阻塞的 SDK 调用。单次检查无法保证后续持续在线，长流程应在各步前复检。
- 默认只回收本次新开的资源，失败时不主动停泊。`released_devices` 表示断开调用正常返回，`cleanup_errors` 记录暴露出来的异常。设备驱动内部屏蔽的错误需另行验证。不要自动重试运动或把帧级检查当作目标点深度和物理安全证明。

**包边界**　静态 Studio 例外已归零。在主仓运行 `python -B packages/robot_core/tests/test_architecture_boundaries.py -v` 检查新增的跨层导入。动态加载、独立安装和设备可用性另测，见 [路线图 P2](../../docs/ROBOTIC_ROADMAP.md)。

> **核心理念：「写一次底层硬件适配器，所有上层业务（抓取采数、6D 位姿标定、视觉伺服、VLA 推理、上位机监控）零代码修改跨机/跨系统复用。」**

`robot_core` 是 `C:\Robotic` 仓库的 **Layer 1 纯无 UI 核心包**：
- **基础导入和 Mock** 仅需数值与 YAML 依赖，Windows 干净安装已测，Ubuntu Linux 及其他环境待验。
- **可选依赖**　模型计算需要 MuJoCo，设备 SDK 在对应驱动路径中按需加载。
- **统一实时状态字典**：向上层项目提供硬件无关的标准观测字典 `get_state_dict()`，自由对接任意数据格式（HDF5 / LeRobot / BOP-6D / COCO 等）。

---

## 一、独立安装与档案查找（P2-01）

使用 Python 3.10 以上的新虚拟环境。从主仓根目录执行普通安装，或在新机器上用 wheel 的完整路径替换最后一个参数。pip 会安装 NumPy、SciPy 和 PyYAML。已有开发环境继续使用原有 .pth 或可编辑安装，无需覆盖。

```bash
python -m pip install ./packages/robot_core
python -I -c "import robot_core; print(robot_core.__file__, robot_core.PROFILES_DIR)"
```

- 安装包只带 `mock_robot_dev.yaml`。构建时从 `configs/profiles` 精确选取这一份，安装后位于 `robot_core/profiles`。主仓源码和可编辑安装继续使用开发目录，真机档案留在本地。
- `RobotPlatform.from_profile` 接受字典、路径或名称。字典直接装配。绝对路径与带目录的相对路径直接读取。简写名称优先查 `PROFILES_DIR`，没有对应档案时查当前目录。内置 Mock 名称保留，禁止同名本地文件静默覆盖。显式选择同名外部档案请传绝对路径或字符串 `"./mock_robot_dev.yaml"`。`Path("./...")` 会折叠前缀。
- 独立安装的 `TactileGraspProfileManager()` 使用内存默认值。持久化时构造函数必须指定 `yaml_path`。主仓仍读取 `hardware/calibration/tactile_grasp_profile.yaml`，安全限制仍由主仓唯一安全配置提供。安装包不携带现场数据。
- 接入 Alicia-M 须显式提供 `port`。Synria 未指定左右端口且启用自动探测时，须显式提供 `exclude_ports`。主仓现役档案已有明确端口。独立安装不提供真实驱动栈，连接时缺少依赖会返回组件提示。

## 二、在任意工作目录验证 Mock

```python
from robot_core import RobotPlatform

with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
    ok, report = bot.connect(connect_cameras=True, connect_tactile=True)
    if not ok:
        raise RuntimeError(report)
    result = bot.move_joints_result([0] * 6)
    if not result.succeeded:
        raise RuntimeError(result.message)
    state = bot.get_state_dict(include_images=True)
    print(state["arm"]["dof"], state["cameras"]["wrist"]["depth_m"].shape)

seven = {"arm": {"adapter": "mock_arm", "params": {"dof": 7}}}
with RobotPlatform.from_profile(seven) as bot:
    ok, report = bot.connect()
    if not ok:
        raise RuntimeError(report)
    print(bot.move_joints_result([0] * 7).status)
```

在主仓用 msdk 运行 `python -B -m packages.robot_core.tests.verify_wheel`。该命令创建两套临时环境，构建并检查 wheel，普通安装后在独立解释器中运行消费端测试。可用 `--wheelhouse <目录>` 指定包含构建与运行依赖的本地二进制包目录。结果写入 `runtime_logs/p201_evidence_*/`，包含 wheel 和 `evidence.json`。源码回归 `test_robot_core.py` 会加入源码路径，不能代替这一检查。见[平台实测记录](../../docs/reviews/P2_01_ACCEPTANCE.md)。

**Alicia-M 手动夹爪**　`wait=True` 仅在 8 秒等待内收到首次成功回调时返回 True。未连接、明确拒绝、失败回调或超时返回 False。异常向上传播，超时不意味着动作已停止。当前驱动只在发送后固定等待，未核验物理到位。`wait=False` 的 True 仅表示提交调用没有显式拒绝，不能保证入队。详见[离线回归](tests/test_alicia_gripper_semantics.py)。

## 结构化动作结果契约（P0-03A）

保留原有 `set_gripper_position` / `move_joints` / `move_cartesian` 兼容接口，同时提供结构化 `*_result` 入口（`set_gripper_position_result`、`move_joints_result`、`move_cartesian_result`），返回不可变 `ActionResult`（见 [action_result.py](robot_core/action_result.py)）：

~~~python
from robot_core import ActionErrorCode, ActionStatus, CompletionLevel, ExecutionStopped, RobotPlatform

with RobotPlatform.from_profile("mock_robot_dev.yaml") as bot:
    bot.connect()
    res = bot.set_gripper_position_result(320.0, wait=True)
    # 禁止写 `if res:`（会触发 TypeError），必须显式判断语义属性：
    if res.succeeded:
        print(res.action_id, res.completion_level, res.duration_s)
    elif res.status == ActionStatus.TIMED_OUT:
        print("等待超时，物理是否停止:", res.execution_stopped)  # ExecutionStopped.UNKNOWN
    else:
        print("未成功:", res.status, res.error_code, res.message)
~~~

- **防布尔陷阱**：`ActionResult.__bool__` 显式抛出 `TypeError`，强制调用方使用 `res.succeeded`、`res.submitted`、`res.accepted`、`res.is_call_terminal`、`res.is_execution_terminal` 或 `res.status`。
- **单一执行路径与兼容回退**：已接入适配器在 `*_result` 中执行唯一路径并由旧接口委托调用，同一动作只发送一次；未覆写 `*_result` 的第三方适配器自动走 `interfaces.py` 默认回退，失败时如实标注 `ActionErrorCode.UNKNOWN`（不臆测具体硬件故障）。
- **序列化与回放**：内置 `schema_version="1.0"` 与单调时钟 `clock_domain="monotonic"`，支持 `to_dict()` / `from_dict()` / `to_json()` / `from_json()`，拒绝 `NaN`/`Infinity` 及原始图像/数组写入。详见 [P0-03A 报告](../../docs/reviews/P0_03A_DEVELOPMENT_REPORT.md) 与 [动作结果测试](tests/test_action_result.py)。
- **驱动队列与生命周期（P0-03B）**：Alicia-M 驱动采用双通道优先级队列——普通队列满载显式拒绝并映射 `ActionErrorCode.QUEUE_FULL`，`estop` / `shutdown` / `stop_adaptive_grasp` 走无界控制通道优先消费，`cancel_motion` 直接清退普通队列中待执行运动并停止进行中的抓取/松爪运动（保留 `HOLDING` 持物态）；当底层控制器签名支持 `on_done` 时，`start_adaptive_grasp` 与 `release` 绑定本次请求回调并随必要帧发送结果落定，不支持回调的旧式控制器不以旧 `IDLE` 冒充释放完成。详见 [P0-03B 报告](../../docs/reviews/P0_03B_DEVELOPMENT_REPORT.md) 与 [桥接测试](tests/test_alicia_queue_bridge.py)。

---

## 三、模块结构与核心机制

```text
packages/robot_core/
├── pyproject.toml                       # 跨平台 pip 安装描述
├── configs/profiles/
│   ├── alicia_m_d405_synria.yaml        # 现役真机整机档案（Alicia-M + D405 + Synria 双指皮肤）
│   └── mock_robot_dev.yaml              # 零硬件依赖开发/CI 虚拟档案
├── robot_core/
│   ├── types.py                         # 标准数据契约：ArmState / GripperState / CameraFrame / TactileFrame / RobotSnapshot
│   ├── realsense_d405.py               # D405 线程、内参和反投影，UI 着色保留在 Studio
│   ├── action_result.py                 # P0-03A 统一动作执行结果与状态契约（ActionResult / ActionSettlement）
│   ├── requirements.py                  # P0-02 通用任务必需设备声明与帧有效性检查
│   ├── interfaces.py                    # 四大抽象协议：ArmAdapter / GripperAdapter / CameraAdapter / TactileAdapter + AdapterRegistry
│   ├── motion.py                        # 任意 N-DOF 7 段限加加速度 S 曲线柔顺缓启引擎（Biagiotti & Melchiorri 解析求解 + PCHIP）
│   ├── force_control.py                 # 50 Hz 最小充分力自适应压触力控状态机（真机 / 仿真 / 跨机 1:1 共用）
│   ├── platform.py                      # RobotPlatform 整机装配与生命周期总控
│   └── adapters/
│       ├── alicia_m.py                  # Alicia-M v1.2（SysID 前馈 + 8 档 MIT 调度 + FW108 M7 12u 迟滞门控 + 防下坠）
│       ├── realsense_d405.py            # Intel RealSense D405 RGB-D + 真实畸变内参适配器
│       ├── synria_tactile.py            # Synria 60 点双指电子皮肤（4 Mbps Modbus RTU + 自动探测 + 动态归零）
│       ├── mock_sim.py                  # 零硬件依赖 Mock 适配器（6/N-DOF 臂 + 夹爪 + RGB-D + 60点压触）
│       └── template_adapter.py          # 新机械臂 / 新传感器接入模板（< 60 行）
└── tests/
    ├── test_robot_core.py               # 主仓源码装配 / 7-DOF 换机测试
    ├── verify_wheel.py                  # 临时构建、清单检查和普通安装
    └── wheel_contract.py                # 独立环境测试，由 verify_wheel 传入
```

### 压触力控核心物理原则：**最小充分力（`minimum_sufficient_force_v2`）**

经真机多材质实测验证：**刚性强的轻物体所需总 `mN` 往往反而小于大面积包络的软物体**（决定夹持力的是重量/摩擦系数与局部压强，而非单纯刚度）。因此 `force_control.py` 采用：
1. **柔触按面积定初力**：初始恒力由 `有效接触点数 × 温和单点面压 × 应力集中保护 × 屈服保护` 连续决定——轻硬物自然给小 `mN`（不盲目硬挤），软海绵按大面积均匀低面压包络（不压瘪），易形变薄壁（空纸杯）检测到屈服比 $\rho_{\text{yield}} < 0.72$ 自动降力并锁紧形变底线 `g_min_guard`；
2. **刚度管稳定与防滑天花板**：在线辨识刚度 $K_{\text{eff}}$ 负责计算刚度归一化导纳增益 $K_{\text{adm}} = \alpha / (K_{\text{eff}} + K_0)$（跨 100× 刚度一致临界阻尼零振荡）与滑移补力天花板；
3. **滑移按需补力**：仅当抬升/搬运中出现压力中心 CoP 漂移（`≥ 2.5 mm`）或法向力骤降（`≥ 18%`）时才按需逐步加力，**不滑绝不多加力**；
4. **Alicia-M FW108 M7 实测适配**：针对固件 M7 约 `10 units` 帧间边沿触发死区，`alicia_m` 底层内置 `12 units` 迟滞事件门控 + 6 轴重力前馈锁存帧，确保每步 100% 触发且整臂零 `-Z` 下坠。

---

### 统一退出策略、急停与资源生命周期（P0-03C：`robot_core/shutdown_policy.py`）

- **与单次动作结果分离**：单次动作返回 `ActionResult`，平台/实验退出清理返回 `ShutdownReport`（`bot.shutdown(...)` / `bot.last_shutdown_result`），两者语义独立，均支持 `to_dict()` / `to_json()`。
- **零默认停泊与零退出自动松爪**：`RobotPlatform.__exit__` 默认 `park_on_exit=False`（需通过 `bot.request_park_on_exit(True)` 显式请求）；仅当正常退出、在线使能空闲、反馈新鲜且经 `assess_holding_status` 确认空手（绝不凭夹爪开度 `< 600` 或过期缓存推断）时，才允许一次既有停泊。
- **异常、Ctrl+C、急停、持物或阻塞隔离**：
  - 异常、`KeyboardInterrupt`、急停、持物（`HOLDING` / `SUSPECTED_HOLDING`）或反馈未知时一律禁止新增业务动作、自动松爪与停泊，保留原始异常；
  - `bot.estop()` 即使在 `gripper.stop_force_control()` 抛错时仍必调用 `arm.estop()`，并明确区分软件急停请求与物理停止确认（`physical_stop_confirmed=False`）；
  - 各设备断开彼此独立容错，支持借用设备标记（`mark_borrowed(...)`）与共享控制器识别（`shares_arm_controller=True`）；若底层工作线程超时仍存活，报告 `TeardownStatus.INCOMPLETE_BLOCKED` 并记录 `incomplete_resources`。

---

## 四、团队扩展指南：3 步接入一台全新机械臂或新传感器

假设团队要接入一台新机械臂（如 Franka / UR / SO-101 / YAM / ROS2 机械臂，或迁移至 Ubuntu `/dev/ttyACM0`）：

1. **复制模板写适配器**：复制 `robot_core/adapters/template_adapter.py` 为新文件（如 `so101_arm.py`），继承 `ArmAdapter`（或 `CameraAdapter` / `TactileAdapter` / `GripperAdapter`），并加上装饰器：
   ```python
   @AdapterRegistry.register_arm("so101")
   class SO101ArmAdapter(ArmAdapter):
       ...
   ```
2. **在 `robot_core/adapters/__init__.py` 中导入该模块**（硬件 SDK 写在 `connect()` 内部延迟导入，避免影响无该硬件的机器）；
3. **在 `configs/profiles/` 新建 1 份 YAML 档案**（例如 `so101_orbbec.yaml`）：
   ```yaml
   robot_id: so101_cell_01
   arm:
     adapter: so101
     params:
       port: /dev/ttyACM0
   ```

开发目录可使用档案名，独立部署请显式传入外部文件路径。新增适配器须随部署环境提供并完成注册。七轴 Mock 只验证接口维度，不能证明新机械臂的运动学、传感器外参或安全条件已经满足。
