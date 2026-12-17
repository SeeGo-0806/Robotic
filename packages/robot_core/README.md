# `robot_core` — 跨机器 / 跨接口 / 跨系统机器人底层控制底座（Layer 1）

> **核心理念：「写一次底层硬件适配器，所有上层业务（抓取采数、6D 位姿标定、视觉伺服、VLA 推理、上位机监控）零代码修改跨机/跨系统复用。」**

`robot_core` 是 `C:\Robotic` 仓库的 **Layer 1 纯无 UI 核心包**：
- **零 UI 依赖**：不依赖 PySide6 / Tkinter / OpenGL，可在 Windows、Ubuntu Linux、工控机或无头容器内运行；
- **零厂商强绑定**：核心逻辑只依赖 `numpy / scipy / PyYAML`，具体厂商 SDK 全部隔离在 `adapters/` 中延迟加载；
- **统一实时状态字典**：向上层项目提供硬件无关的标准观测字典 `get_state_dict()`，自由对接任意数据格式（HDF5 / LeRobot / BOP-6D / COCO 等）。

---

## 一、快速安装（Windows / Ubuntu Linux 通用）

```bash
# 方式 A：标准可编辑安装（推荐新机器 / 新成员 / Linux 部署）
pip install -e packages/robot_core --no-build-isolation --no-deps

# 方式 B：本机 msdk / grasp_train 环境已通过 robotic_workspace.pth 自动注册，可直接 import robot_core
```

验证安装（无需任何真机硬件，使用内置虚拟适配器即可跑通）：

```bash
python packages/robot_core/tests/test_robot_core.py
```

---

## 二、5 行代码上手（上层项目统一调用方式）

```python
from robot_core import RobotPlatform

# 1. 通过 YAML 档案装配整机（开发无硬件时换成 "mock_robot_dev.yaml" 即可 1:1 联调！）
with RobotPlatform.from_profile("alicia_m_d405_synria.yaml") as bot:
    ok, report = bot.connect(connect_cameras=True, connect_tactile=True)

    # 2. 获取硬件无关的标准实时状态字典（供采数、6D 标定、视觉伺服、策略推理直接消费）
    state = bot.get_state_dict(include_images=True)
    # state["arm"]     -> joint_positions_deg / rad / vel / torque / T_base_ee / grasp_pos_m
    # state["gripper"] -> position [0..1000] / opening_mm / force_ctrl_state / force_mn / slip_events
    # state["tactile"] -> connected / left_mn[60] / right_mn[60] / fps
    # state["cameras"]["wrist_d405"] -> rgb (H×W×3 uint8) / depth_m (H×W float32) / intrinsics

    # 3. 7 段限加加速度 S 曲线平滑运动 + 最小充分力压触抓取 + 搬运全程自动保力防滑
    bot.move_cartesian([0.30, 0.00, 0.14], mode="Arch", speed=25.0)
    bot.adaptive_grasp()
    bot.move_cartesian([0.30, 0.00, 0.22], mode="MoveL", speed=20.0)
    bot.release()
# 离开 with 块自动停止力控、柔顺松开并低速安全停泊防掉落！
```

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
    └── test_robot_core.py               # 隔离性 / YAML 装配 / 7-DOF 换机热插拔测试
```

### 压触力控核心物理原则：**最小充分力（`minimum_sufficient_force_v2`）**

经真机多材质实测验证：**刚性强的轻物体所需总 `mN` 往往反而小于大面积包络的软物体**（决定夹持力的是重量/摩擦系数与局部压强，而非单纯刚度）。因此 `force_control.py` 采用：
1. **柔触按面积定初力**：初始恒力由 `有效接触点数 × 温和单点面压 × 应力集中保护 × 屈服保护` 连续决定——轻硬物自然给小 `mN`（不盲目硬挤），软海绵按大面积均匀低面压包络（不压瘪），易形变薄壁（空纸杯）检测到屈服比 $\rho_{\text{yield}} < 0.72$ 自动降力并锁紧形变底线 `g_min_guard`；
2. **刚度管稳定与防滑天花板**：在线辨识刚度 $K_{\text{eff}}$ 负责计算刚度归一化导纳增益 $K_{\text{adm}} = \alpha / (K_{\text{eff}} + K_0)$（跨 100× 刚度一致临界阻尼零振荡）与滑移补力天花板；
3. **滑移按需补力**：仅当抬升/搬运中出现压力中心 CoP 漂移（`≥ 2.5 mm`）或法向力骤降（`≥ 18%`）时才按需逐步加力，**不滑绝不多加力**；
4. **Alicia-M FW108 M7 实测适配**：针对固件 M7 约 `10 units` 帧间边沿触发死区，`alicia_m` 底层内置 `12 units` 迟滞事件门控 + 6 轴重力前馈锁存帧，确保每步 100% 触发且整臂零 `-Z` 下坠。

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

完成以上 3 步后，上层所有抓取、6D 位姿标定、数据采集脚本只需把 profile 文件名换成 `so101_orbbec.yaml`，**一行业务代码都不用改**。
