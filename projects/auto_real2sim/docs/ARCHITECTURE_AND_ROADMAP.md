# `auto_real2sim` 完整架构设计书与 4 阶段里程碑计划

> **适用主仓**：`C:\Robotic\`（遵守根 [AGENTS.md](../../../AGENTS.md) 与 [WORKSPACE_MAP.md](../../../docs/WORKSPACE_MAP.md)）  
> **硬件底座**：Synria Alicia-M v1.2（可扩展至其他 6-DoF 臂）+ 多型号相机（RealSense 全系 / USB UVC / 可插拔 Orbbec·ZED）+ 本机 RTX 3060 (6 GB) + 远程 Ubuntu RTX 5070 Ti (`zzz` CLI)

---

## 1. 破局思路：如何做到「看似全自动大模型，实则几乎 0 Token 消耗」？

直接让 ChatGPT Plus 或云端多模态大模型去“逐张看 300 张图、一步步点 Blender 按钮、逐帧下发机械臂指令”有三大死穴：① **极烧 Token / 撞 Plus 频控**；② **跨软件 GUI 操控极其脆弱**；③ **物理机械臂有安全风险**。

本项目的核心工程原则是 **「确定性 Python 管线主控 + 本地/5070 Ti 开源模型零 Token 扛重活 + 云端大模型只做门控质检」**：

| 角色 | 干什么活（职责严格边界） | 成本与频率 |
| :--- | :--- | :--- |
| **本地 Python 管线**（`msdk` + 无头 Blender CLI + MuJoCo） | 硬件探测、OpenCV 标定、安全轨迹规划与碰撞预检、自动巡拍、无头 `blender --background --python ...` 网格归一化与凸分解、MuJoCo MJCF 合成、数据集零泄露划分 | **0 Token**，毫秒~秒级确定性执行 |
| **本地/远程 5070 Ti 开源 AI 模型**（`grasp_train` / `zzz`） | ① 批量实例分割自动标注（`Florence-2 + SAM2` / `Grounded-SAM2`）<br>② 3D 物体实体重建（多视角 RGB-D TSDF 或 `TRELLIS` / `TripoSR` / `Hunyuan3D-2`） | **0 Token**，吃自己显卡算力，几分钟跑完数百张图 |
| **Antigravity（主力工程执行 AI）** | 在本机读写代码、跑无头 Blender / MuJoCo 自动化测试、排查串口/驱动/环境报错、通过 `zzz` 提交远程 5070 Ti 任务 | 仅在**开发迭代与异常排错**时消耗 |
| **ChatGPT Plus（架构评审 + 轻质检顾问）** | ① 评审算法选型与超参数策略；② 每阶段结束后，你只需发给它 **1 张高密度拼图 (`qa_montage.png`) + 30 行 `summary.json`**，让它判断语义类别、挑出坏样本或给优化建议 | 每次运行仅 **1~2 轮对话**，完全不撞 Plus 限额！ |

---

## 2. 系统总体数据流与契约架构

四个阶段之间**不互相耦合代码内部实现**，全部通过 `workspace_runs/<run_id>/` 下的标准化 JSON/YAML 契约文件传递数据（任何阶段都可独立重跑或替换算法）：

```mermaid
flowchart TD
    subgraph P1["Phase 1: 多相机硬件抽象与自动标定 (msdk)"]
        A1["BaseCameraAdapter\n(RealSense / USB-UVC / Orbbec·ZED槽)"]
        A2["软硬件连接自检 + 内参读取\n+ Eye-in-Hand / Eye-to-Hand 标定"]
        A1 --> A2
    end

    C1[("契约 1:\ncamera_profile.yaml\n(内参K/畸变/外参T/RMSE)")]

    subgraph P2["Phase 2: 安全范围发现 & 两用途自动巡拍 (msdk)"]
        B1["桌面RANSAC + safety_limits.yaml\n+ MuJoCo碰撞与IK可达性预演"]
        B2["用户确认安全门禁 -> 真机低速巡拍\nMode A: 高低多视角识别图\nMode B: 16~24视角3D环拍图"]
        B1 --> B2
    end

    C2[("契约 2:\ncapture_manifest.json\n(RGB + 对齐Depth + 精准T_base_cam)")]

    subgraph P3["Phase 3: Real-to-Sim 3D实体建模 (5070Ti + Blender CLI + MuJoCo)"]
        D1["桌面/障碍物: D405深度程序化 MjSpec"]
        D2["待抓物体: 5070Ti 3D重建\n-> 无头Blender毫米尺度对齐/减面/凸包"]
        D3["合成标准 MuJoCo MJCF 仿真场景\n+ 10项物理穿模/抓取自检"]
        D1 --> D3
        D2 --> D3
    end

    subgraph P4["Phase 4: 本地零Token自动标注 & 样本集工厂 (3060 / 5070Ti)"]
        E1["Florence-2/GroundingDINO + SAM2\n(+ 深度去桌面滤波辅助)"]
        E2["导出 X-AnyLabeling .json\n+ 按Session零泄露划分 YOLO-Seg/COCO"]
        E3["生成 1 张质检拼图 qa_montage.png\n(供人工或ChatGPT Plus低Token复核)"]
        E1 --> E2 --> E3
    end

    P1 --> C1 --> P2 --> C2
    C2 --> P3
    C2 --> P4
```

---

## 3. 四大阶段详细工程设计

### Phase 1：多型号相机统一抽象与自动标定（`01_camera_calibration/`）
- **目标**：无论未来换成 D405、D435i、D455、普通 USB 摄像头还是 Orbbec / ZED，上层所有巡拍、建模、标注代码**一字不改**。
- **核心抽象 `BaseCameraAdapter`**：
  - 统一接口：`probe() -> DeviceInfo`、`open()`、`get_frame() -> CameraFrame(rgb, depth_m|None, intrinsics, timestamp)`、`close()`。
  - **第一批内置 3 个适配器**：
    1. `RealSenseAdapter`（支持 D405 / D435 / D435i / D455，强制 `rs.align(color)`，读取真实 EEPROM 内参 + 畸变 `coeffs`）；
    2. `OpenCVUVCAdapter`（支持任意 USB 摄像头，`depth_m=None` 自动降级为单目模式，并支持自动棋盘格内参标定）；
    3. `PluginRegistry`（标准注册表，未来接 Orbbec / ZED 只需新增 1 个单文件驱动）。
- **连接验证 + 双构型标定**：
  - 自动执行「设备枚举 → 取流帧率/丢帧体检 → 深度有效率体检（深度相机）→ 机械臂串口只读连通体检」；
  - 统一支持 **Eye-in-Hand（求 `T_link6_cam`）** 与 **Eye-to-Hand（求 `T_base_cam`）**，沿用 ChArUco 4 算法对比并输出标准化 `camera_profile.yaml`（兼容并同步 `hardware/calibration/workbench_sim2real.yaml`）。

### Phase 2：安全范围自动发现 & 两用途自动巡拍（`02_safe_auto_capture/`）
- **硬性安全门禁（绝不可跳过！）**：
  1. 强制读取全局唯一的 [safety_limits.yaml](../../../hardware/configs/safety_limits.yaml)（软限位、`grasp_center_z_min_m`、速度上限、MIT 增益）；
  2. 先用 D405 俯视拟合桌面高度 `z_table_m` 与工作区边界 `work_bounds`；
  3. **先在 MuJoCo 里无真机预演整条巡拍轨迹**（验证每个路点 IK 收敛、无自碰、无撞桌、腕部离桌 >= 安全余量，并把轨迹与预计用时展示给用户）；
  4. 必须由用户显式确认 `--execute` 后才以低速（`<= 18`）+ 7 段 S 曲线柔顺执行，全程受 `SIGINT/SIGTERM` 与 `finally` 防掉臂保护。
- **两用途自动拍摄轨迹模板**：
  - **Mode A（物体识别训练集模式）**：在工作区上方自动规划「高空层（`32~40 cm`）+ 近距层（`13~18 cm`）+ 多种倾斜/偏航角」点位，自动打 `session_id` 与 `height_tag`；
  - **Mode B（3D 实体建模环拍模式）**：围绕目标中心自动生成 16~24 个半球环绕俯视角（保持目标位于 D405 `15~35 cm` 最佳深度甜点区），同步记录每一帧**高精度已知外参 `T_base_cam[i]`**（这一步极值钱——因为机械臂 FK + 手眼标定直接免去了 COLMAP 算位姿失败和尺度漂移的痛点！）。

### Phase 3：自动识别 → 无头 Blender 实体建模 → MuJoCo 仿真环境（`03_real2sim_modeling/`）
- **渐进两档策略（先 100% 跑通物理，再叠高逼真外观）**：
  - **背景/工作台/固定障碍**：直接用 D405 深度平面与占用体素，程序化生成 `MjSpec` 桌面、围栏与边界障碍（几秒搞定，毫米级精确）。
  - **待抓物体 3D 资产（双引擎可选）**：
    - *路径 3A（多视角 RGB-D TSDF 融合 — 绝对毫米尺度最准）*：利用 Phase 2 环拍自带的 `T_base_cam[i]` + 对齐深度图，用 Open3D TSDF 直接融合出真实比例的水密 3D 网格（无需 COLMAP！）；
    - *路径 3B（本地开源 3D 生成 — 补全背面/底部细节）*：在远程 5070 Ti 上跑 `TRELLIS` / `TripoSR` / `Hunyuan3D-2` 生成完整贴图网格，再用 D405 真实点云包围盒做**绝对毫米尺度缩放对齐**！
  - **无头 Blender (`blender --background --python ...`) 自动化加工**：
    - 无需人工点开 Blender 界面！Python 直接调命令行脚本完成：坐标系对齐（Z-up）、质心归零、网格清理与减面、PBR 纹理烘焙、凸分解碰撞体（CoACD / VHACD）生成；
    - 输出标准 **MuJoCo MJCF (`model.xml` + visual/collision meshes)**，自动合成进 Alicia-M 仿真场景，并跑静置/抓取物理稳定性体检（可直接复用 Antigravity 内置的 `blender-creation` & `mujoco-audit` 规范！）。

### Phase 4：本地零 Token 自动标注 & 样本集工厂（`04_auto_dataset_factory/`）
- **双保险自动标注**：
  - **引擎**：在 `grasp_train`（RTX 3060）或远程 5070 Ti（`zzz`）上运行本地开源 `Florence-2 + SAM2` / `Grounded-SAM2`；
  - **深度去桌面硬过滤（机器人专属提纯绝招！）**：结合 D405 对齐深度图，自动剔除高度接近桌面 $Z < z_{\text{table}} + 3\text{ mm}$ 的阴影像素，天然消除“把影子标进掩码”的顽疾！
- **低 Token 质检闭环**：
  - 自动筛选出低置信度 / 掩码面积异常的 Top 16 张图，拼成 **1 张 `qa_montage.png`** + `audit_summary.json`；
  - 你只需把这 **1 张拼图**发给 ChatGPT Plus（或自己扫一眼），有问题的几张在 `X-AnyLabeling` 微调，然后一键调用零泄露分组划分，同时产出 `YOLO-Seg` / `COCO` / `3D 点云` 标准样本集！

---

## 4. 分阶段里程碑与验收标准（稳步迭代，每步都可独立交付！）

| 里程碑 | 阶段目标 | 核心交付物 | 量化验收标准 |
| :--- | :--- | :--- | :--- |
| **M1** | 多相机抽象层 + 软硬件体检 + 标定统一化 | `BaseCameraAdapter` + `RealSenseAdapter` + `OpenCVUVCAdapter` + 标定脚本 | 拔插 D405 与普通 USB 摄像头均能自动识别、出体检报告并生成统一 `camera_profile.yaml` |
| **M2** | 安全范围发现 + MuJoCo 预演 + 自动巡拍 | 轨迹生成器 + MuJoCo 碰撞预检器 + 真机低速环拍器 | MuJoCo 预演 0 碰撞后，真机低速全自动完成 16 视角环拍并输出完整 `capture_manifest.json` |
| **M3** | 无头 Blender + 3D 物体建模 → MuJoCo 场景 | TSDF/3D 重建脚本 + 无头 Blender `bpy` 规范化导出脚本 + MuJoCo 场景合成器 | 给桌面放 1 个实物，自动重建出真实毫米尺度的 MuJoCo MJCF 资产，在仿真里能稳定静置且被虚拟 Alicia-M 抓起 |
| **M4** | 零 Token 自动标注 + 1 图质检 + 样本集工厂 | 本地自动标注管线 + 深度去阴影滤波 + `qa_montage.png` 生成器 | 200+ 张图 0 Token 批量出 `labels/*.json`，有效率 `>= 90%`，一键出零泄露 `dataset.yaml` |

> **实施建议**：先完成当前 `projects/grasp/` 的第一次真机抓取闭环（建立最直观的体感），然后另开一个 Antigravity 对话窗口，按 `M1 → M2 → M3 → M4` 顺序稳步推进本平台；其中 **M4（本地零 Token 自动标注）** 甚至可以优先提前做，立刻反哺你现在 `projects/grasp/` 的 280 张图！
