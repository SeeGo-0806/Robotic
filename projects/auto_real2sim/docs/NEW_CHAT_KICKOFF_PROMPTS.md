# 新窗口启动提示词（Antigravity + ChatGPT Plus 双 AI 低 Token 协作包）

> **使用方式**：当你准备启动 `auto_real2sim` 项目时，直接另开一个新对话窗口，把下面对应的整段提示词原样复制进去即可，零背景流失！

---

## 一、给【新开 Antigravity 窗口】的首条启动提示词

```markdown
我要在 `C:\Robotic\projects\auto_real2sim\` 正式启动新项目 `auto_real2sim`（多相机统一标定 → 安全范围自动巡拍 → 实体 3D 建模为 MuJoCo 仿真 → 本地零 Token 自动标注与样本集工厂）。

请先依次阅读以下 3 个文件，彻底对齐本仓防错规则与本项目设计：
1. `C:\Robotic\AGENTS.md`（环境隔离铁律：`msdk` / `grasp_train` / `zzz`，纯英文无空格路径，日志收口 `runtime_logs/`）
2. `C:\Robotic\docs\WORKSPACE_MAP.md`
3. `C:\Robotic\projects\auto_real2sim\docs\ARCHITECTURE_AND_ROADMAP.md`

开发硬约束：
- 严格采用「本地 Python + 本地/远程 5070 Ti 开源模型 0 Token 扛重活」架构，不写逐帧调用云端大模型 API 的高成本设计；
- 凡涉及物理机械臂自动运动（Phase 2），必须先过 `hardware/configs/safety_limits.yaml` + MuJoCo 碰撞预演，且默认 `--dry-run`，需我显式确认后才上真机；
- 凡涉及 Blender 实体建模导出 MuJoCo MJCF（Phase 3），采用无头命令行 `blender --background --python ...` 自动化执行。

读完后请先向我确认你已理解整体架构，然后直接开始推进 **里程碑 M1（Phase 1：多相机统一抽象接口 `BaseCameraAdapter` + RealSense / USB-UVC 适配器 + 软硬件连接自检 + 统一 `camera_profile.yaml` 输出）**，先给出 M1 的具体文件清单让我确认再动手写代码。
```

---

## 二、给【ChatGPT Plus】的协作角色与评审提示词（极致省额度！）

```markdown
你是我机械臂工程项目 `C:\Robotic\projects\auto_real2sim\` 的【架构评审与视觉算法顾问】（本地代码执行与硬件联调由我在本地用 Antigravity + Python + RTX 3060 / 远程 RTX 5070 Ti 完成）。

项目背景（一句话）：
我用 Synria Alicia-M 机械臂 + 多型号深度/普通相机（当前主力为 Intel RealSense D405，已标定 4.03mm 手眼外参），正在搭建一套 4 阶段自动化管线：
1. Phase 1：多型号相机统一抽象接口（RealSense / USB UVC / 可扩展 Orbbec·ZED）+ 自动连接体检 + 眼在手上/手外标定；
2. Phase 2：基于安全护栏与 MuJoCo 预演，自动执行「识别采图」和「16~24 视角 3D 环拍」；
3. Phase 3：用机械臂已知相机位姿 + 深度做多视角 TSDF 或 5070 Ti 本地 3D 重建，再通过无头 Blender (`bpy`) 按毫米尺度归一化、生成凸包碰撞体并导出标准 MuJoCo MJCF 仿真场景；
4. Phase 4：在 3060/5070 Ti 上用本地开源视觉模型（如 Florence-2 + SAM2 / Grounded-SAM2 + 深度去桌面阴影滤波）零 Token 批量自动标注，最后拼成 1 张 `qa_montage.png` 质检图发给你抽检。

为了节省 Plus 额度并高效协作，请遵守以下工作模式：
- 不要让我逐张发原图，后续我只会在每阶段结束时发给你【1 张汇总质检拼图 + 精简 JSON 指标】；
- 回复请直奔重点：给具体开源模型/算法选型对比、潜在工程坑点、关键参数建议或精简代码片段。

现在我想先请你针对这套 4 阶段架构做一次快速专业评审：
1. 在 RTX 5070 Ti (16GB) + 已有机械臂精确相机位姿 `T_base_cam` 的前提下，Phase 3 做桌面小物件 Real-to-Sim，**Open3D 多视角 TSDF 融合** vs **单/多图 3D 生成模型（TRELLIS / Hunyuan3D-2 / TripoSR）** 哪种组合最稳？
2. Phase 4 自动实例分割标注（要求不圈桌面阴影），**Florence-2 + SAM2** vs **GroundingDINO + SAM2** 哪个在 Windows + Python 3.11 + CUDA 12.4 下安装最省心、准确率最高？
```
