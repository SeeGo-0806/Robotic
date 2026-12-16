# `auto_real2sim` 产品目标・定位与里程碑 M1 交付审查包（供 ChatGPT Plus 评审）

> **用途**：本文件汇总 `auto_real2sim` 的产品目标、定位、以及已落地并通过真机实测的 **里程碑 M1（Phase 1）** 完整产品架构与验收指标。可直接整篇发给 ChatGPT Plus 进行架构挑刺与工程评审。

---

## 一、产品目标与定位

### 1. 整体产品定位（`auto_real2sim`）
- **一句话定位**：面向 6-DoF 桌面机械臂（当前底座为 Synria Alicia-M v1.2 + 多型号相机）的 **「多相机统一接入 → 安全自动巡拍 → Real-to-Sim MuJoCo 实体建模 → 本地零 Token 自动标注样本工厂」** 插件化自动化流水线。
- **核心差异化原则**：
  1. **95% 重活全跑本机 / 远程 RTX 5070 Ti（0 Token 成本）**：采集、标定、碰撞预演、无头 Blender (`bpy`)、3D 重建与 `Florence-2/GroundingDINO + SAM2` 批量分割全部由确定性 Python 管线驱动；大模型只做架构评审与每阶段 1 张拼图质检。
  2. **强契约解耦**：四个阶段之间不互相耦合内部代码，全部通过 `workspace_runs/<run_id>/` 下的标准化文件传递：
     - Phase 1 → **`camera_profile.yaml`**（契约 1）
     - Phase 2 → **`capture_manifest.json`**（契约 2）
     - Phase 3 → **标准 MuJoCo MJCF 资产 + 场景**
     - Phase 4 → **零泄露 YOLO-Seg / COCO 数据集 + `qa_montage.png`**
  3. **硬件安全与环境隔离红线**：
     - 真机/标定/采图/仿真锁定 `msdk` 环境，训练与自动标注锁定 `grasp_train` / 远程 `zzz`（5070 Ti）；
     - Phase 1 严禁驱动机械臂自主运动（仅只读串口体检与标定解算）；Phase 2 任何自动运动必须先过 `safety_limits.yaml` + MuJoCo 碰撞预演，默认 `--dry-run`。

### 2. 里程碑 M1（Phase 1）的产品目标与边界
- **目标**：打造“换相机不改上层一行代码”的多相机统一感知与标定底座。
- **交付物边界**：
  - 统一抽象层 `BaseCameraAdapter` + `CameraPluginRegistry`（内置 RealSense 全系、USB-UVC、Mock，预留 Orbbec / ZED 单文件插件槽）；
  - 软硬件非侵入连接体检工具 `check_hardware_health.py`；
  - 统一内参 + 双构型（Eye-in-Hand / Eye-to-Hand）4 算法对比标定工具 `run_camera_calibration.py`；
  - 强校验契约 1：`camera_profile.yaml`（含与现有 `workbench_sim2real.yaml` 的无损双向兼容）。

---

## 二、M1 产品架构与核心技术规格

### 1. 代码模块清单（均位于 `C:\Robotic\projects\auto_real2sim\01_camera_calibration\`）
- `cameras/base.py`：`CameraIntrinsics`、`DeviceInfo`、`CameraFrame(rgb[H,W,3 uint8 RGB], depth_m[H,W float32 m]|None, intrinsics, timestamp)`、`BaseCameraAdapter` 及 `run_stream_health_check()`。
- `cameras/registry.py`：`CameraPluginRegistry` 与全局 `DEFAULT_REGISTRY`（深度相机优先排序、单驱动异常隔离）。
- `cameras/realsense_adapter.py`：支持 D405/D435/D435i/D455，强制 `rs.align(rs.stream.color)`，直读出厂 EEPROM 内参/畸变与 `depth_scale`，支持分辨率降级（`640x480@30 → 480x270@30 → 640x480@15`）。
- `cameras/uvc_adapter.py`：支持任意 USB 摄像头，Windows 优先 `CAP_DSHOW` 回退，`depth_m=None` 自动单目降级；未标定时显式置 `intrinsics.calibrated = False`。
- `cameras/mock_adapter.py`：无硬件离线自测用虚拟相机（默认不进入真机 `discover_all()`）。
- `calibration/profile_io.py`：契约 1 `camera_profile.yaml` (`schema_version: "1.0"`) 读写与严格校验（SE(3) 正交性、`det(R)=+1`、内参正定），以及无损同步 `workbench_sim2real.yaml`（`eye_in_hand` 写 `wrist_camera`，`eye_to_hand` 写 `external_cameras.<key>`）。
- `calibration/intrinsic_calib.py`：基于仓库现有 A4 `5×7` `DICT_4X4_50` (`30mm/22mm`) ChArUco 的单目内参标定与出厂内参重投影验证（兼容 OpenCV 5.1.0）。
- `calibration/hand_eye_solver.py`：统一求解：
  - **Eye-in-Hand**：$T_{\text{base\_link6}}^{(i)} \cdot T_{\text{link6\_cam}} \cdot T_{\text{cam\_board}}^{(i)} = \text{const}$
  - **Eye-to-Hand**：$(T_{\text{base\_link6}}^{(i)})^{-1} \cdot T_{\text{base\_cam}} \cdot T_{\text{cam\_board}}^{(i)} = \text{const}$
  - 同时对比 `PARK / TSAI / HORAUD / DANIILIDIS` 4 种 OpenCV 算法，按闭环位置 RMSE (mm) + 旋转测地离散 RMS (°) 择优。
- `scripts/check_hardware_health.py` & `scripts/run_camera_calibration.py`：两大 `msdk` 入口 CLI（均接入 `shared.env_guard.require_env("msdk")`）。
- `tests/test_m1_camera_and_calib.py`：8 项标准库 `unittest` 自动化验收测试。

---

## 三、本机 `msdk` 实测与验收结果（2026-12-16 实跑）

1. **自动化单元测试**：`8/8 PASS`（0.331 s）
   - 覆盖：RGB-D / 单目双模式契约、自定义 Orbbec 插件注册、SE(3) 非法矩阵拦截、`camera_profile.yaml` 读写回环、Eye-in-Hand & Eye-to-Hand 合成真值恢复（误差 `< 0.05 mm`）、OpenCV 5.1.0 ChArUco 角点与重投影验证、`workbench_sim2real.yaml` 无损合并、真机样本回归。
2. **真机历史手眼样本离线复算**（`C:\Robotic\hardware\calibration\hand_eye_samples.json`，10 组）：
   - 最优算法：**HORAUD**，`RMSE = 4.03 mm`（`Max = 8.01 mm`，`RotRMS = 1.38°`）
   - 4 算法对比：`HORAUD 4.03mm | PARK 4.05mm | TSAI 4.17mm | DANIILIDIS 4.32mm`
   - 位置 `[-64.07, +8.30, +57.67] mm` 与原仓库已验证真机参数完全一致。
3. **本机真机只读硬件连接体检**（`check_hardware_health.py --include-mock`）：
   - `realsense:261922276712 (RealSense D405, FW 5.17.0.10, USB 3.2)`：**PASS**，`29.95 FPS`，丢帧 `0.0%`，深度有效率 `55.6%`，中心深度 `319.6 mm`，真实 EEPROM 内参 `fx=393.54, fy=393.12` + `inverse_brown_conrady` 畸变，自动生成合法 `camera_profile.yaml`。
   - `uvc:1 (USB UVC Camera #1)`：**WARN**，`30.05 FPS`，丢帧 `0.0%`，单目降级正常，并准确提示“内参尚未标定”。
   - 机械臂串口（纯只读）：检测到候选口 `['COM8', 'COM9']`，默认口 `COM9` 在线（全程零上使能、零运动）。

---

## 四、建议请 ChatGPT Plus 重点审查的 5 个问题

1. **契约 1 (`camera_profile.yaml`) Schema 是否足够支撑 Phase 2~4？**
   - 例如：Phase 3（TSDF / 3D 重建）与 Phase 4（深度去桌面阴影）是否还需要在 `camera_profile.yaml` 中补充额外字段（如 `depth_range_m: [min, max]`、`camera_exposure_mode`、或 `T_link6_cam_mujoco` 预计算字段）？
2. **Windows 下 RealSense 同时暴露 UVC 节点的去重问题**：
   - 实测中 D405 在 Windows DirectShow 下也可能映射出 UVC 索引；是否应在 `OpenCVUVCAdapter.probe()` 中过滤掉 RealSense 的 UVC 虚拟端点（通过设备名/VID `8086`），避免误把 D405 当普通单目摄像头重复体检？
3. **手眼一致性误差指标是否需要升级？**
   - 目前 4 算法择优以“标定板原点位置 RMSE (mm) + 旋转测地 RMS (°)”为主；是否应升级为**标定板 4 个外角点在基座系下的联合 3D RMSE**（更能耦合平移与旋转误差，避免原点距离近时旋转误差被低估）？
4. **D405 畸变模型 `inverse_brown_conrady` 与 OpenCV `solvePnP` / `undistort` 兼容细节**：
   - RealSense D405 的 `rs.distortion.inverse_brown_conrady` 与 OpenCV 标准 `brown_conrady` 在畸变方向上略有差异（D405 镜头畸变很小，约 `-0.047`）；Phase 2/3 对像素反投影做 TSDF 时，是否需要专门标注或通过 `rs2_deproject_pixel_to_point` 语义校验？
5. **面向 M2（Phase 2 安全自动巡拍）的衔接建议**：
   - 在 M1 的基础上进入 M2（桌面 RANSAC + `safety_limits.yaml` + MuJoCo 预演 + 16~24 视角自动环拍），你建议 M1 先补哪些小修补，再冻结契约 1 进入 M2？
