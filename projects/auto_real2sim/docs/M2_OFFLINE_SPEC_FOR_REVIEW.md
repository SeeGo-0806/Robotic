# `auto_real2sim` · M1.3 尾项签收 & M2 离线阶段交付审查包

> **日期**：2026-12-16  
> **范围**：① 关闭 `M1_3_ENGINEERING_REVIEW.md` 遗留的外部人工核验文件字节核验；② 正式交付 **M2（Phase 2 离线版）** 安全范围发现、RGB-D 坐标链回放、16~24 视角 MuJoCo 碰撞预演与契约 2（`capture_manifest.json` v1.0）。本轮全程离线（`--dry-run`），零真机串口调用、未解锁 `--execute`。

---

## 一、M1.3 人工核验尾项闭环（可正式全项签收 M1）

- **改动落点**：`01_camera_calibration/calibration/profile_io.py`（`_check_extrinsic_identity_and_quality`）
  - 当 `extrinsics.source == "legacy_samples_attested"` 时，准入与写回共用检查现在按 `attestation_ref` 读取本地核验文件并核对原始字节 SHA-256 与字段一致性；保留 `load_camera_profile` 归档可读性，但文件被修改或移走时均拦截准入与活动写回且原工作台文件逐字节不变。
- **三项 M1 验证实测全绿**：
  1. `python -B -m unittest discover -s tests -v`（01_camera_calibration）→ **11/11 OK**
  2. `python -B ..\docs\m1_2_review_probe.py` → 8 项反例全拦截，`matched` 正例通过
  3. `python -B ..\docs\m1_3_attestation_probe.py` →
     - `original matches: True ready: True written: True`
     - `modified matches: False ready: False written: False`
     - `missing matches: False ready: False written: False`

---

## 二、M2 离线产品架构与交付清单（`C:\Robotic\projects\auto_real2sim\02_safe_auto_capture\`）

| 模块 | 核心职责与硬约束 |
| :--- | :--- |
| `capture_core/coordinate_chain.py` | **门控 1**：在加载运动/仿真模块前强制 `require_profile_ready_for_capture(profile, require_depth=True)` 并用 `compute_profile_file_sha256` 绑定实际 YAML 快照字节；反投影使用 `cv2.undistortPoints` 保留原始畸变系数，**拒绝 `uint16` 原始整型深度且绝不对 `depth_m` 二次乘 `raw_depth_scale`**；对缺深度、分辨率失配、时间错配 (`> 50 ms`)、低有效率全部 fail-closed 拒止。 |
| `capture_core/table_discovery.py` | 固定种子确定性 RANSAC + SVD 精修桌面平面拟合；点数不足、内点率 `< 35%`、倾角 `> 6°` 或桌面高度越界时直接返回 `ok=False` 停止生成可执行计划；并将观测桌面边界与 `safety_limits.yaml` 围栏求交得到 `safe_work_bounds_xy`。 |
| `capture_core/viewpoint_planner.py` | 支持 **Mode B (`orbit_3d`)**（默认 18 个半球环绕视角，2 层仰角 `48°/68°`，半径 `0.23~0.24 m` 落于 D405 `15~35 cm` 甜点区）与 **Mode A (`recognition`)**（16 个高空 `33~37 cm` + 近距 `16~19 cm` 多方位视角，带 `height_tag` 与 `session_id`）。 |
| `capture_core/mujoco_dry_run.py` | **门控 2**：强制读取主仓唯一 `C:\Robotic\hardware\configs\safety_limits.yaml`（缺失/残缺立即报错停机，无静默默认回退）；构建官方 `Alicia_M_v1_2_follower.xml` + 实体桌面 + `link6` 腕部 D405 保守碰撞盒；采用 **精确 5×6 切平面相机光轴 IK**（3-DoF 光学中心 + 2-DoF 光轴指向，释放 1-DoF 光轴滚转冗余到零空间避免翻腕）；逐视角检查软限位、围栏、腕部/夹爪/指尖/相机离桌净空、MuJoCo 零桌碰/零自碰并保存精确 `rejection_reasons`；再按最小关节行程排程并以 `<= 2.0°` 步长密集预检**全部视角间过渡轨迹**（含停泊往返），冲突视角自动剔除并记 `TRANSITION_COLLISION`。 |
| `capture_core/manifest_io.py` | **契约 2 (`capture_manifest.json` v1.0)**：强校验并原子落盘 `camera_profile_file_sha256`、`safety_limits_sha256`、`time_base`、`table_discovery`、`planning_summary`、全部候选视角（含通过的真实 FK `T_base_link6_fk / T_base_cam_cv_fk` 与拒绝明细）、全部过渡段预检记录与帧级元数据。 |
| `scripts/run_safe_capture_dry_run.py` | `msdk` 入口 CLI：默认 `--dry-run`，对 `--execute` 硬阻断（退出码 `4`，须待真机准入单独评审）。 |
| `configs/default_safe_capture.yaml` | 仅存放回放/RANSAC/视角模板参数，严禁复制或覆盖 `safety_limits.yaml` 中的硬件限位。 |
| `tests/test_m2_offline_capture.py` | 4 组完整离线验收测试（门控 1/2 拒止、坐标链精确恢复与 4 类坏输入拒止、18 视角 `orbit_3d` + 16 视角 `recognition` + 故意注入穿桌/超臂展视角拒止、CLI 端到端契约绑定与 `--execute` 拦截）。 |

---

## 三、本机 `msdk` 实测结果（2026-12-16）

1. **M2 离线单元测试**（在 `02_safe_auto_capture` 下运行 `python -B -m unittest discover -s tests -v`）：
   - **Ran 4 tests in 4.839s — OK**（0 skipped）
2. **Mode B (`orbit_3d`) 18 视角端到端预演**（`workspace_runs/m2_verify_orbit3d/capture_manifest.json`）：
   - 桌面 RANSAC：`Z = +0.0000 m`，倾角 `0.00°`，内点率 `97.6%`
   - MuJoCo 视角预演：**通过 16/18**（拒绝 2 个：`{'IK_UNREACHABLE': 2}`）
   - 过渡预演：**17 段全段安全 = True**，限速 `18.0°/s`，预计总用时 `31.9 s`，`plan_executable = True`
3. **Mode A (`recognition`) 16 视角端到端预演**（`workspace_runs/m2_verify_recognition/capture_manifest.json`）：
   - MuJoCo 视角预演：**通过 15/16**（拒绝 1 个：`{'IK_UNREACHABLE': 1}`），`high`/`low` 双层均覆盖
   - 过渡预演：**16 段全段安全 = True**，限速 `18.0°/s`，预计总用时 `25.8 s`，`plan_executable = True`

---

## 四、建议请 GPT 重点审查的 M2 关键工程点

1. **5-DoF 光轴 IK vs 6-DoF 全姿态 IK**：巡拍释放相机绕光轴 `+Z` 的滚转自由度后，通过率从 `4/18` 提升至 `16/18` 且离桌净空显著增大，并在 `capture_manifest.json` 中落盘真实 MuJoCo FK 得到的 `T_base_cam_cv_fk`（包含实际滚转角）。该设计对 Phase 3 TSDF 融合与 Phase 4 视觉标注是否有任何隐藏风险？
2. **契约 2 (`capture_manifest.json` v1.0) 字段完备性**：在进入真机准入评审和 Phase 3（TSDF/Blender/MuJoCo）前，契约 2 的反序列化校验、过渡路径记录、以及运行期帧元数据（`timestamp_s` / `robot_timestamp_s` / `exposure_us` / `time_base` / `T_base_cam_cv`）还需要补充哪些强校验或防错字段？
3. **视角间过渡插补模型与真机一致性**：当前 M2 过渡预检采用关节空间线性插补（与 Alicia-M 固件 1 kHz 关节空间线性插值 / MoveJ 同步轨迹同型，步长 `<= 2.0°`）；在上真机前是否需要额外检查单步相邻视角最大关节跨度或引入动态自碰安全裕度？
