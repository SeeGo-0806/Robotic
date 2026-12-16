# Grasp 项目每日核心进度日志（Alicia-M + D405 视觉抓取）

> 原则：只记**最关键的结论、核心数值、文件路径与下一步待办**，一眼看懂当前做到了哪一步。

---

## 当前状态速览（截至 2026-12-16）

| 模块 | 当前状态 | 关键指标 / 位置 |
| :--- | :--- | :--- |
| **腕部 D405 手眼标定** | ✅ 已完成并落盘 | 方法：`lesson02c_horaud` \| **RMSE = `4.03 mm`** \| `pos_in_link6 = [-64.1, +8.3, +57.7] mm` \| 文件：[workbench_sim2real.yaml](../../hardware/calibration/workbench_sim2real.yaml) |
| **工作台桌面与围栏标定** | ✅ 已完成 | 激活工作区：`zone_2_123733` (`X:[0.248, 0.455]m, Y:[-0.134, 0.148]m, Z_table=-0.0104m`) |
| **抓取视觉数据集 V1** | ✅ 采集 + 标注 + 零泄露划分完成 | 280 张 RGB+深度（7 个 Session，4 类 `block / pen / cap / stone`，1174 个多边形），Train 198 / Val 42 / Test 40 |
| **分割模型训练 V1** | ✅ 训练 + Test 盲评 + ONNX 就绪 | `YOLO11s-Seg` (RTX 3060) \| Test Mask **`mAP50 = 98.2%`**, **`mAP50-95 = 82.5%`** \| 权重：[grasp_v1_yolo11s.onnx](03_inference_deploy/models/grasp_v1_yolo11s.onnx) |
| **真机两段式实物抓取** | ⏳ 待实测 | 下一步：上位机选 `03b` 插件核验实时 3D 坐标 → `run_grasp_pipeline.py --execute --target block` |

---

## 每日时间轴记录

### 2026-12-08
- **真机 SDK 基础链路打通**：`01_native_sdk_guide.py` 在 Alicia-M (`COM9`) 实测连接、MIT 增益初始化、关节运动、FK/IK 下探、夹爪开合与回零 100% 通过。
- **手眼标定前置准备**：
  - 核实关键坐标系偏置：原厂 `alicia_m_sdk` 的 `get_pose()` 返回 `tool0`，位于 `link6` 沿 `+Z` 前方精确 **`150.0 mm`**；`grasp_center` 位于 `link6` 前方 **`122.0 mm`**（两者差 `28 mm`）。
  - 生成 1:1 300 DPI 带 100 mm 校验尺的 A4 标定板（ChArUco `5×7, 30mm` + ArUco/AprilTag `50mm`）至 `hardware/calibration/`。
  - 完成第 2 课脚本 `02a`（D405 内参/深度反投影）、`02b`（标签 PnP + 深度尺度校验）、`02c`（眼在手上 4 算法标定），并定位修复 OpenCV 5.1.0 ChArUco 绘制兼容问题。

### 2026-12-10
- **腕部 D405 眼在手上标定完成**：
  - 使用 `02c_hand_eye_calibration.py` 完成真机多姿态手眼标定，最优算法 `HORAUD`，一致性 **`RMSE = 4.03 mm`**，`calibrated: true` 已写回 `hardware/calibration/workbench_sim2real.yaml`（精度已满足两段式 Look-Again 抓取；后续如需更高静态精度，可用上位机多补大转角样本压至 `< 2 mm`）。
- **工作区整理与环境隔离**：
  - 抓取项目统一迁至 `C:\Robotic\projects\grasp\`，确立三环境隔离：`msdk`（采图/上位机/ONNX 真机部署）、`grasp_train`（标注/RTX 3060 训练）、`zzz`（远程 5070 Ti）。
- **上位机插件接入 & Stage 1 采图完成**：
  - 新增上位机插件 `03a_grasp_dataset_collector_plugin.py` 与 `03b_grasp_onnx_preview_plugin.py`（通过 V4 上位机全套 12 项回归测试）。
  - 通过上位机联动 D405 采集 **280 张** RGB + 对齐深度图（`high=170 / low=110`），按真实时间停顿补分为 7 个防泄露时间段 Session（`S01_t1429` ~ `S07_t1541`）。
  - 在 `grasp_train` 安装 `x-anylabeling-cvhub 4.3.4` 并生成一键启动器 `06_启动XAnyLabeling标注_grasp_train.bat`。

### 2026-12-16
- **Stage 2 标注验收通过**：完成全部 280 张图人工核验的多边形实例分割标注（`block: 487 / stone: 247 / cap: 217 / pen: 223`，共 1174 个 polygon，零格式错误）。
- **Stage 3 零泄露划分通过**：运行 `prepare_and_split_dataset.py`，严格按 Session 整块划分为 Train 198 / Val 42 / Test 40（零泄露 PASS，零告警）。
- **Stage 4 本机 RTX 3060 训练 & ONNX 导出完成（`EXP-005`）**：
  - `yolo11s-seg.pt` 训练 100 轮（耗时 11m58s，无过拟合）；
  - 独立 Test 集闭卷成绩：Box/Mask `mAP50 = 0.9819`、Box `mAP50-95 = 0.8897`、Mask `mAP50-95 = 0.8250`（`block 0.956 / stone 0.889 / pen 0.769 / cap 0.686`）；
  - 已导出 `grasp_v1_yolo11s.onnx`（38.7 MB），在 `msdk` 用真实测试图 + 真实深度跑通 `03b` 插件实测（单帧 `167 ms`，输出坐标、宽 34.5 mm、偏航角 0.6° 全部正常）。
  - *待优化备忘*：V1 无纯空桌负样本（`BG=0`），若实机预览发现空桌垫偶尔闪框，V2 补拍 15~20 张空桌图微调即可。
  - 实际项目结果：![image.png](assets/image-20261216145021750.png)
- **开始测试能否稳定抓取**

  -写入一个脚本：可以用简单的终端输入命令来控制抓取："C:\Robotic\workspaces\launchers\07_交互指令视觉悬停_msdk.bat"
-

---

## 每日续写模板（复制粘贴到上面最新日期处）

```markdown
### YYYY-MM-DD
- **今天做了什么**：
- **核心结果 / 数值**：（如：手眼 RMSE / 实抓 10 次成功 X 次 / 误差偏置）
- **遇到的问题与原因**：
- **明天第一步**：
```
