# 给 `launch_studio.py`（V4 上位机）的专项优化提示词

> **用法**：把下面虚线框里的整段提示词直接复制，发给你正在优化 `C:\Robotic\launch_studio.py` 的对话窗口即可。它已经严格对齐了你现有的 Qt6 上位机代码结构与第 2 课插件标准接口，改完后你的所有 `my_examples/02*.py` 课程脚本就能零冲突直接挂载进上位机显示和采样！

---

```markdown
请基于当前 `C:\Robotic\launch_studio.py`（V4 PySide6 Qt6 上位机）代码，帮我完成以下 4 项与“视觉标定 & 外部课程脚本挂载”相关的工程升级（保持现有 MIT 调参、真机控臂、MuJoCo 数字孪生与安全护栏逻辑不受影响）：

### 任务 1：为上位机新增「外部课程视觉脚本挂载口（Vision Lesson Plugin Runner）」
我希望在 `C:\Robotic\my_examples\` 下学习/编写的视觉与标定脚本（例如 `02a_d405_intrinsics_depth.py`、`02b_fiducial_tags_pnp.py`、`02c_hand_eye_calibration.py` 及后续第 3/4 课算法脚本）可以直接挂载进 `launch_studio.py` 的实时画面中运行，复用上位机已经打开的 RealSense D405 视频流和 Alicia-M 实时位姿，避免外部脚本抢占 D405 和 COM9 串口。

请约定并实现如下轻量级标准插件接口（已在这 3 个脚本中实现好）：
- 目标 `.py` 模块提供工厂函数 `create_plugin()`，返回带 `name: str` 属性和以下方法的对象：
  ```python
  annotated_rgb, status_text, metrics = plugin.process_frame(
      rgb,          # (H, W, 3) uint8 RGB
      depth_m,      # (H, W) float32 meters (已对齐到 RGB)
      intr,         # dict: {"width", "height", "fx", "fy", "cx", "cy", "coeffs": [k1,k2,p1,p2,k3]}
      robot_state,  # dict: {"T_base_link6": 4x4 ndarray, "T_base_tool0": 4x4 ndarray, "joints_deg": list[6]}
  )
  ```
- 具体 UI 与集成要求：
  1. 在 `studio/ui_qt/main_window.py`（或顶部工具栏 / `advanced_dialog.py` 中新增「🧩 视觉插件/课程脚本」紧凑控件区）增加：
     - 下拉选择器：自动扫描 `C:\Robotic\my_examples\*.py`（过滤含 `create_plugin` 的文件），含「关闭插件 (原始画面)」选项；
     - 「🔄 热重载」按钮（修改课程脚本保存后无需重启上位机，用 `importlib` 重新加载）；
     - 插件实时状态栏显示 `status_text`（并在 `CameraWidget` 启用插件时直接渲染 `annotated_rgb`）。
  2. **异常隔离（安全第一）**：`plugin.process_frame(...)` 必须包在 `try/except` 中，若教学脚本某帧抛异常，仅在状态栏显示错误并自动回退原始 RGB 画面，**绝对不能卡死或崩溃 Qt 主线程与机械臂心跳**。
  3. **只读保护**：插件接口默认只读取 `rgb / depth_m / intr / robot_state`，不直接发串口运动指令；若插件包含 `capture_sample(T_base_link6, joints_deg)` 方法（如 `02c_hand_eye_calibration.py`），可在插件栏旁提供一个便捷的「📷 插件采样」按钮。

### 任务 2：修复 `studio/calibration/hand_eye.py` 在 OpenCV 5.1.0 下的 ChArUco 崩溃 Bug
当前 `msdk` 环境安装的是 `opencv-python 5.1.0`，实测 `cv2.aruco.CharucoDetector.detectBoard(gray)` 返回的 `ch_corners` 形状为 `(N, 2)`、`ch_ids` 形状为 `(N,)`。
- 请检查 `C:\Robotic\studio\calibration\hand_eye.py` 第 249 行 `cv2.aruco.drawDetectedCornersCharuco(vis, ch_corners, ch_ids, (0, 255, 180))`：在 OpenCV 5.1.0 下会因 `.total()` 不相等抛出 C++ AssertionError 崩溃！
- 请改为兼容 OpenCV 4.x / 5.x 的绘制方式（直接遍历 `ch_corners.reshape(-1, 2)` 与 `ch_ids.reshape(-1)` 用 `cv2.circle` + `cv2.putText` 绘制角点及 ID，或安全 reshape 后绘制）。

### 任务 3：打通 D405 真实出厂畸变系数 `coeffs`（不再写死全 0）
1. 在 `C:\Robotic\studio\drivers\realsense_d405.py` 的 `CameraIntrinsics` dataclass 中新增可选字段 `coeffs: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)`，并在读取 RealSense `color_stream.get_intrinsics()` 时把 `tuple(float(c) for c in rs_intr.coeffs)` 真实填进去。
2. 在 `C:\Robotic\studio\calibration\hand_eye.py` 的 `detect_board_pose()` 中，把第 238 行的 `dist = np.zeros(5, dtype=np.float64)` 改为读取 `np.asarray(getattr(intr, "coeffs", (0,0,0,0,0)), dtype=np.float64)`。

### 任务 4：增强上位机手眼标定面板（对齐第 2 课标准）
1. 将「🖨 生成 A4 ChArUco 板」按钮同步升级为调用 300 DPI 带 100.0 mm 校验标尺的 A4 PDF+PNG 输出（参考 `C:\Robotic\my_examples\generate_calib_boards.py`）；
2. 在 `HandEyeCalibrator.solve()` 中增加 4 算法（`PARK / TSAI / HORAUD / DANIILIDIS`）RMSE 对比日志，并把原始采集样本同步备份到 `C:\Robotic\hardware\calibration\hand_eye_samples.json` 便于复查；
3. 核对并确保上位机传给 `HandEyeCalibrator.add_sample()` 的 `self.latest_link6_T` 确实是 `link6` 位姿（若来源于原厂 SDK `get_pose()` 的 `tool0`，需减掉 URDF 中 `link6 -> tool0` 沿 +Z 的 `0.150 m` 偏置，保证与 `workbench_sim2real.yaml` 的 `T_link6_cam_cv` 严格一致）。

完成后请帮我跑一遍现有单元测试（`studio/tests/`）并新增一条插件加载与 OpenCV 5.1 ChArUco 检测回归测试确认全部通过。
```
