# 标定板与视觉标签打印尺寸说明（Alicia-M + Intel RealSense D405）

本目录包含专为 **Intel RealSense D405 近距深度相机（最佳工作距离 7~50 cm）** 定制的 1:1 A4 标定板与单标签文件，所有参数均与 `C:\Robotic\studio\calibration\hand_eye.py` 及第 2 课教学脚本保持 **100% 一致**。

## 1. 文件清单与精确物理尺寸

| 文件 | 用途 | 字典与规格 | 精确物理尺寸 |
| :--- | :--- | :--- | :--- |
| `charuco_a4_5x7_30mm.pdf`（**优先用 PDF 打印**）<br>`charuco_a4_5x7_30mm.png`（300 DPI） | **手眼标定（首选，最高精度）** + 相机内参/畸变验证 | ChArUco `5 × 7` 格<br>`DICT_4X4_50` | 棋盘方格边长：**30.0 mm** (`0.030 m`)<br>内部 ArUco 边长：**22.0 mm** (`0.022 m`)<br>总图案尺寸：**150 mm × 210 mm** |
| `tags_a4_aruco_apriltag_50mm.pdf`<br>`tags_a4_aruco_apriltag_50mm.png` | 单标签 6-DoF 位姿识别（PnP）、ArUco vs AprilTag 对比、工作区定位 | 左列：`DICT_4X4_50`（ID 0 / 1）<br>右列：`DICT_APRILTAG_36h11`（ID 0 / 1） | 黑色外边框边长：**50.0 mm × 50.0 mm** (`0.050 m`)<br>周围保留 `>= 10 mm` 白色留白区（Quiet Zone） |

## 2. 打印操作关键检查清单（决定标定能不能到毫米级！）

1. **优先打印 `.pdf` 文件**（用 Edge / Chrome / Adobe Reader 打开）。
2. **打印缩放必须选「实际大小 / 100% / 无缩放」**，**严禁勾选「适合页面 (Fit to Page)」**！
3. **打完必做——拿直尺量底部 `100.0 mm` 校验标尺**：
   - 若实测为 **99.5 ~ 100.5 mm**：直接可用默认参数 `square_len_m = 0.030`；
   - 若打印机强制缩放成了例如 `96.0 mm`（缩放比 `0.96`）：也不必重打，只需把实测的单个方格边长（如 `28.8 mm` → `0.0288`）作为命令行参数 `--square-mm 28.8 --marker-mm 21.12` 传给脚本即可！
4. **平整度与反光**：
   - 把打印纸**平贴在硬纸板 / 书本封皮 / 亚克力板**上（不要软塌塌卷曲在桌面上，纸面弯曲 2 mm 就会直接引入 2~5 mm 手眼误差）；
   - 使用普通**哑光 A4 复印纸**即可，不要过塑（光面反光会导致 D405 红外/RGB 过曝失焦）。

## 3. 还没打印前的临时替代方案（今天就能先练手！）

如果今天暂时没打印机，你可以直接把 `charuco_a4_5x7_30mm.png` 或 `tags_a4_aruco_apriltag_50mm.png` 传到 **iPad / 平板 / 手机** 上平放桌面全屏显示：
1. 关闭屏幕自动旋转，把屏幕亮度调到中等（避免过曝反光）；
2. **用直尺量一下屏幕上实际显示出来的 1 个黑白方格边长（mm）和 1 个黑标签边长（mm）**；
3. 运行脚本时传入实测尺寸，例如：`python 02b_fiducial_tags_pnp.py --square-mm 18.5 --marker-mm 13.6` 就能立刻跑通全部 PnP 识别和位姿解算！

> 重新生成自定义尺寸命令：`C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\generate_calib_boards.py`
