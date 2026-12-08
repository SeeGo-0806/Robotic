# 第 2 课：相机内参、视觉标签（ArUco / ChArUco / AprilTag）与眼在手上标定

> **适用平台**：Synria Alicia-M v1.2（`alicia_m_sdk` + `synriard` + `RoboCore`）+ 腕部 Intel RealSense D405（`pyrealsense2`）+ OpenCV 5.1  
> **官方生态对照**：
> - `Synria-Robotics/Alicia-M-SDK`（Python）：负责机械臂串口通信、状态读取、`robot.get_pose()` 正运动学 FK 与 `RoboCore` 运动学解算；
> - `Synria-Robotics/Alicia-M-ROS2`（`alicia_m_calibration`）：官方腕部 D405 眼在手上（Eye-in-Hand）手眼标定与 URDF 外参验证参考链路；
> - 本课将官方 ROS2 标定思路**完整移植为 Windows 纯 Python 教学脚本**，并与你的 [workbench_sim2real.yaml](file:///C:/Robotic/hardware/calibration/workbench_sim2real.yaml) 与 [launch_studio.py](file:///C:/Robotic/launch_studio.py) 无缝衔接。

---

## 0. 先建立一张全局坐标系地图（读懂它，相机标定就懂了 80%）

腕部装上 D405 之后，整个系统共有 **4 个核心坐标系** 串联在一起：

```text
像素平面 (u, v)  ──[相机内参 K + 深度 Z]──▶  相机光学系 cam (+X右, +Y下, +Z前)
                                                        │
                                          [手眼外参 T_link6_cam]  ◀── 本课最终要求解的未知矩阵 X！
                                                        ▼
机械臂基座 base_link  ◀──[SDK-M FK: T_base_link6]──  手腕法兰 link6
                                                        │
                                          [固定结构偏置 +150mm Z]
                                                        ▼
                                                   末端 tool0 (SDK-M get_pose() 默认返回它！)
```

> [!IMPORTANT]
> **Alicia-M-SDK 最容易踩的 150 mm 关键坑（必背！）**  
> 在原厂 `alicia_m_sdk` 中调用 `robot.get_pose()`，底层 `RoboCore` 默认以 `end_link="tool0"` 计算正运动学，返回的是 $T_{\text{base}}^{\text{tool0}}$。  
> 经实测官方 `synriard` 的 `Alicia_M_v1_2_follower.urdf`，`tool0` 位于 `link6` 沿 $+Z$ 轴前方精确 **150.0 mm**（`0.150 m`）：
> $$T_{\text{link6}}^{\text{tool0}} = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0.150 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$
> 而 [workbench_sim2real.yaml](file:///C:/Robotic/hardware/calibration/workbench_sim2real.yaml) 存的是腕部相机相对 **`link6`** 的外参 `T_link6_cam_cv`，因此手眼标定时**必须先做一步换算**：
> $$T_{\text{base}}^{\text{link6}} = T_{\text{base}}^{\text{tool0}} \cdot \left(T_{\text{link6}}^{\text{tool0}}\right)^{-1}$$
> 如果直接拿 `robot.get_pose()` 当 `link6` 去解算并覆盖 `T_link6_cam_cv`，相机外参 Z 方向会直接偏 15 厘米！

---

## 1. 模块 A：相机内参 $K$、畸变与 D405 深度反投影

配套脚本：[02a_d405_intrinsics_depth.py](file:///C:/Robotic/my_examples/02a_d405_intrinsics_depth.py)

### 1.1 什么是内参矩阵 $K$ 和畸变系数？
相机把三维世界 $(X_c, Y_c, Z_c)$ 压扁到二维像素 $(u, v)$，遵循针孔投影模型：

$$\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \frac{1}{Z_c} \underbrace{\begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}}_{K} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix}$$

- $f_x, f_y$：焦距（单位：像素），决定视角宽窄；
- $(c_x, c_y)$：光轴穿过的图像主点（大致在画面正中心附近，如 `640×480` 约 `(320, 240)`）；
- 畸变系数 `coeffs = [k1, k2, p1, p2, k3]`：修正镜头边缘弯曲（径向畸变 `k1, k2, k3` + 切向畸变 `p1, p2`）。

**常见疑问：D405 还需要自己拿棋盘格标内参吗？**  
- **日常 95% 场景不需要重标！** RealSense D405 出厂时每台机器都做过激光级内参标定并烧录在机身 EEPROM 里，通过 `pyrealsense2` 的 `color_stream.get_intrinsics()` 就能直接读出高精度的 `fx, fy, ppx, ppy, coeffs`。
- **只有两种情况才需要重标内参**：相机摔过/镜头松动，或你用单目 PnP 测距发现和实测尺子系统性偏差明显且非打印缩放所致。

### 1.2 为什么必须做 `rs.align(rs.stream.color)`？
D405 的深度是由左右红外双目算出来的，和 RGB 像素并不天然重合（虽然 D405 物理上共用左右高分辨率 RGB 双目传感器，但图像流仍需显式对齐）。加上 `align = rs.align(rs.stream.color)` 后，彩色图 `(u, v)` 和深度图 `[v, u]` 才能 1:1 严格对应，从而直接反投影出三维点：

$$X_c = \frac{(u - c_x) \cdot Z}{f_x}, \quad Y_c = \frac{(v - c_y) \cdot Z}{f_y}, \quad Z_c = Z$$

> **D405 硬件黄金法则**：D405 是近距微距深度相机，**最佳工作距离是 70 mm ~ 500 mm**（深度精度可达亚毫米级，`depth_scale = 0.0001 m`）；超过 50 cm 深度噪点会明显变大，小于 7 cm 深度会变成空洞 `0`。

### 1.3 立刻动手实操（现在就能连 D405 跑！）
先关闭桌面 `RealSense.Viewer.exe` 和 `launch_studio.py`，在 `msdk` 环境下运行：
```powershell
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\02a_d405_intrinsics_depth.py
```
- 观察终端打印的 D405 出厂内参矩阵 $K$、畸变系数 `coeffs` 和 `depth_scale`；
- 用鼠标左键点击左图任意物体，观察 3D 坐标 `(X, Y, Z)` 变化（向右点 `X` 变大、向下点 `Y` 变大、远离镜头 `Z` 变大）；
- 按 `s` 键把你的这台 D405 出厂内参快照保存到 `C:\Robotic\hardware\calibration\d405_intrinsics_snapshot.yaml`。

---

## 2. 模块 B：视觉标签（ArUco / ChArUco / AprilTag）与 6-DoF PnP 位姿估计

配套脚本：[02b_fiducial_tags_pnp.py](file:///C:/Robotic/my_examples/02b_fiducial_tags_pnp.py)  
配套打印文件：[README_calibration_boards.md](file:///C:/Robotic/hardware/calibration/README_calibration_boards.md)

### 2.1 四种常见标定靶标怎么选？

| 类型 | 核心特点 | 优点 | 缺点 | 在我们项目里的用途 |
| :--- | :--- | :--- | :--- | :--- |
| **普通棋盘格** | 纯黑白交错方格 | 角点亚像素精度极高 | 只要缺一个角点整张图就废掉；容易 180° 方向歧义 | 传统单目内参标定 |
| **ArUco**（如 `DICT_4X4_50`） | 单个黑白二维码方块 | 识别极快、自带唯一 ID、能区分上下左右 | 单标签仅 4 个角点，远距离/斜视角姿态容易抖动 | **桌面工作区 / 托盘定位**（`workspace_manager.py` 已采用） |
| **AprilTag**（如 `36h11`） | 麻省理工提出的改进标签 | 抗光照/阴影强、误检率极低、**ROS2 / MoveIt 生态标配** | 单个标签同样仅 4 个角点 | ROS2 教程对齐、物体单标签 6D 定位 |
| **ChArUco**（棋盘格 + ArUco） | 白格内嵌 ArUco 标签 | **集两家之长**：既有棋盘格的 24 个亚像素内角点，又带 ID、**部分出画面仍可高精度解算！** | 需打印整张板子 | **腕部 D405 手眼标定首选！** |

### 2.2 什么是 PnP (`cv2.solvePnP`)？
只要你知道：
1. 标签上每个角点在**标签自身坐标系**里的真实物理 3D 坐标（这就是为什么物理边长 `30.0 mm` / `50.0 mm` 必须精准！）；
2. OpenCV 在图像上检测到的对应 2D 像素坐标；
3. 相机内参 $K$ 与畸变系数 `dist`；

`cv2.solvePnP` 就能反解出旋转向量 `rvec` 和平移向量 `tvec`，拼成 4×4 齐次变换矩阵 $T_{\text{cam}}^{\text{tag}}$——它精确描述了**“标签在相机坐标系里的位置和朝向”**。

### 2.3 工程级防呆绝招：用 D405 深度交叉检验 PnP 尺度！
单目 PnP 最怕打印被缩放（比如 30 mm 格被打印机缩成了 28.5 mm），导致算出的距离全部按比例漂移。  
我们在 `02b_fiducial_tags_pnp.py` 里加了一个自动防呆校验：同时读取 **PnP 算出的距离 $Z_{\text{PnP}}$** 和 **D405 双目实测深度 $Z_{\text{d405}}$**。
- 若 $|Z_{\text{PnP}} - Z_{\text{d405}}| \le 10\text{ mm}$：说明你的物理尺寸参数完全正确 (`[Scale OK]`)；
- 若相差很大（例如 20~30 mm）：立刻提示 `[CHECK PRINT SCALE!]`，用直尺量一下重新传 `--square-mm` 即可！

### 2.4 立刻动手实操
打印前可先把 [charuco_a4_5x7_30mm.png](file:///C:/Robotic/hardware/calibration/charuco_a4_5x7_30mm.png) 或 [tags_a4_aruco_apriltag_50mm.png](file:///C:/Robotic/hardware/calibration/tags_a4_aruco_apriltag_50mm.png) 传到平板/手机上全屏显示，用直尺量一个方格边长后运行：
```powershell
# 打印 100% 实尺寸版后直接用默认参数：
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\02b_fiducial_tags_pnp.py

# 如果用平板/手机临时显示（假设直尺实测方格=18.5mm，小标签=13.6mm）：
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\02b_fiducial_tags_pnp.py --square-mm 18.5 --marker-mm 13.6
```
试着倾斜、旋转标定板，观察三色坐标轴（红 X / 绿 Y / 蓝 Z）、重投影误差 `reproj`（通常 `< 0.5 px`）以及 `Z_pnp vs Z_d405` 差值！

---

## 3. 模块 C：眼在手上（Eye-in-Hand）手眼标定（$AX = XB$）

配套脚本：[02c_hand_eye_calibration.py](file:///C:/Robotic/my_examples/02c_hand_eye_calibration.py)

### 3.1 眼在手上 vs 眼在手外：一图看懂区别

| 构型 | 相机装在哪 | 标定板放哪 | 要求解的未知外参 $X$ |
| :--- | :--- | :--- | :--- |
| **眼在手上（Eye-in-Hand，我们当前的 D405）** | 固定在机械臂手腕 `link6` 上随机械臂动 | **静止**平放在桌面上不动 | $T_{\text{link6}}^{\text{cam}}$（相机相对手腕法兰） |
| **眼在手外（Eye-to-Hand，未来若加固定顶视相机）** | 固定在外部支架上不动 | 固定在机械臂末端/夹爪上随机械臂动 | $T_{\text{base}}^{\text{cam}}$（相机相对机械臂基座） |

### 3.2 核心数学推导（为什么 5 行公式就能解出来？）
因为标定板静止在桌面上，不管机械臂摆到第 $i$ 个还是第 $j$ 个姿态，通过链式乘法算出来的**标定板在基座系下的位姿**永远是同一个常量 $T_{\text{base}}^{\text{board}}$：

$$T_{\text{base}}^{\text{link6}}(i) \cdot X \cdot T_{\text{cam}}^{\text{board}}(i) = T_{\text{base}}^{\text{link6}}(j) \cdot X \cdot T_{\text{cam}}^{\text{board}}(j)$$

把未知的 $X = T_{\text{link6}}^{\text{cam}}$ 留在一侧整理，就得到机器人学最著名的 **Sylvester / 手眼方程**：

$$\underbrace{\left(T_{\text{base}}^{\text{link6}}(j)^{-1} \cdot T_{\text{base}}^{\text{link6}}(i)\right)}_{A_{ij}} \cdot X = X \cdot \underbrace{\left(T_{\text{cam}}^{\text{board}}(j) \cdot T_{\text{cam}}^{\text{board}}(i)^{-1}\right)}_{B_{ij}}$$

- $A_{ij}$：机械臂手腕从姿态 $i$ 到姿态 $j$ 的相对运动（由 **`alicia_m_sdk` 的 `robot.get_pose()` + 150 mm 换算** 得到）；
- $B_{ij}$：相机视角下看到的标定板相对运动（由 **D405 + ChArUco `solvePnP`** 得到）；
- 调用 `cv2.calibrateHandEye(R_gripper2base, t_gripper2base, R_target2cam, t_target2cam, method=...)` 即可一次性求出 $X = T_{\text{link6}}^{\text{cam}}$！

### 3.3 决定标定成败的 4 条黄金采样纪律
1. **必须有明显的旋转多样性（最重要！）**：如果你只让手腕前后左右平移、不改变手腕的俯仰/偏航/滚转角度，方程 $AX=XB$ 在数学上是**退化无解**的！每组姿态之间建议绕至少 2 个不同轴转动 **15°~35°**（俯视、左斜看、右斜看、前倾看、后仰看 + 旋转 J6 手腕自转）。
2. **标定板全程绝对不能移动**：哪怕手肘不小心碰歪了 2 mm，整批样本都要重采。建议用美纹纸胶带把硬板四角贴稳在桌面上。
3. **保持在 D405 最佳清晰距离（20~40 cm）**：让标定板尽量占满画面 35%~65%，且画面清晰无拖影（每次摆好姿势停稳 0.5 秒后再按空格键）。
4. **看 RMSE 验收精度**（我们脚本已内置 4 算法横向对比 `PARK / TSAI / HORAUD / DANIILIDIS`）：
   - `RMSE <= 2.5 mm`：**优秀**（毫米级，放心 `--save` 写回 [workbench_sim2real.yaml](file:///C:/Robotic/hardware/calibration/workbench_sim2real.yaml)）；
   - `2.5 ~ 5.0 mm`：**良好**（常规抓取可用，可多采几组大转角样本进一步压低）；
   - `> 5.0 mm`：**需排查**（检查板子是否平整、100 mm 打印尺是否准确、是否存在某 1 组手抖脏样本）。

### 3.4 立刻动手实操
1. **现在就能先跑离线仿真体验完整 4 算法对比表**：
```powershell
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\02c_hand_eye_calibration.py --simulate
```
2. **打印好 ChArUco 标定板后，连真机 COM9 + D405 正式标定**（脚本为严格只读模式，绝不发运动指令）：
```powershell
# 先不加 --save 试跑看 RMSE，确认 <= 2.5 mm 后再加 --save 写回 workbench_sim2real.yaml
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\02c_hand_eye_calibration.py --port COM9 --save
```
3. **如果已采集过样本（保存在 `hand_eye_samples.json`），可随时离线重算对比**：
```powershell
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\my_examples\02c_hand_eye_calibration.py --from-json C:\Robotic\hardware\calibration\hand_eye_samples.json
```

---

## 4. 下一步预告：与上位机合体 & 视觉闭环
等你完成标定板打印并把 `workbench_sim2real.yaml` 的 `wrist_camera.calibrated` 变成 `true`（RMSE 达到毫米级），并且用 [prompt_studio_lesson_plugin.md](file:///C:/Robotic/docs/prompt_studio_lesson_plugin.md) 给 `launch_studio.py` 加上**外部课程插件挂载口**后：
- 你在 `my_examples/` 写的所有 `02a / 02b / 02c` 都能直接挂载到上位机画面里实时显示，不再抢串口和 D405；
- 下一步（第 2.5 课）我们再把 `T_base_link6 @ T_link6_cam @ T_cam_tag` 接上原厂 SDK-M 的 `set_pose()` IK 和轨迹规划，实现「眼睛看见标签 → 机械臂平滑飞到标签正上方精准悬停」！
