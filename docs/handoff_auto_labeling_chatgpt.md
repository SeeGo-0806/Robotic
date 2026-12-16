# 项目交接文档（给 ChatGPT：协助完成 D405 抓取数据集自动实例分割标注）

> **一句话目的**：我正在做一个 **机械臂视觉目标定位与自动抓取项目**（Synria Alicia-M 六轴臂 + 腕部 Intel RealSense D405 深度相机，已完成 `4.03 mm` 手眼标定）。目前已经采集好了 **280 张 D405 桌面 RGB+深度图**，希望你帮我设计并实现一套**自动标注方案（输出实例分割多边形掩码）**，把 280 张图批量自动标好，然后我只需在 `X-AnyLabeling` 里快速抽检微调即可进入后续 `YOLO11-Seg` 训练与真机抓取！

---

## 1. 我的定位与抓取技术路线（为什么要标「紧贴轮廓的多边形掩码」？）

1. **视觉模型**：训练 **YOLO11-Seg（实例分割）** 模型，识别桌面上的 2~4 类小物件，输出每个物体的**像素级多边形掩码（Polygon Mask）**。
2. **3D 定位与抓取解算**（下游脚本已写好，可直接衔接）：
   - 仅取**物体掩码内部**的 D405 对齐深度像素 → 针孔反投影为相机系 3D 点云 → 乘以已标定好的眼在手上外参 `T_link6_cam_cv`（RMSE `4.03 mm`）和机械臂 FK `T_base_link6` → 得到**基座系下的物体 3D 点云**；
   - 在基座水平 XY 平面用 `minAreaRect` 算出无透视畸变的抓取中心 `(x, y)`、顶面高度 `z_top`、窄边抓取宽度 `width_mm` 和手腕 `J6` 旋转角 `yaw`；
   - 真机执行**两段式 Look-Again 顶抓**：高空（~35 cm）初定位 → 飞到正上方（~14 cm）二次精瞄 → 垂直下探夹取。
3. **因此对标注的核心质量要求**：
   - **必须是实例分割多边形（Polygon）**，不能只画水平矩形框（BBox）；
   - **轮廓宁紧勿松，严禁把桌面黑色投影阴影圈进去**（阴影像素对应桌面高度，会拉偏 3D 抓取高度与宽度）；
   - 空桌面背景图保持空标签（作为负样本降误报）。

---

## 2. 当前数据与软硬件环境（全部已核实）

- **操作系统与 GPU**：Windows + **NVIDIA RTX 3060 Laptop（6 GB 显存）**（CUDA 12.4 可用；另有远程 Ubuntu RTX 5070 Ti 可按需使用）。
- **允许使用的 Python 环境（严格环境隔离）**：
  - 自动标注与训练专用环境：**`grasp_train`**（`C:\AGY\Miniconda3\envs\grasp_train\python.exe`）
  - 已装核心包：Python 3.11、`torch 2.6.0+cu124`（`cuda=True`）、`ultralytics 8.4.231`、`onnxruntime 1.32.0`、`x-anylabeling-cvhub 4.3.4`、`opencv`、`scipy`、`shapely`。
  - **重要禁忌**：绝不要往真机控制环境 `msdk` 安装任何标注/训练依赖；所有路径保持纯英文无空格。
- **数据集目录**：`C:\Robotic\projects\grasp\01_data_collection\raw\20261210_grasp_v1\`
  - `images/`：**280 张** `640×480` RGB PNG 图片（`high` 高空视角 170 张 + `low` 近距视角 110 张）
  - `depth_npy/`：**280 份**与 RGB 严格像素对齐的 `480×640` `float16` 深度图（单位：米，可作为辅助信息帮助自动分割去除桌面背景！）
  - `metadata.csv`：已按时间断点划为 7 个无泄露 Session（`S01_t1429` ~ `S07_t1541`）
  - `classes.txt`：当前类别表为 `block`, `pen`, `cap`, `stone`（*(注：我会在对话里补充实际拍摄物件的具体外观描述/参考图)*）
  - `labels/`：标注输出目录（目前仅 1 个空模板 `.json`）

---

## 3. 下游脚本严格兼容的标注输出格式（二选一，强烈推荐方案 A）

我的 Stage 3 划分与体检脚本（`C:\Robotic\projects\grasp\01_data_collection\scripts\prepare_and_split_dataset.py`）原生兼容以下两种格式：

### 方案 A（强烈推荐）：输出 X-AnyLabeling `.json` 到 `labels/<同图名>.json`
优点：自动标完后，我可以直接双击 `06_启动XAnyLabeling标注_grasp_train.bat` 可视化逐张抽检、拖拽微调错误边缘！
标准结构示例：
```json
{
  "version": "4.3.4",
  "flags": {},
  "checked": false,
  "shapes": [
    {
      "label": "block",
      "points": [[x1, y1], [x2, y2], [x3, y3], "..."],
      "group_id": null,
      "description": "",
      "shape_type": "polygon",
      "flags": {}
    }
  ],
  "imagePath": "..\\images\\S01_daylight_high_0001_20261210_142902.png",
  "imageData": null,
  "imageHeight": 480,
  "imageWidth": 640,
  "tags": []
}
```
> 约束：`label` 必须与 `classes.txt` 严格一致；每个多边形至少 3 个像素坐标点（建议做轻度 `cv2.approxPolyDP` 简化到 15~40 个顶点，方便人工微调）；无目标的空背景图输出 `"shapes": []`。

### 方案 B：直接输出标准 YOLO-Seg `.txt` 到 `labels/<同图名>.txt`
- 每行：`class_id x1 y1 x2 y2 ...`（坐标归一化到 `[0, 1]`，`class_id` 对应 `classes.txt` 行号 `0..N-1`）。

---

## 4. 请 ChatGPT 帮我做的事

1. 基于我的 **RTX 3060 6GB + `grasp_train`（Python 3.11 + CUDA 12.4）**，给我推荐并实现一套**高准确率、显存可控的自动实例分割标注方案**（例如：`Grounded-SAM2` / `Florence-2 + SAM2` / `YOLO-World + SAM` / X-AnyLabeling 批量自动标注，或结合我已有的 `depth_npy` 深度去桌面辅助分割）；
2. 生成可直接运行的批量自动标注脚本，把 280 张图自动标好输出为 **方案 A 的 `labels/*.json`**（最好同时输出低置信度/异常帧清单，方便我只人工复核少数疑难图，省下 90% 标注时间！）。
