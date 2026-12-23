# D405 视觉目标抓取端到端项目总框架（从自建数据集到真机实物抓取）

> **硬件平台**：Synria Alicia-M v1.2（`COM9`）+ 腕部 Intel RealSense D405（**已完成手眼标定 `RMSE = 4.03 mm`**）+ 本机 NVIDIA RTX 3060 Laptop（6 GB 显存）  
> **核心技术栈**：`pyrealsense2` + `X-AnyLabeling (SAM)` + `YOLO11-Seg (Ultralytics)` + `ONNX Runtime` + `alicia_m_sdk`（FK/IK/MIT 安全护栏）  
> **项目目标**：从零完成一个**可复现、科学规范的工业级视觉抓取项目**——自己拍数据、科学划分训练/验证/测试集、在 RTX 3060 上训练实例分割模型、结合已标定的 D405 深度与手眼外参，实现桌面 2~4 类小物件的**两段式 Look-Again 精准实物抓取**。

---

## 1. 全景视角：当下主流机器人视觉抓取模型是怎么训练的？

在动手之前，先看懂整个机器人抓取领域的 **3 条主流技术范式**，明确我们为什么选第 1 条作为首个完整项目、以及它和后续第 3~5 课模仿学习的关系：

| 主流范式 | 代表模型 | 数据集长什么样 | 训练机制（核心原理） | 优缺点与定位 |
| :--- | :--- | :--- | :--- | :--- |
| **① 感知模型 + 深度几何 + 手眼标定（本项目选用）** | **YOLO11-Seg** / YOLO11-OBB / RT-DETR | 200~400 张 RGB 照片 + 多边形掩码/旋转框标注 | **监督迁移学习**：在 COCO 预训练权重上微调，联合优化分类损失 + 框回归损失 + 像素分割掩码损失；推理时把掩码内 D405 深度反投影到 `base_link` 算 `(x, y, z, yaw, width)` | **工业界最稳、最透明！** 泛化到桌面任意新位置极强、RTX 3060 5 分钟训完、直接把你刚标好的 `4.03 mm` 手眼外参变现成真机抓取 |
| **② 通用 6-DoF 点云抓取网络** | GraspNet-1Billion / AnyGrasp / Contact-GraspNet | 百万级合成/真机 RGB-D 点云 + 物理力闭合抓取标注 | 3D 点云编码器（PointNet++/MinkowskiNet）直接对每个 3D 点预测抓取质量分、接近方向和张开宽度 | 能抓从未见过的杂乱堆叠物体，但本身不知道语义类别（常需再接 YOLO/SAM 指定抓谁），训练成本极高（通常直接用开源预训练权重） |
| **③ 端到端模仿学习 / VLA（后续第 3~5 课）** | **ACT** / **Diffusion Policy** / $\pi_0$（LeRobot） | 30~100 条人类遥操作演示轨迹（视频 + 关节角序列） | **行为克隆 / 扩散去噪**：输入图像 + 本体状态，直接预测未来 $H$ 步关节动作块（Action Chunk），无需手眼标定与显式 IK | 能学柔性物体、插拔、多步灵巧交互；但容易过拟合到固定背景/位置，排查黑盒感较强 |

### 本项目 5 阶段端到端流水线架构

```mermaid
flowchart LR
    S1["Stage 1: 科学采图\n01_data_collection/scripts/\ncapture_d405_dataset.py\n(高空35cm + 近距14cm + Session分组)"]
    S2["Stage 2: SAM半自动标注\nX-AnyLabeling\n(点选抠出多边形掩码\n导出 YOLO-Seg .txt)"]
    S3["Stage 3: 科学划分与体检\n01_data_collection/scripts/\nprepare_and_split_dataset.py\n(按Session分组分层 Train/Val/Test)"]
    S4["Stage 4: RTX 3060 训练\n02_model_training/scripts/\ntrain_yolo11_seg.py\n(独立CUDA环境 -> best.pt & best.onnx)"]
    S5["Stage 5: 两段式真机抓取\n03_inference_deploy/scripts/\nrun_grasp_pipeline.py\n(高空初定位 -> 14cm精瞄 -> IK顶抓)"]

    S1 --> S2 --> S3 --> S4 --> S5
```

### 仓库目录映射（严格遵循 4 业务线纯英文路径 & 大文件不进 Git 规范）

> 本项目归属于 `C:\Robotic\projects\grasp\`，安全限位由共享底座 `C:\Robotic\hardware\configs\safety_limits.yaml` 统一管理；亦可通过 `C:\Robotic\remote_train\` 无缝提交至远程 Ubuntu RTX 5070 Ti 训练！

| 目录 | 跟踪状态 | 存放内容 |
| :--- | :--- | :--- |
| `projects/grasp/01_data_collection/configs/` | Git 跟踪 | [grasp_dataset_spec.yaml](file:///C:/Robotic/projects/grasp/01_data_collection/configs/grasp_dataset_spec.yaml)（类别表、采样矩阵、划分比例） |
| `projects/grasp/01_data_collection/scripts/` | Git 跟踪 | [capture_d405_dataset.py](file:///C:/Robotic/projects/grasp/01_data_collection/scripts/capture_d405_dataset.py)、[prepare_and_split_dataset.py](file:///C:/Robotic/projects/grasp/01_data_collection/scripts/prepare_and_split_dataset.py) |
| `projects/grasp/01_data_collection/raw/YYYYMMDD_grasp_v1/` | Git 忽略 | 原始 RGB 照片 + 对齐深度 `.npy` + `metadata.csv` + X-AnyLabeling 原始标注 |
| `projects/grasp/01_data_collection/processed/YYYYMMDD_grasp_v1/` | Git 忽略 | 按 Session 划分好的 `images/{train,val,test}`、`labels/{train,val,test}` 和 `dataset.yaml` |
| `projects/grasp/02_model_training/configs/` | Git 跟踪 | [yolo11_seg_rtx3060.yaml](file:///C:/Robotic/projects/grasp/02_model_training/configs/yolo11_seg_rtx3060.yaml)（本机 3060）& [yolo11_seg_rtx5070ti.yaml](file:///C:/Robotic/projects/grasp/02_model_training/configs/yolo11_seg_rtx5070ti.yaml)（远程 5070Ti） |
| `projects/grasp/02_model_training/scripts/` | Git 跟踪 | [train_yolo11_seg.py](file:///C:/Robotic/projects/grasp/02_model_training/scripts/train_yolo11_seg.py)（训练、验证诊断、测试集盲评、导出 ONNX，自动兼容远程 ZZZ） |
| `projects/grasp/02_model_training/checkpoints/` & `logs/` | Git 忽略 | 训练权重 `best.pt`、曲线图 `results.png`、混淆矩阵 `confusion_matrix.png` |
| `projects/grasp/03_inference_deploy/configs/` & `hardware/configs/` | Git 跟踪 | [grasp_deploy_config.yaml](file:///C:/Robotic/projects/grasp/03_inference_deploy/configs/grasp_deploy_config.yaml) + 共享 [safety_limits.yaml](file:///C:/Robotic/hardware/configs/safety_limits.yaml) |
| `projects/grasp/03_inference_deploy/scripts/` | Git 跟踪 | [grasp_pose_estimator.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/grasp_pose_estimator.py)、[run_grasp_pipeline.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py) |
| `projects/grasp/03_inference_deploy/models/` | Git 忽略 | 精选上线部署的 `best.onnx`（供 `msdk` 零冲突高速推理） |

---

## 2. Stage 1：如何科学地自建 D405 数据集（不是越多越好，而是覆盖分布！）

新手做机器人视觉最常见的误区是：**对着桌子原地连拍 500 张几乎一模一样的图**。结果模型背下了那张桌子的固定背景，换个摆放角度或光照就漏检。

### 2.1 多样性采样矩阵（3 类物体，总共只需 **240~320 张高质量图**！）

因为我们选了 **两段式 Look-Again 抓取**（高空扫描 + 近距悬停二次精瞄），采集时必须显式覆盖 **2 档高度 + 多光照 + 多摆放组合**：

| 维度 | 必须覆盖的变化 | 为什么必须覆盖 | 推荐配比 |
| :--- | :--- | :--- | :--- |
| **高度/尺度 (`height_tag`)** | ① `high`：高空扫描位（距桌面 `30~42 cm`）<br>② `low`：近距精瞄位（距桌面 `12~18 cm`） | 如果只拍高空图，机械臂飞到 14 cm 悬停二次精瞄时物体在画面里变大 2.5 倍，模型会直接失灵！ | `high` 占 **55%**，`low` 占 **45%** |
| **姿态与位置** | 物体在工作区前/后/左/右/角落随机摆放，水平角度覆盖 $0^\circ \sim 360^\circ$，细长物（如笔）正放/反放都要有 | 消除镜头边缘透视畸变和固定背景偏置 | 每拍 1 张就挪动位置并随机旋转物体 |
| **场景组合** | ① 单物体独立摆放<br>② 多类物体同框（间隔 `2~5 cm` 甚至轻微紧挨） | 防止模型把两件紧挨着的物体合并成一个错误大掩码 | 单物 **40%**，多物同框 **50%** |
| **纯背景负样本** | **空桌面**、或只放无关杂物（手、电线、标定板）的照片（标注为空 `.txt`） | 极大降低误检率（False Positive），防止机械臂去抓桌垫图案或反光 | 纯背景负样本占 **~10%**（约 25~30 张） |
| **光照与微倾角** | 开台灯/关台灯/自然光；手腕略微倾斜 $\pm 10^\circ$ | 防止换个时间段（上午 vs 晚上）模型掉点 | 分 **6~8 个独立 Session** 采集 |

### 2.2 核心规范：按 `session_id` 分批次采集
把每 30~45 张图（对应一次独立摆桌/光照批次）归为一个 `session_id`（例如 `S01_daylight_single`、`S02_daylight_multi`、`S03_lamp_high`、`S04_lamp_low`、`S05_clutter_evening`、`S06_new_arrangement`）。  
**为什么要打 `session_id`？** 为了在 Stage 3 做**按 Session 分组划分 Train / Val / Test**，从源头杜绝数据泄露！

使用命令：
```powershell
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\01_data_collection\scripts\capture_d405_dataset.py --dataset 20261210_grasp_v1 --session S01_daylight --height high
```
> 脚本内置**帧差防重检测**：如果你没移动物体就连续按空格键，脚本会自动提醒“画面与上一张过于相似”，避免垃圾重复帧混进数据集。

---

## 3. Stage 2：用 X-AnyLabeling（SAM 半自动）高效标注

1. **在独立标注/训练环境中安装**（避免污染 `msdk`）：
   - 也可以直接下载 GitHub Releases 的 `X-AnyLabeling` Windows 绿色版 `.exe`，零依赖双击即用；或在 `grasp_train` 环境里 `pip install x-anylabeling-cpu`（或 GPU 版）。
2. **开启 SAM 半自动抠图**：
   - 打开 `C:\Robotic\01_data_collection\raw\20261210_grasp_v1\images\` 目录；
   - 左侧点「AI Auto-Labeling」→ 选择 `Segment Anything (SAM2-Tiny / MobileSAM)`；
   - 左键点一下物体中心（绿色正点），如需扣除误选背景就右键点一下背景（红色负点），按 `F` 确认生成紧贴边缘的多边形，填类别名（严格与 `grasp_dataset_spec.yaml` 中英文类别名一致，如 `block` / `pen` / `cap`）。
3. **4 条高质量标注红线**：
   - **宁紧勿松**：掩码边缘紧贴物体实体轮廓，**千万不要把桌面上的黑色投影/阴影圈进去**（否则深度计算会掺入桌面高度）；
   - **负样本留空**：纯空桌面图片不要画任何框，直接跳过即可（我们划分脚本会自动为其生成空 `.txt` 标签文件）；
   - **类别名绝对统一**：严格使用纯英文小写（如 `block`, `pen`, `cap`），切勿出现 `Block` / `block ` 空格拼写差异；
   - **导出格式**：`Export -> Export YOLO-Seg Labels`，导出到 `raw\20261210_grasp_v1\labels\`（或保留 X-AnyLabeling 的 `.json`，我们的脚本自动兼容 `.txt` 与 `.json` 两种格式！）。

---

## 4. Stage 3：如何科学使用数据集 & 划分训练集 / 验证集 / 测试集

这是把“随便跑个 Demo”提升为“科学机器学习工程”的分水岭。

### 4.1 三个集合的严格分工（铁律：各司其职，绝不串用！）

| 集合 | 推荐比例 | 做什么用？ | 能不能做数据增强？ | 能不能用来挑超参？ |
| :--- | :---: | :--- | :---: | :---: |
| **训练集 (Train)** | **70%** | 计算梯度、反向传播更新神经网络权重 | **必须做！**（180°旋转、缩放、HSV变色、Mosaic、Copy-Paste） | 不看它做最终定论 |
| **验证集 (Val)** | **15%** | 每个 Epoch 结束后评估 `mAP50-95(M)`，自动保存最佳权重 `best.pt`，用于对比不同超参/模型大小（`n` vs `s`） | **严禁增强！**（保持真实分布） | **可以**（这就是它的使命） |
| **测试集 (Test)** | **15%** | **“期末闭卷考试”**——训练与调参全程封存，只在最终决定上线真机前跑 **1 次**，给出无偏真实泛化成绩 | **严禁增强！** | **严禁反过来根据 Test 调参！** |

### 4.2 头号大忌：随机打乱导致的「数据泄露（Data Leakage）」
- **错误做法**：把所有照片丢进 `train_test_split(..., shuffle=True)`。  
  *后果*：同一次摆拍里只移动了 1 厘米的两张图，一张进 Train、一张进 Val → 验证集 `mAP` 虚高到 `0.99`，但换个桌面光线一上真机就掉到 `0.60`！
- **正确做法（我们脚本已内置）**：**按 `session_id` 分组 + 类别分层（Group-Stratified Split）**！
  - 确保**同一个 Session 的图片只能整体进入 Train、Val 或 Test 中的某一个**；
  - 这样验证集和测试集天然代表**“模型从未见过的新一次摆桌与新光照环境”**，测出来的 `mAP` 才能真实反映上真机的成功率！
  - 同时，脚本会自动跑一套 **数据集健康体检**：检查缺失标签、非法越界坐标、空多边形、各类别实例数量均衡度、`high / low` 两档高度比例。

运行命令：
```powershell
C:\AGY\Miniconda3\envs\msdk\python.exe C:\Robotic\01_data_collection\scripts\prepare_and_split_dataset.py --raw-dir C:\Robotic\01_data_collection\raw\20261210_grasp_v1 --out-dir C:\Robotic\01_data_collection\processed\20261210_grasp_v1
```

---

## 5. Stage 4：主流模型怎么训练？（以 YOLO11-Seg 在 RTX 3060 6GB 上为例）

### 5.1 为什么用独立 CUDA Conda 环境？
你的 `msdk` 环境绑定了 `alicia_m_sdk`、`mujoco`、`PySide6` 和 CPU 版 `torch`，非常稳定，不要轻易动它！我们单独建一个干净的训练环境 `grasp_train`（纯英文路径，几分钟搞定）：

```powershell
# 1. 创建独立训练环境（Python 3.11）
C:\AGY\Miniconda3\Scripts\conda.exe create -n grasp_train python=3.11 -y

# 2. 安装 CUDA 版 PyTorch（适配你当前 RTX 3060 驱动 576.83 -> CUDA 12.4）
C:\AGY\Miniconda3\envs\grasp_train\python.exe -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124

# 3. 安装 Ultralytics YOLO11 + ONNX 导出工具
C:\AGY\Miniconda3\envs\grasp_train\python.exe -m pip install ultralytics onnx onnxslim onnxruntime-gpu

# 4. 验证 GPU 识别成功（应输出 True + RTX 3060 Laptop GPU）
C:\AGY\Miniconda3\envs\grasp_train\python.exe -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

### 5.2 主流视觉模型训练的 5 个核心机制（看懂它们就不再是“调包侠”）
1. **迁移学习（Transfer Learning）**：绝不从随机权重从头训！加载官方在 COCO 11 万张图上预训练好的 `yolo11s-seg.pt`（或极速版 `yolo11n-seg.pt`），它的浅层卷积已经学会了边缘、纹理、形状，我们的 300 张图只需要微调中高层特征和分割头就能达到极高精度。
2. **多任务联合损失函数**：
   $$\mathcal{L} = \lambda_{\text{box}}\mathcal{L}_{\text{CIoU}} + \lambda_{\text{seg}}\mathcal{L}_{\text{Mask-BCE}} + \lambda_{\text{cls}}\mathcal{L}_{\text{Cls-BCE}} + \lambda_{\text{dfl}}\mathcal{L}_{\text{DFL}}$$
   模型同时学 3 件事：**它在哪（Box）+ 精确轮廓（Seg Mask）+ 它是谁（Cls）**。
3. **针对桌面抓取量身定制的数据增强**（已写入 [yolo11_seg_rtx3060.yaml](file:///C:/Robotic/02_model_training/configs/yolo11_seg_rtx3060.yaml)）：
   - `degrees: 180.0` + `fliplr: 0.5` + `flipud: 0.5`：**桌面俯拍天然具备 360° 平面旋转不变性**！开启全角度旋转增强相当于把你的训练集凭空放大 10 倍；
   - `hsv_h / hsv_s / hsv_v`：模拟早中晚色温与台灯明暗变化；
   - `scale: 0.5`：同时强化高空 35 cm（小目标）与近距 14 cm（大目标）的多尺度鲁棒性；
   - `mosaic: 1.0`（最后 10 个 Epoch 用 `close_mosaic: 10` 关闭，让模型在干净真实画面上精细收敛！）；
   - `copy_paste: 0.2`：把抠出来的物体掩码随机贴到其他图上，极大幅度增强多物紧邻/轻遮挡时的实例分离能力！
4. **RTX 3060 6GB 显存与收敛调优**：
   - 混合精度训练 `amp: true`（FP16 显存减半、速度翻倍）；
   - `imgsz: 640`, `batch: 8`（`yolo11s-seg` 稳稳占用约 3.5~4.5 GB 显存，绝不 OOM）；
   - 余弦退火学习率 `cos_lr: true` + 早停 `patience: 30`（连续 30 轮验证集不涨自动停，防止过拟合浪费电）。
5. **怎么看懂训练结束后的诊断图表？（`logs/.../results.png`）**：
   - **健康收敛**：`train/seg_loss` 和 `val/seg_loss` 同步平滑下降，最终 `metrics/mAP50(M) >= 0.90`、`metrics/mAP50-95(M) >= 0.70`；
   - **过拟合（Overfitting）**：`train/seg_loss` 一直掉到接近 0，但 `val/seg_loss` 中途开始**掉头往上翘** → 原因通常是数据太少/重复帧太多，对策是补拍 2 个新 Session、调大 `weight_decay` 或换更轻的 `yolo11n-seg`；
   - **欠拟合（Underfitting）**：Train 和 Val 损失都很高下不去 → 检查 `labels/` 标注框是否偏移、类别 ID 映射有没有错位，或把 `epochs` 从 80 加到 120；
   - **看 `confusion_matrix.png`**：如果某两类互相混淆，定向补拍那两类同框的近景图！

运行训练 + 测试集盲评 + 自动导出 ONNX 到部署目录：
```powershell
C:\AGY\Miniconda3\envs\grasp_train\python.exe C:\Robotic\02_model_training\scripts\train_yolo11_seg.py --data C:\Robotic\01_data_collection\processed\20261210_grasp_v1\dataset.yaml --run-name grasp_v1_yolo11s
```

---

## 6. Stage 5：从掩码到真机两段式「Look-Again」实物抓取

### 6.1 掩码 → 基座 3D 抓取姿态 `(x, y, z, yaw, width)` 的 6 步精确数学链
全部封装在 [grasp_pose_estimator.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/grasp_pose_estimator.py)（并在 V6 架构中被默认 6-DoF 预测器 [mask_depth_topdown.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/predictors/mask_depth_topdown.py) 复用）中：
1. **掩码微腐蚀（2~3 px）**：去掉物体最外圈 2 像素的深度边缘飞点（Depth Flying Pixels，双目相机的经典边缘误差）；
2. **D405 对齐深度反投影**：只对掩码内部有效深度像素做针孔反投影，得到相机系 3D 点云 $P_{\text{cam}}$；
3. **手眼外参 + SDK-M 正运动学变换到基座系**：
   $$P_{\text{base}} = T_{\text{base}}^{\text{link6}} \cdot T_{\text{link6}}^{\text{cam}} \cdot P_{\text{cam}}$$
   其中 $T_{\text{link6}}^{\text{cam}}$ 直接读你已标定好的 `workbench_sim2real.yaml`（`4.03 mm` RMSE），$T_{\text{base}}^{\text{link6}} = T_{\text{base}}^{\text{tool0}} \cdot (T_{\text{link6}}^{\text{tool0}})^{-1}$；
4. **剔除桌面点**：过滤掉 $Z < z_{\text{table}} + 3\text{ mm}$ 的残留桌面噪点，只保留物体本体点云；
5. **在 `base_link` 水平 XY 平面做最小外接矩形 (`cv2.minAreaRect`) / 2D PCA**：
   - 质心 `(x, y)` = 抓取水平中心；
   - 顶面高度 `z_top` = 物体点云 90% 分位数高度；
   - 抓取下探高度 `z_grasp` = $\max(z_{\text{table}} + 0.015,\; z_{\text{top}} - \text{grasp\_depth})$（受 `safety_limits.yaml` 的 `grasp_center_z_min_m = 0.015 m` 强硬保护，绝不撞桌！）；
   - 短边长度 `width_mm` = 夹爪实际需要捏合的宽度（若 `> 48 mm` 超出标准夹爪开度，自动拒绝抓取并报警！）；
   - 垂直于长边的短边方向角 `yaw` = 夹爪两指张开方向（直接映射到末端 `J6` 旋转角！）。
6. **把 `grasp_center` 转回 SDK-M 的 `tool0` 目标矩阵**：
   - `workbench_sim2real.yaml` 标明：`grasp_center` 在 `link6` 的 `+0.122 m` Z 处，而原厂 `tool0` 在 `link6` 的 `+0.150 m` Z 处（相差 `28 mm`）！脚本会自动补齐这段偏置，保证真机指尖精准包住物体中心！

### 6.2 两段式 Look-Again 闭环状态机（[run_grasp_pipeline.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/run_grasp_pipeline.py) / [interactive_hover_console.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py)）
1. **高空扫描位（Scan Pose, `~35 cm`）**：D405 拍一帧 → ONNX 推理 `YOLO11-Seg` → 解算目标粗位姿 $(x_1, y_1, z_1, \text{yaw}_1)$；
2. **近距精瞄位（Hover Look-Again, `z_top + 0.14 m`）**：机械臂低速飞到 $(x_1, y_1)$ 正上方 14 cm 处稳住 0.3s → D405 近距再拍一帧 → 重新解算高精度 $(x_2, y_2, z_2, \text{yaw}_2, \text{width}_2)$（手眼旋转误差随距离线性缩小 2.5 倍，精度压至 `< 1.5 mm`！）；
3. **预张开 & 垂直下探抓取**：按 `width_2 + 15 mm` 预张开夹爪并转好 `yaw_2` → 垂直慢速下探到 `z_grasp` → 闭合夹爪 → 垂直抬升至安全高度 → 移至放置区松爪 → 平滑回安全扫描位；
4. **默认 `--dry-run` 安全守则**：不加 `--execute` 只在屏幕打印并可视化所有 3D 抓取位姿与安全检查结果，确认无误后再加 `--execute` 上真机！退出或 `Ctrl+C` 时 `finally` 自动垂直撤离并平滑回零，绝不悬空卸力。

### 6.3 V6 模块化解耦升级（`robot_core` + 可插拔识别 & 6-DoF 预测器）
- **交互控制台**：[interactive_hover_console.py](file:///C:/Robotic/projects/grasp/03_inference_deploy/scripts/interactive_hover_console.py)（一键入口 [07_交互指令视觉悬停_msdk.bat](file:///C:/Robotic/workspaces/launchers/07_%E4%BA%A4%E4%BA%92%E6%8C%87%E4%BB%A4%E8%A7%86%E8%A7%89%E6%82%AC%E5%81%9C_msdk.bat)）已全面迁移至 Layer-1 `robot_core.RobotPlatform`，自动抓取委托底层 `bot.adaptive_grasp()`，支持 `move space` / `move park` / `move o` / `move a` 及慢速手动 `close`（`sg 5~300`，默认 `40`）；
- **可插拔接口与热切换**：视觉识别 (`perception/BasePerceptionModel`) 与 6-DoF 抓取姿态预测 (`predictors/BaseGraspPredictor` + `GraspPose6D`) 已完全解耦，接入规范与指令速查详见 [INTERFACES.md](file:///C:/Robotic/projects/grasp/03_inference_deploy/INTERFACES.md)。

---

## 7. 完整实操落地路线图（按顺序打勾就能做完整个项目！）

- [ ] **Step 0**：选定你桌面上 2~4 个小物件（宽 `10~42 mm`、表面不太透明反光，例如彩色木块/马克笔/瓶盖/小纸盒），把类别名填进 [grasp_dataset_spec.yaml](file:///C:/Robotic/01_data_collection/configs/grasp_dataset_spec.yaml)
- [ ] **Step 1**：运行 `capture_d405_dataset.py` 分 6~8 个 Session 采集 240~320 张图（覆盖 `high` + `low` 两档高度 + ~10% 空桌负样本）
- [ ] **Step 2**：用 `X-AnyLabeling`（开启 SAM）给图片标出紧贴边缘的实例掩码，导出 YOLO-Seg `.txt`
- [ ] **Step 3**：运行 `prepare_and_split_dataset.py` 做按 Session 分组分层划分（70/15/15）+ 数据体检
- [ ] **Step 4**：创建 `grasp_train` CUDA 环境，运行 `train_yolo11_seg.py` 训练模型、看懂 `results.png` 与测试集 `mAP50-95(M)`，自动导出 `best.onnx`
- [ ] **Step 5**：先跑 `run_grasp_pipeline.py --dry-run` 检查算出的 `(x, y, z, yaw, width)` 与直尺实测是否一致，再加 `--execute` 见证真机两段式自动抓起！
- [ ] **Step 6**：将本次数据集版本、测试集 mAP、真机抓取成功率登记到 [experiment_log.md](file:///C:/Robotic/docs/experiment_log.md)！
