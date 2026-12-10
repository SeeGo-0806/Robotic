# 远程 RTX 5070 Ti（Ubuntu 24.04）联机训练桥接指南

本目录是 **`C:\Robotic` 与独立远程训练平台 `C:\AGY\zzz-train` 之间的桥梁**：
- 通用远程调度平台源码保留在 [C:\AGY\zzz-train](file:///C:/AGY/zzz-train/README.md)（独立工程，不受机械臂业务变动影响）；
- 本机通过全局 **`zzz`** CLI 提交任务，无需激活 `msdk` 或 `grasp_train`；
- 机械臂各项目（如目标抓取 YOLO11-Seg、后续 LeRobot / ACT / Diffusion Policy）的远程提交配置、数据集同步脚本与结果拉回脚本统一存放在本目录。

---

## 1. 两端环境对齐规范（防用错环境核心表）

| 所在机器 | 环境名称 | 用途 | 备注 |
| :--- | :--- | :--- | :--- |
| **实验室笔记本 (Windows)** | `msdk` (Conda, Py3.11) | 上位机 V4 / 双臂真机控制 / D405 采图 / ONNX 真机部署 / 教程 | 绝不安装重型训练框架 |
| **实验室笔记本 (Windows)** | `grasp_train` (Conda, Py3.11) | 本机标注 (X-AnyLabeling) / 3060 轻量试训 / 导出 ONNX | 本机 GPU 试跑验证 |
| **实验室笔记本 (Windows)** | `zzz` (全局 `uv tool`) | 跨 Wi-Fi 推送数据集、提交训练、查看日志、拉回结果 | 任意终端直接敲 `zzz` |
| **远程主机 ZZZ (Ubuntu 24.04 + 5070 Ti)** | `train5070_yolo` (Conda, Py3.11) | YOLO11-Seg / 目标检测与实例分割训练（CUDA 12.8 PyTorch） | 专供 `projects/grasp` |
| **远程主机 ZZZ (Ubuntu 24.04 + 5070 Ti)** | `train5070_lerobot` (Conda, Py3.11) | 后续 ACT / Diffusion Policy / VLA 模仿学习训练 | 与 YOLO 依赖完全隔离 |

> **为什么 Ubuntu 5070 Ti 上也要按算法分环境？**  
> YOLO (`ultralytics` + `onnxslim`) 与 LeRobot / VLA (`transformers` + `diffusers` + `lerobot`) 的依赖版本经常冲突。按 `train5070_<算法族>` 命名，在 ZZZ Web 控制台或 `zzz run --env conda:train5070_yolo` 下拉选择，永远不会打架！

---

## 2. Ubuntu 5070 Ti 端一次性初始化命令

1. 按 [C:\AGY\zzz-train\USER_GUIDE.md](file:///C:/AGY/zzz-train/USER_GUIDE.md) 部署 `~/zzz-train` 服务并登录 Tailscale。
2. 在 Ubuntu 24.04 上创建 YOLO 专用环境（RTX 5070 Ti Blackwell 架构务必装 **CUDA 12.8** PyTorch）：

```bash
conda create -n train5070_yolo python=3.11 -y
conda activate train5070_yolo
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
pip install ultralytics onnx onnxslim onnxruntime pyyaml opencv-python tensorboard
python -c "import torch, ultralytics; print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```

---

## 3. 本机一次性配置连接（绝不进 Git）

1. 在终端配置一次 `zzz`（把 IP 和 Token 替换成你的 ZZZ 实际值）：
   ```powershell
   zzz config --url http://100.x.y.z:8765 --token zzz_xxxxxxxx
   ```
2. （可选）复制 `configs/zzz_profiles.example.yaml` 为 `configs/zzz_profiles.local.yaml` 并填入你的参数（`*.local.yaml` 已被 `.gitignore` 自动忽略）。
3. 运行联机自检：
   ```powershell
   powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1
   ```

---

## 4. 一键把抓取训练丢给 5070 Ti 并自动归位部署权重

```powershell
# 1. 仅上传/增量同步划分好的数据集到 5070 Ti
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action push-data -DatasetName 20261210_grasp_v1

# 2. 提交训练任务到 5070 Ti 并实时跟随日志
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action submit -DatasetName 20261210_grasp_v1 -RunName grasp_v1_5070ti

# 3. 训练完成后拉回权重，自动把 .onnx 和 _meta.json 归位到 projects/grasp/03_inference_deploy/models/
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action pull -JobId <JOB_ID> -RunName grasp_v1_5070ti
```
