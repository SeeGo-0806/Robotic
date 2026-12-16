# 远程 RTX 5070 Ti（Ubuntu 24.04）联机训练桥接指南（Gullix + SSH + ZZZ）

本目录是 **`C:\Robotic` 与独立远程训练平台 `C:\AGY\zzz-train` 之间的桥梁**：
- 通用远程调度平台源码保留在 [C:\AGY\zzz-train](file:///C:/AGY/zzz-train/README.md)（独立工程，不复制进 `C:\Robotic`）；
- 本机通过全局 **`zzz`** CLI 提交任务，无需激活 `msdk` 或 `grasp_train`；
- 跨网互联采用 **三层解耦架构**，支持 **Gullix（首选）** 与 **Tailscale（备选）** 无缝切换。

---

## 0. 三层联机架构总览

```mermaid
flowchart LR
    subgraph Win["实验室笔记本 (Windows)"]
        W_SSH["SSH 客户端 (zzz-5070ti)\nEd25519 免密登录"]
        W_ZZZ["浏览器 / zzz CLI\nhttp://127.0.0.1:8765"]
        W_G["Gullix 客户端\n(或 Tailscale)"]
        W_SSH --> W_G
        W_ZZZ --> W_G
    end

    subgraph Ubu["远程主机 ZZZ (Ubuntu 24.04 + RTX 5070 Ti)"]
        U_G["Gullix 节点/客户端\n(或 Tailscale)"]
        U_SSH["OpenSSH Server\n127.0.0.1:22"]
        U_ZZZ["zzz-train systemd\n127.0.0.1:8765"]
        U_CONDA["Conda: train5070_yolo\nPyTorch CUDA 12.8 (Blackwell)"]
        U_G --> U_SSH
        U_G --> U_ZZZ
        U_ZZZ --> U_CONDA
    end

    W_G <-->|"QUIC P2P 加密直连 / 灯塔中继\n(跨网段无需公网 IP)"| U_G
```

> **为什么推荐 Gullix「服务共享（TCP 映射）」+ `ZZZ_HOST=127.0.0.1`？**
> 1. 无需配置复杂虚拟网卡（TUN / Wintun）或管理员权限即可秒通；
> 2. Ubuntu 侧 `zzz-train` 只监听 `127.0.0.1:8765`，**零局域网/公网暴露面**，只有双方白名单授权的 Gullix 节点可访问；
> 3. 即使只映射了 SSH 端口，也可加 `-WithZzzTunnel` 通过 SSH 本地转发（`LocalForward 8765`）作为第二条加密备份通道。

---

## 1. 两端环境对齐规范（防用错环境核心表）

| 所在机器 | 环境名称 | 用途 | 备注 |
| :--- | :--- | :--- | :--- |
| **实验室笔记本 (Windows)** | `msdk` (Conda, Py3.11) | 上位机 V4 / 双臂真机控制 / D405 采图 / ONNX 真机部署 / 教程 | 绝不安装重型训练框架 |
| **实验室笔记本 (Windows)** | `grasp_train` (Conda, Py3.11) | 本机标注 (X-AnyLabeling) / 3060 轻量试训 / 导出 ONNX | 本机 GPU 试跑验证 |
| **实验室笔记本 (Windows)** | `zzz` (全局 `uv tool`) | 跨网推送数据集、提交训练、查看日志、拉回结果 | 任意终端直接敲 `zzz` |
| **远程主机 ZZZ (Ubuntu 24.04 + 5070 Ti)** | `train5070_yolo` (Conda, Py3.11) | YOLO11-Seg / 目标检测与实例分割训练（**CUDA 12.8** PyTorch） | 专供 `projects/grasp` |
| **远程主机 ZZZ (Ubuntu 24.04 + 5070 Ti)** | `train5070_lerobot` (Conda, Py3.11) | 后续 ACT / Diffusion Policy / VLA 模仿学习训练 | 与 YOLO 依赖完全隔离 |

---

## 2. 首次联机 4 步实操手册（两台机器跨网段）

### 步骤 1：在 Ubuntu 5070 Ti 上克隆主仓并一键体检/初始化
在 Ubuntu 24.04 终端执行：
```bash
git clone https://github.com/SeeGo-0806/Robotic.git ~/Robotic
cd ~/Robotic

# 1) 先跑只读体检，确认 RTX 5070 Ti 驱动、磁盘与现有环境
bash remote_train/ubuntu/bootstrap_5070ti.sh --check-only

# 2) 一键配置防休眠 + 安装启动 OpenSSH Server + 创建并实测 CUDA 12.8 的 train5070_yolo 环境
bash remote_train/ubuntu/bootstrap_5070ti.sh --with-conda
```
> 若 Ubuntu 尚未安装 Conda，脚本会打印 Miniforge 一键安装命令；装完重新打开终端后再执行 `--with-conda`。

### 步骤 2：打通跨网通道（Gullix 首选 / Tailscale 备选）

#### 方案 A：Gullix 服务共享模式（推荐）
1. 在 [Gullix 官网下载页](https://2t2t.top/download.html)（或 [GitHub Releases](https://github.com/Gullord/Gullix/releases/latest)）注册账号并获取激活 Key：
   - **Windows 笔记本**：安装 Windows 桌面客户端（或 TUI 安装包）。
   - **Ubuntu 5070 Ti**：下载 Linux `.deb` 安装包：
     - 有桌面环境：`sudo apt install ./Gullix-<ver>-linux-amd64.deb`
     - 无头常驻 / 需 TUN：`sudo apt install ./Gullix-node-<ver>-linux-amd64.deb`
2. 两台设备各自创建身份、导入激活 Key，并完成**双向白名单设备互信**。
3. 在 **Ubuntu 的 Gullix** 中发布两个本机 TCP 服务：
   - 服务 `ssh` → 目标地址 `127.0.0.1:22`
   - 服务 `zzz-train` → 目标地址 `127.0.0.1:8765`
4. 在 **Windows 的 Gullix** 中将这两个远端服务映射到本机回环地址：
   - `ssh` → 本地监听 `127.0.0.1:2222`
   - `zzz-train` → 本地监听 `127.0.0.1:8765`

#### 方案 B：Tailscale 备选（如果校园网严格封禁打洞或想用固定虚拟 IP）
- Ubuntu 端执行：`bash ~/Robotic/remote_train/ubuntu/bootstrap_5070ti.sh --install-tailscale && sudo tailscale up && tailscale ip -4`
- Windows 端安装 Tailscale 并登录同一账号，记下 Ubuntu 的 `100.x.y.z`。

### 步骤 3：配置 Windows SSH 免密登录并验证
在 Windows PowerShell 执行（将 `<你的Ubuntu用户名>` 替换成 Ubuntu 上 `whoami` 的输出）：
```powershell
# Gullix 服务共享模式（默认连接 127.0.0.1:2222；加 -PushKey 自动写入公钥）
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\setup_ssh_client.ps1 `
    -Mode gullix-tcp -RemoteUser <你的Ubuntu用户名> -PushKey

# 若走 Tailscale / Gullix TUN 虚拟 IP 模式：
# powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\setup_ssh_client.ps1 `
#     -Mode tailscale -RemoteHost 100.x.y.z -RemoteUser <你的Ubuntu用户名> -PushKey
```
验证免密 SSH 直连与 5070 Ti 显卡状态：
```powershell
ssh zzz-5070ti nvidia-smi
```
> **安全加固（确认免密登录成功后强烈推荐）**：在 Ubuntu 端执行  
> `bash ~/Robotic/remote_train/ubuntu/bootstrap_5070ti.sh --harden-ssh`  
> （脚本会强制核验 `~/.ssh/authorized_keys` 存在有效公钥并运行 `sshd -t` 后，才会禁用密码登录与 root 登录，防止自锁。）

### 步骤 4：通过 SSH 一键部署独立平台 `zzz-train` 并联机自检
`C:\AGY\zzz-train` 保持独立不进 `Robotic` 仓库，SSH 通了后直接从 Windows 一键部署过去：
```powershell
# 1. 先干跑预览打包清单（确保不含 .venv / storage / .env）
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1 -DryRun

# 2. 正式部署（Gullix 映射模式加 -BindLoopback 仅监听 127.0.0.1:8765，零局域网暴露；Tailscale/TUN 去掉 -BindLoopback）
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1 -BindLoopback

# 3. 把部署输出打印的 API Token 写入本机 zzz CLI
zzz config --url http://127.0.0.1:8765 --token <API_TOKEN>

# 4. 全链路联机体检（通道 + SSH + GPU + zzz status）
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1 -TestSsh
```
浏览器打开 `http://127.0.0.1:8765` 输入 Token，看到绿色「已联机」和 RTX 5070 Ti 卡片即全部打通！

---

## 3. 日常一键把抓取训练丢给 5070 Ti 并自动归位部署权重

```powershell
# 1. 仅上传/增量同步划分好的数据集到 5070 Ti
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action push-data -DatasetName 20261210_grasp_v1

# 2. 提交训练任务到 5070 Ti 并实时跟随日志
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action submit -DatasetName 20261210_grasp_v1 -RunName grasp_v1_5070ti

# 3. 训练完成后拉回权重，自动把 .onnx 和 _meta.json 归位到 projects/grasp/03_inference_deploy/models/
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action pull -JobId <JOB_ID> -RunName grasp_v1_5070ti
```

---

## 4. 目录清单与安全边界

| 文件 | 作用 | 是否入 Git |
| :--- | :--- | :--- |
| `ubuntu/bootstrap_5070ti.sh` | Ubuntu 24.04 幂等体检、防休眠、SSH 加固、CUDA 12.8 环境创建 | 是（强制 LF 换行） |
| `scripts/setup_ssh_client.ps1` | Windows 专用 Ed25519 密钥生成、`~/.ssh/config` 托管块与公钥推送 | 是 |
| `scripts/deploy_zzz_via_ssh.ps1` | 通过 SSH 干净部署 `C:\AGY\zzz-train` 到 Ubuntu（保留架构隔离） | 是 |
| `scripts/sync_check.ps1` | Gullix / Tailscale / SSH / GPU / `zzz` 全链路体检 | 是 |
| `scripts/zzz_grasp_workflow.ps1` | 目标抓取数据集推送、5070 Ti 训练提交、`.onnx` 自动归位 | 是 |
| `configs/zzz_profiles.local.yaml` | 本机真实地址与 Token（本地自建） | **否**（`.gitignore` 拦截） |
| `~/.ssh/id_ed25519_zzz5070` | 本机 SSH 私钥（绝不进任何仓库） | **否** |
3e4407125a19408faa0c4f1e2444a2732dffb5a462b078f46eeefc2f21f267a8
