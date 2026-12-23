# 远程 RTX 5070（Ubuntu 24.04 · `ZZZ-RTX5070`）联机训练桥接指南

本目录是 **`C:\Robotic` 与独立远程训练平台 `C:\AGY\zzz-train` 之间的桥梁**：
- 通用远程调度平台源码保留在 [C:\AGY\zzz-train](file:///C:/AGY/zzz-train/README.md)（独立工程，不复制进 `C:\Robotic`）；
- 本机通过全局 **`zzz`** CLI 与统一脚本提交任务，无需激活 `msdk` 或 `grasp_train`；
- 已有可用映射时直接复用。建立新连接时优先用 **Tailscale + OpenSSH**，保留 Gullix 备用。

---

## 0. 已验收上线的节点规格与三层架构

| 项目 | 当前实测配置 |
| :--- | :--- |
| **远程主机** | Ubuntu 24.04.4 LTS · 用户 `uzz` · 节点名 `ZZZ-RTX5070` |
| **GPU / 驱动** | NVIDIA GeForce **RTX 5070 (12 GB Blackwell)** · CUDA 12.8 (`torch 2.11.0+cu128`) |
| **大容量存储** | `/data/zzz-train-storage`（数据盘 `/data` 约 322 GB 可用） |
| **跨网通道** | SSH 隧道或 Gullix 服务共享：`127.0.0.1:2222 -> Ubuntu 127.0.0.1:22`（SSH）、`127.0.0.1:8765 -> Ubuntu 127.0.0.1:8765`（`zzz-train`） |
| **安全隔离** | `zzz-train` 仅监听 `127.0.0.1:8765`（零局域网暴露）；SSH 使用专用 Ed25519 密钥 `~/.ssh/id_ed25519_zzz5070` 免密登录 |
| **Web 控制台** | `http://127.0.0.1:8765`（Token 存于本机 `configs/zzz_profiles.local.yaml`，不进 Git） |

```mermaid
flowchart LR
    subgraph Win["实验室笔记本 (Windows)"]
        W_BAT["08_打开5070训练控制台_zzz.bat\nrun_remote_task.ps1 / zzz CLI"]
        W_SSH["SSH 客户端 (zzz-5070ti)\nEd25519 免密登录"]
        W_G["Tailscale / Gullix"]
        W_BAT --> W_G
        W_SSH --> W_G
    end

    subgraph Ubu["远程主机 ZZZ-RTX5070 (Ubuntu 24.04 · uzz)"]
        U_G["Tailscale / Gullix"]
        U_SSH["OpenSSH Server\nTailscale IP:22 或本机 22"]
        U_ZZZ["zzz-train 用户级 systemd\n127.0.0.1:8765"]
        U_CONDA["/data/conda_envs/*\ntrain5070_yolo / carm-lerobot / ..."]
        U_G --> U_SSH
        U_G --> U_ZZZ
        U_ZZZ --> U_CONDA
    end

    W_G <-->|"Tailscale 或 Gullix"| U_G
```

---

## 1. 日常最省心用法（懒人速查）

### 首次接入 Tailscale

Windows 安装 [Tailscale](https://tailscale.com/download/windows) 并登录。Ubuntu 使用[官方安装方法](https://tailscale.com/docs/install/linux)，已有客户端可跳过安装。两端加入同一私有网络。

```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up
tailscale ip -4
ss -lnt 'sport = :22'
```

使用现有 OpenSSH 和 Ed25519 密钥。Ubuntu 的 TCP 22 必须允许该 Windows 节点从 Tailscale 访问。若 SSH 只监听回环地址，先在 Ubuntu 本机检查监听配置和访问规则。无需将 22 或 8765 发布到公网。保持 zzz 监听 Ubuntu 的 127.0.0.1:8765。

在 Windows 双击原来的 08 启动器，或只连接而不打开浏览器：

```powershell
powershell -NoProfile -File C:\Robotic\remote_train\scripts\open_5070_console.ps1 -ConnectOnly
ssh zzz-5070ti
zzz status
```

- 自动选择 Tailscale 中在线的 Linux 主机 `uzz-B760M-GAMING-X-WIFI6E-DDR4-GEN5` 或 `ZZZ-RTX5070`。若改名或重名，可在运行入口前设置 `$env:ZZZ_TS_IP` 为 Ubuntu 上 `tailscale ip -4` 的输出。仍严格校验已有 SSH 主机密钥。
- 控制台和训练脚本在启动时检查通道。健康的 8765 直接复用。空闲时先尝试 Tailscale SSH，失败后尝试已映射的 Gullix 2222。Tailscale 隧道同时转发空闲的 2222，保留原有 SSH 别名。已占用且未通过检查的 8765 会阻止连接，需确认原监听程序后处理。
- 换网后隧道若已退出，重新运行连接入口。裸 `zzz` 命令不启动隧道。没有常驻重试或自动重投任务。使用其他测试节点时显式设置 `ZZZ_URL` 可跳过本地端口管理。
- 本地回归测试：`powershell -NoProfile -File C:\Robotic\remote_train\tests\bridge_5070.tests.ps1`。

### ① 换了新 Wi-Fi / 断线端口残留占用一键恢复
- 直接双击 [08_打开5070训练控制台_zzz.bat](file:///C:/Robotic/workspaces/launchers/08_%E6%89%93%E5%BC%805070%E8%AE%AD%E7%BB%83%E6%8E%A7%E5%88%B6%E5%8F%B0_zzz.bat)：
  - 在线时自动做真实协议握手体检（`SSH-2.0` + HTTP `/api/health`）、列出 Ubuntu 全部 Conda 环境并打开 `http://127.0.0.1:8765`；
  - 若遇到 **Gullix 断线后 `2222`/`8765` 端口残留占用（假通或重新开启映射时报端口被占用）**，直接在菜单选 `[2]` 或命令行运行：
    ```powershell
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady
    ```
  - 若 `2222` (SSH) 已真实健康而 `8765` 空闲，也可选 `[3]` 或加 `-SshFallback8765` 立刻通过 SSH 本地转发恢复 `127.0.0.1:8765`（保持 `2222`/`8765` 端口不变）。
- **根因说明**：Gullix 上游 `jetty_nat/Forward.go` 在节点意外断连（`DisConnect` / `ForwardStop`）时，清理协程未关闭 `f.ln` TCP 监听器，导致 `gullix-core` 仍占着旧端口；同时核心重启后会输出 `恢复了 0 条转发规则`，需重启核心释放端口后在 Gullix 界面重连 `ZZZ#gullix_zzz` 并重新开启两条映射。
- 命令行快速查看：
  ```powershell
  zzz status
  zzz envs
  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1 -TestSsh
  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1
  ```

### ② 任意小训练 / 自定义实验一键丢给 5070（也供任意 AI 助手调用）
```powershell
# 示例 1：纯脚本/小实验（跑完自动拉回结果到 runtime_logs/remote_pulls/<Name>）
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\run_remote_task.ps1 `
    -Name "my_exp" -CodeDir "C:\Robotic\..." -Env "conda:train5070_yolo" `
    -Cmd "python train.py --out `$ZZZ_OUTPUT_DIR"

# 示例 2：带数据集增量同步 + 丢后台运行 (-Detach)
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\run_remote_task.ps1 `
    -Name "exp_bg" -CodeDir "C:\Robotic\..." -Env "conda:pytorch-learn" `
    -DatasetName "my_data" -DatasetDir "C:\Robotic\...\processed\my_data" `
    -Cmd "python train.py --data `$ZZZ_DATA_DIR --out `$ZZZ_OUTPUT_DIR" -Detach
```
> 实时跟踪日志时按 `Ctrl+C` **只会退出本地终端观看，不会中断 5070 远端训练**（CLI 返回退出码 `130`；远端训练失败时返回非 0，避免上游脚本误部署）。  
> **数据集上传容错与校验**：`zzz dataset push` 默认采用 `1 MB` 分片（可用 `ZZZ_UPLOAD_CHUNK_KB` 调整，`ZZZ_UPLOAD_RETRIES` 调整重试次数，默认 5 次指数退避重连）；发生超时时先向服务端 `/diff` 复核是否已落盘，支持服务端 `.part` 暂存与分片级断点续传、逐片与整文件 SHA-256 校验、以及推送结束后的全量清单完整性复核。  
> 以后在任何新对话里直接对 AI 说“把这个脚本丢到 5070 跑一下”，AI 读取根目录 [AGENTS.md](../AGENTS.md) 后会自动调用本脚本。

### ③ 机械臂目标抓取 YOLO11-Seg 专用流水线（拉回后自动归位 `.onnx`）
```powershell
# 1. 增量同步数据集到 5070 (/data/zzz-train-storage)
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action push-data -DatasetName 20261210_grasp_v1

# 2. 提交到 5070 训练并跟随日志（仅在成功退出时通过 --deploy-models 拉取 outputs/deploy_models/*.onnx 与 *_meta.json）
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action submit -DatasetName 20261210_grasp_v1 -RunName grasp_v1_5070

# 3. 单独拉回结果至独立 GUID 暂存目录，经单模型与 JSON 校验后安全归位到 projects/grasp/03_inference_deploy/models/
powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\zzz_grasp_workflow.ps1 -Action pull -JobId <JOB_ID> -RunName grasp_v1_5070
```

---

## 2. 两端环境对齐表

| 所在机器 | 环境名称 | 路径 / 工具 | 用途 |
| :--- | :--- | :--- | :--- |
| **Windows 笔记本** | `msdk` | `C:\AGY\Miniconda3\envs\msdk\python.exe` | 上位机 V4 / 双臂真机 / D405 采图 / ONNX 部署 |
| **Windows 笔记本** | `grasp_train` | `C:\AGY\Miniconda3\envs\grasp_train\python.exe` | X-AnyLabeling 标注 / 3060 轻量试训 |
| **Windows 笔记本** | `zzz` | 全局 `zzz` CLI | 跨网推送数据、提交排队、拉回结果 |
| **Ubuntu RTX 5070** | `conda:train5070_yolo` | `/data/conda_envs/train5070_yolo` | YOLO11-Seg / 检测与分割（PyTorch CUDA 12.8） |
| **Ubuntu RTX 5070** | `conda:carm-lerobot` | `/data/conda_envs/carm-lerobot` | LeRobot / 模仿学习实验 |
| **Ubuntu RTX 5070** | `conda:pytorch-learn` | `/data/conda_envs/pytorch-learn` | 通用 PyTorch 深度学习小实验 |
| **Ubuntu RTX 5070** | `conda:roborender310` | `/data/conda_envs/roborender310` | 3D 渲染与仿真相关实验 |

---

## 3. 运维、更新与首次重装参考

- **免密进入 Ubuntu 终端**：`ssh zzz-5070ti`（脚本中非交互调用务必加 `ssh -n`）。
- **Ubuntu 节点一键健康自愈**：
  ```powershell
  ssh -n zzz-5070ti "bash ~/zzz-train/check_5070_node.sh"
  # 重启服务端 / 清理临时分片：
  ssh -n zzz-5070ti "bash ~/zzz-train/check_5070_node.sh --restart-zzz --cleanup-tmp"
  ```
- **更新远端 `zzz-train` 服务端源码**（修改了 `C:\AGY\zzz-train` 后一键同步）：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1 `
      -BindLoopback -StorageDir /data/zzz-train-storage -NodeName ZZZ-RTX5070 -UserService
  ```
- **Ubuntu 端可选加固（有空在 Ubuntu 终端执行一次即可）**：
  - 开机免登录桌面自动常驻 `zzz-train`：`sudo loginctl enable-linger uzz`
  - 禁用 SSH 密码登录（仅允许密钥）：`bash /data/projects/git_USpace/Robotic/remote_train/ubuntu/bootstrap_5070ti.sh --harden-ssh`
- **换机器/重装本机 SSH 别名**：
  ```powershell
  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\setup_ssh_client.ps1 -Mode gullix-tcp -RemoteUser uzz
  ```

---

## 4. 目录清单与安全边界

| 文件 | 作用 | 是否入 Git |
| :--- | :--- | :--- |
| `scripts/run_remote_task.ps1` | 任意小训练/脚本通用一键提交器（支持 `-Detach`/`-DryRun`） | 是 |
| `scripts/zzz_grasp_workflow.ps1` | 目标抓取 YOLO11-Seg 专用流水线 + GUID 隔离暂存 + 校验归位 `.onnx` | 是 |
| `scripts/bridge_5070.ps1` | 控制台、通用任务与抓取流程共用的连接检查和 SSH 转发 | 是 |
| `scripts/recover_gullix_bridge.ps1` | Gullix 断线残留端口（假通）精准诊断、安全重启释放与 SSH 备用 8765 转发 | 是 |
| `scripts/open_5070_console.ps1` | 一键体检 + 弹浏览器控制台 + 断线恢复菜单（配 `08_*.bat`） | 是 |
| `scripts/sync_check.ps1` | Gullix / Tailscale / 真实 SSH & HTTP 握手 / GPU / `zzz` 全链路体检 | 是 |
| `scripts/setup_ssh_client.ps1` | Windows 专用 Ed25519 密钥与 `~/.ssh/config` 托管块配置 | 是 |
| `scripts/deploy_zzz_via_ssh.ps1` | 经 SSH 干净部署 `C:\AGY\zzz-train` 到 Ubuntu（保持仓库隔离） | 是 |
| `ubuntu/bootstrap_5070ti.sh` | Ubuntu 24.04 幂等初始化（防休眠 / SSH 加固 / CUDA 12.8 环境） | 是（强制 LF） |
| `ubuntu/check_5070_node.sh` | Ubuntu 节点健康巡检与 `zzz-train` 自愈脚本 | 是（强制 LF） |
| `configs/zzz_profiles.local.yaml` | 本机真实地址与 API Token | **否**（`.gitignore` 拦截） |
| `~/.ssh/id_ed25519_zzz5070` | 本机 SSH 私钥 | **否** |
