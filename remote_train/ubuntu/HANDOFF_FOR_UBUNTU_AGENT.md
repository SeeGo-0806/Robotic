# Ubuntu 5070 Ti 端接力执行手册（供 Ubuntu Antigravity 直接阅读执行）

> **交接上下文（来自 Windows 实验室笔记本）**  
> 两台机器跨网段，已通过 **Gullix 服务共享（TCP 映射）** 打通底层通道：
> - Windows 本机已监听 `127.0.0.1:2222` → 映射 Ubuntu `127.0.0.1:22`（SSH）
> - Windows 本机已监听 `127.0.0.1:8765` → 映射 Ubuntu `127.0.0.1:8765`（`zzz-train`）
> - Windows 本机已生成专用 Ed25519 密钥对（私钥仅保存在 Windows `~/.ssh/id_ed25519_zzz5070`，**绝不入库**）并配置好 `~/.ssh/config` 别名 `zzz-5070ti`。
>
> 目前仅差 **Ubuntu 5070 Ti 本机初始化**（启动 SSH、导入下方公钥、配防休眠、建好 RTX 5070 Ti 专用的 CUDA 12.8 Conda 环境）。完成后，Windows 端将通过 SSH 一键把独立平台 `C:\AGY\zzz-train` 同步部署到本机 `~/zzz-train`。

---

## 请 Ubuntu 端按顺序执行以下 4 步

### 步骤 1：确认最新代码与当前用户名
```bash
cd ~/Robotic   # 若克隆在其他路径，切到你的 Robotic 根目录
git pull origin main
whoami
```
*(请记下 `whoami` 输出的用户名，最后需要发回给 Windows 端填入 SSH 配置。)*

### 步骤 2：先跑只读体检，确认 GPU 驱动、Conda 与端口现状
```bash
bash remote_train/ubuntu/bootstrap_5070ti.sh --check-only
```

### 步骤 3：安装 Conda（仅当步骤 2 提示未检测到 Conda 时）并运行一键初始化
如果步骤 2 提示**未检测到 Conda**，先安装纯开源的 Miniforge3：
```bash
curl -fsSL https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh -o /tmp/miniforge.sh
bash /tmp/miniforge.sh -b -p "$HOME/miniforge3"
"$HOME/miniforge3/bin/conda" init bash
rm -f /tmp/miniforge.sh
```

然后执行一键初始化脚本（含：**防休眠 + 安装启动 OpenSSH Server 22 端口 + 导入笔记本免密公钥 + 创建并实测 CUDA 12.8 的 `train5070_yolo` 环境**）：
```bash
bash remote_train/ubuntu/bootstrap_5070ti.sh --with-conda \
  --add-pubkey "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIJjtcfrFr9/MZtuKSsZ90Iwxrl0/sSiBoU+3dICqiUGe robotic-laptop-to-zzz5070"
```
> 安全说明：上方字符串仅为 Windows 笔记本的 **SSH 公钥**（不含私钥、密码或任何 Token），用于写入本机 `~/.ssh/authorized_keys` 实现免密 SSH。  
> 若暂不想立刻安装 `train5070_yolo`（耗时几分钟下载 PyTorch CUDA 12.8），可先去掉 `--with-conda` 运行，先把 SSH 打通，稍后再补跑 `--with-conda`。

### 步骤 4：本机验收并汇报结果给 Windows 端
```bash
systemctl is-active ssh
ss -tlnH '( sport = :22 or sport = :8765 )'
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader
```

请把下面 **4 项验收结果** 反馈给用户（转交 Windows 端继续收尾）：
1. `whoami` 用户名
2. `systemctl is-active ssh` 与 `22` 端口监听结果
3. `train5070_yolo` 的 PyTorch CUDA 12.8 矩阵乘自检输出（如已跑 `--with-conda`）
4. Gullix 本机侧确认已把 `127.0.0.1:22` 和 `127.0.0.1:8765` 发布给 Windows 笔记本

---

## 注意事项（给 Ubuntu Antigravity 的边界约束）
1. **不要**在本机手动重写或复制 `zzz-train`：等上述步骤完成、SSH 连通后，Windows 端会直接执行 `deploy_zzz_via_ssh.ps1 -BindLoopback` 自动把独立平台 `C:\AGY\zzz-train` 干净部署到本机 `~/zzz-train`（仅监听 `127.0.0.1:8765`，零局域网暴露）。
2. **不要**在确认 Windows 端 `ssh zzz-5070ti nvidia-smi` 免密成功之前执行 `--harden-ssh`（虽脚本内置了防自锁校验，仍建议先验证再加固）。
3. **不要**把任何 `.env`、API Token、私钥或数据集权重提交进 `Robotic` Git 仓库。
