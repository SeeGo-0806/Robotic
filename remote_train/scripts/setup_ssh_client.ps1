<#
.SYNOPSIS
    配置本机 Windows 笔记本的 SSH Ed25519 密钥与 ~/.ssh/config 别名 (zzz-5070ti)
.DESCRIPTION
    支持两种跨网模式：
      1) gullix-tcp (默认，推荐): 通过 Gullix「服务共享」把 Ubuntu 的 22 端口映射到本机 127.0.0.1:2222
      2) tun / tailscale        : 通过 Gullix TUN 或 Tailscale 虚拟 IP 直连 22 端口

    安全与防错特性：
      - 仅生成专用 Ed25519 密钥 (~/.ssh/id_ed25519_zzz5070)，绝不覆盖已有密钥，绝不写入 Git 仓库；
      - 使用无 BOM UTF-8 写入 ~/.ssh/config（规避 PowerShell 5.1 BOM 导致 OpenSSH 解析失败）；
      - 使用托管区块标记，反复运行只更新 zzz-5070ti 配置，不破坏其他 SSH Host；
      - 使用 HostKeyAlias + StrictHostKeyChecking=accept-new，避免本机回环端口冲突且防范中间人攻击。
.EXAMPLE
    # Gullix 服务共享模式（Ubuntu 22 -> 本机 127.0.0.1:2222），并同时开启 8765 SSH 备用转发
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\setup_ssh_client.ps1 -RemoteUser your_ubuntu_user -WithZzzTunnel

    # Tailscale / Gullix TUN 虚拟 IP 模式
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\setup_ssh_client.ps1 -Mode tailscale -RemoteHost 100.x.y.z -RemoteUser your_ubuntu_user
#>
param(
    [ValidateSet("gullix-tcp", "tun", "tailscale")]
    [string]$Mode = "gullix-tcp",

    [string]$RemoteHost = "",
    [int]$Port = 0,
    [string]$RemoteUser = "ubuntu",
    [string]$HostAlias = "zzz-5070ti",
    [string]$KeyName = "id_ed25519_zzz5070",
    [switch]$WithZzzTunnel,
    [switch]$PushKey
)

$ErrorActionPreference = "Stop"

# 1. 解析模式默认主机与端口 + 参数白名单防注入
if ($Mode -eq "gullix-tcp") {
    if (-not $RemoteHost) { $RemoteHost = "127.0.0.1" }
    if ($Port -le 0)      { $Port = 2222 }
} else {
    if (-not $RemoteHost) {
        throw "在 -Mode $Mode 下必须通过 -RemoteHost 指定 Ubuntu 的虚拟 IP（例如 100.x.y.z）。"
    }
    if ($Port -le 0)      { $Port = 22 }
}

foreach ($pair in @(
    @{ Name = "HostAlias";  Val = $HostAlias;  Pat = '^[A-Za-z0-9._-]+$' },
    @{ Name = "RemoteHost"; Val = $RemoteHost; Pat = '^[A-Za-z0-9.:-]+$' },
    @{ Name = "RemoteUser"; Val = $RemoteUser; Pat = '^[A-Za-z0-9._-]+$' },
    @{ Name = "KeyName";    Val = $KeyName;    Pat = '^[A-Za-z0-9._-]+$' }
)) {
    if ($pair.Val -notmatch $pair.Pat) {
        throw "参数 -$($pair.Name) 包含非法字符: $($pair.Val)"
    }
}
if ($Port -lt 1 -or $Port -gt 65535) {
    throw "参数 -Port 必须在 1..65535 之间: $Port"
}

if (-not (Get-Command ssh -ErrorAction SilentlyContinue)) {
    throw "未找到 Windows OpenSSH 客户端 (ssh.exe)。请在 Windows 设置 -> 可选功能 中安装 OpenSSH 客户端。"
}
if (-not (Get-Command ssh-keygen -ErrorAction SilentlyContinue)) {
    throw "未找到 ssh-keygen.exe。"
}

# 2. 创建 ~/.ssh 目录与专用 Ed25519 密钥（幂等，不覆盖）
$sshDir = Join-Path $env:USERPROFILE ".ssh"
if (-not (Test-Path $sshDir)) {
    New-Item -ItemType Directory -Path $sshDir -Force | Out-Null
}

$keyPath = Join-Path $sshDir $KeyName
$pubPath = "$keyPath.pub"

if (-not (Test-Path $keyPath)) {
    Write-Host "[1/3] 正在生成专用 Ed25519 SSH 密钥: $keyPath" -ForegroundColor Cyan
    $comment = "robotic-laptop-to-zzz5070"
    # 注意：PowerShell 5.1 直接传空字符串 "" 给外部程序会被丢弃，改用 Start-Process 显式传空口令
    $proc = Start-Process -FilePath "ssh-keygen" `
        -ArgumentList @("-t", "ed25519", "-a", "64", "-f", "`"$keyPath`"", "-C", "`"$comment`"", "-N", "`"`"") `
        -NoNewWindow -Wait -PassThru
    if ($proc.ExitCode -ne 0 -or -not (Test-Path $pubPath)) {
        throw "ssh-keygen 生成密钥失败 (ExitCode=$($proc.ExitCode))"
    }
    Write-Host "[OK]  密钥已生成: $keyPath" -ForegroundColor Green
} else {
    Write-Host "[1/3] 已存在密钥（保留不覆盖）: $keyPath" -ForegroundColor Green
}

$pubKeyContent = (Get-Content -Path $pubPath -Raw -Encoding UTF8).Trim()

# 3. 以无 BOM UTF-8 幂等更新 ~/.ssh/config 托管区块
Write-Host "[2/3] 正在更新 OpenSSH 配置: $sshDir\config (Host $HostAlias)" -ForegroundColor Cyan

$configPath = Join-Path $sshDir "config"
$startMarker = "# >>> ROBOTIC-ZZZ-5070TI-START ($HostAlias) >>>"
$endMarker   = "# <<< ROBOTIC-ZZZ-5070TI-END ($HostAlias) <<<"

# 使用 ~/.ssh/<KeyName> 规避中文 Windows 用户名路径在 OpenSSH / Remote-SSH 下的编码兼容问题
$keyPathCfg = "~/.ssh/$KeyName"
$blockLines = @(
    $startMarker,
    "Host $HostAlias",
    "    HostName $RemoteHost",
    "    Port $Port",
    "    User $RemoteUser",
    "    IdentityFile $keyPathCfg",
    "    IdentitiesOnly yes",
    "    HostKeyAlias $HostAlias",
    "    StrictHostKeyChecking accept-new",
    "    ServerAliveInterval 30",
    "    ServerAliveCountMax 3"
)
if ($WithZzzTunnel) {
    $blockLines += "    LocalForward 127.0.0.1:8765 127.0.0.1:8765"
}
$blockLines += $endMarker
$managedBlock = ($blockLines -join "`n")

$existing = ""
if (Test-Path $configPath) {
    $existing = [System.IO.File]::ReadAllText($configPath, [System.Text.Encoding]::UTF8)
    $existing = $existing -replace "`r`n", "`n"
}

$pattern = "(?s)$([regex]::Escape($startMarker)).*?$([regex]::Escape($endMarker))"
if ($existing -match $pattern) {
    $updated = [regex]::Replace($existing, $pattern, $managedBlock)
} elseif ([string]::IsNullOrWhiteSpace($existing)) {
    $updated = $managedBlock + "`n"
} else {
    $updated = $existing.TrimEnd("`n") + "`n`n" + $managedBlock + "`n"
}

$utf8NoBom = New-Object System.Text.UTF8Encoding($false)
[System.IO.File]::WriteAllText($configPath, $updated, $utf8NoBom)
Write-Host "[OK]  已写入 ~/.ssh/config (Mode=$Mode, Target=${RemoteUser}@${RemoteHost}:${Port})" -ForegroundColor Green

# 4. 可选：推送公钥到 Ubuntu（首次需输入一次 Ubuntu 登录密码；通过 stdin 传输避免 shell 转义问题）
if ($PushKey) {
    Write-Host "[3/3] 正在推送公钥到 $HostAlias（如首次连接，请按提示输入 Ubuntu 用户密码）..." -ForegroundColor Cyan
    $remoteCmd = 'set -euo pipefail; IFS= read -r key; umask 077; mkdir -p "$HOME/.ssh"; touch "$HOME/.ssh/authorized_keys"; grep -Fqx "$key" "$HOME/.ssh/authorized_keys" || printf "%s\n" "$key" >> "$HOME/.ssh/authorized_keys"; echo SSH_PUBKEY_INSTALLED_OK'
    $pubKeyContent | & ssh $HostAlias $remoteCmd
    if ($LASTEXITCODE -ne 0) {
        throw "公钥推送失败，请确认 Gullix/Tailscale 通道已连通、端口 $Port 已映射，且用户名 '$RemoteUser' 正确。"
    }
    Write-Host "[OK]  公钥已授权！现在可直接免密测试: ssh $HostAlias nvidia-smi" -ForegroundColor Green
} else {
    Write-Host "[3/3] 本机 SSH 密钥与配置已就绪！" -ForegroundColor Green
    Write-Host ""
    Write-Host "================ 公钥内容（可发给 Ubuntu 授权免密登录） ================" -ForegroundColor Yellow
    Write-Host $pubKeyContent -ForegroundColor White
    Write-Host "========================================================================" -ForegroundColor Yellow
    Write-Host ""
    Write-Host "方式 A（人就在 Ubuntu 旁边，直接在 Ubuntu 终端执行）:" -ForegroundColor Cyan
    Write-Host "  bash ~/Robotic/remote_train/ubuntu/bootstrap_5070ti.sh --add-pubkey `"$pubKeyContent`"" -ForegroundColor White
    Write-Host ""
    Write-Host "方式 B（Gullix/Tailscale 打通后，在 Windows 一键推送公钥）:" -ForegroundColor Cyan
    Write-Host "  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\setup_ssh_client.ps1 -Mode $Mode -RemoteHost $RemoteHost -Port $Port -RemoteUser $RemoteUser -PushKey" -ForegroundColor White
    Write-Host ""
    Write-Host "连通后测试命令:" -ForegroundColor Cyan
    Write-Host "  ssh $HostAlias nvidia-smi" -ForegroundColor White
}
