<#
.SYNOPSIS
    检查本机 zzz CLI、跨网通道 (Gullix / Tailscale)、SSH 与远程 Ubuntu 5070 Ti (ZZZ) 全链路状态
.EXAMPLE
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1 -TestSsh
#>
param(
    [string]$HostAlias = "zzz-5070ti",
    [int]$GullixSshPort = 2222,
    [int]$GullixZzzPort = 8765,
    [switch]$TestSsh
)

$ErrorActionPreference = "Continue"

function Get-LocalPortOwner {
    param([int]$TargetPort)
    $c = Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue | Where-Object {
        $_.LocalPort -eq $TargetPort -and ($_.LocalAddress -in @("127.0.0.1", "0.0.0.0", "::1", "::"))
    } | Select-Object -First 1
    if (-not $c) { return $null }
    $p = Get-Process -Id $c.OwningProcess -ErrorAction SilentlyContinue
    return [PSCustomObject]@{
        Pid         = [int]$c.OwningProcess
        ProcessName = if ($p) { $p.ProcessName } else { "PID-$($c.OwningProcess)" }
    }
}

function Test-LocalPort {
    param([string]$TargetHost, [int]$TargetPort, [int]$TimeoutMs = 500)
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $client.BeginConnect($TargetHost, $TargetPort, $null, $null)
        $ok = $iar.AsyncWaitHandle.WaitOne($TimeoutMs, $false)
        if ($ok -and $client.Connected) {
            $client.EndConnect($iar)
            return $true
        }
        return $false
    } catch {
        return $false
    } finally {
        $client.Close()
    }
}

function Test-SshBanner {
    param([int]$TargetPort, [int]$TimeoutMs = 2500)
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $client.BeginConnect("127.0.0.1", $TargetPort, $null, $null)
        if (-not $iar.AsyncWaitHandle.WaitOne($TimeoutMs, $false) -or -not $client.Connected) { return $false }
        $client.EndConnect($iar)
        $client.ReceiveTimeout = $TimeoutMs
        $buf = New-Object byte[] 64
        $n = $client.GetStream().Read($buf, 0, $buf.Length)
        if ($n -le 0) { return $false }
        return ([System.Text.Encoding]::ASCII.GetString($buf, 0, $n) -match '^SSH-2\.0-')
    } catch {
        return $false
    } finally {
        $client.Close()
    }
}

function Test-ZzzHttpHealth {
    param([int]$TargetPort)
    try {
        $r = Invoke-WebRequest -Uri "http://127.0.0.1:$TargetPort/api/health" -TimeoutSec 3 -UseBasicParsing -ErrorAction Stop
        return ($r.StatusCode -eq 200)
    } catch {
        return $false
    }
}

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  Robotic 远程 RTX 5070 Ti (ZZZ) 全链路联机体检" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan

# 1. 检查 zzz CLI 与独立平台目录
$zzzCmd = Get-Command zzz -ErrorAction SilentlyContinue
if ($zzzCmd) {
    Write-Host "[OK]   zzz CLI 已全局就绪: $($zzzCmd.Source)" -ForegroundColor Green
} else {
    Write-Host "[ERR]  未找到全局 zzz 命令！请运行：uv tool install -e C:\AGY\zzz-train\cli" -ForegroundColor Red
    exit 1
}

if (Test-Path "C:\AGY\zzz-train\server\main.py") {
    Write-Host "[OK]   独立平台源码存在: C:\AGY\zzz-train" -ForegroundColor Green
} else {
    Write-Host "[WARN] 未找到 C:\AGY\zzz-train 目录" -ForegroundColor Yellow
}

# 2. 检查跨网通道层：Gullix 与 Tailscale
Write-Host "`n--- [第 1 层] 跨网穿透通道 (Gullix / Tailscale) ---" -ForegroundColor Cyan

$gullixProcs = Get-Process -ErrorAction SilentlyContinue | Where-Object { $_.ProcessName -match 'gullix' }
if ($gullixProcs) {
    $names = ($gullixProcs | Select-Object -ExpandProperty ProcessName -Unique) -join ", "
    Write-Host "[OK]   Gullix 进程运行中: $names" -ForegroundColor Green
} else {
    Write-Host "[INFO] 未检测到运行中的 Gullix 进程（如选用 Gullix，请从 https://2t2t.top/download.html 安装并启动）。" -ForegroundColor Yellow
}

$sshOwner = Get-LocalPortOwner -TargetPort $GullixSshPort
$zzzOwner = Get-LocalPortOwner -TargetPort $GullixZzzPort
$sshPortOpen = ($null -ne $sshOwner) -or (Test-LocalPort -TargetHost "127.0.0.1" -TargetPort $GullixSshPort)
$zzzPortOpen = ($null -ne $zzzOwner) -or (Test-LocalPort -TargetHost "127.0.0.1" -TargetPort $GullixZzzPort)
$hasGhostPort = $false

if ($sshPortOpen) {
    $ownerText = if ($sshOwner) { "$($sshOwner.ProcessName) PID=$($sshOwner.Pid)" } else { "未知进程" }
    if (Test-SshBanner -TargetPort $GullixSshPort) {
        Write-Host "[OK]   本机映射端口 127.0.0.1:$GullixSshPort (SSH 隧道) 真实握手通过 [$ownerText]" -ForegroundColor Green
    } else {
        $hasGhostPort = $true
        Write-Host "[WARN] 本机端口 127.0.0.1:$GullixSshPort 虽在监听 [$ownerText]，但 SSH 握手失败（疑似 Gullix 断线残留占用/假通）！" -ForegroundColor Yellow
    }
} else {
    Write-Host "[INFO] 本机 127.0.0.1:$GullixSshPort 未监听（如走 Gullix 服务共享，请将 Ubuntu:22 映射到此端口）" -ForegroundColor DarkGray
}

if ($zzzPortOpen) {
    $ownerText = if ($zzzOwner) { "$($zzzOwner.ProcessName) PID=$($zzzOwner.Pid)" } else { "未知进程" }
    if (Test-ZzzHttpHealth -TargetPort $GullixZzzPort) {
        Write-Host "[OK]   本机映射端口 127.0.0.1:$GullixZzzPort (zzz-train) /api/health 响应正常 [$ownerText]" -ForegroundColor Green
    } else {
        $hasGhostPort = $true
        Write-Host "[WARN] 本机端口 127.0.0.1:$GullixZzzPort 虽在监听 [$ownerText]，但 /api/health 无响应（疑似 Gullix 断线残留占用/假通）！" -ForegroundColor Yellow
    }
} else {
    Write-Host "[INFO] 本机 127.0.0.1:$GullixZzzPort 未监听（如走 Gullix 服务共享，请将 Ubuntu:8765 映射到此端口）" -ForegroundColor DarkGray
}

if ($hasGhostPort) {
    Write-Host "[提示] 检测到假通/残留端口占用，请运行自动恢复脚本：" -ForegroundColor Yellow
    Write-Host "       powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady" -ForegroundColor White
}

. "$PSScriptRoot\bridge_5070.ps1"
$tailIP = Get-TrainingPeer
if ($tailIP) { Write-Host "[OK]   Tailscale 发现在线节点 $tailIP" -ForegroundColor Green }

# 3. 检查 SSH 层
Write-Host "`n--- [第 2 层] SSH 远程终端 ($HostAlias) ---" -ForegroundColor Cyan

$sshDir = Join-Path $env:USERPROFILE ".ssh"
$keyPath = Join-Path $sshDir "id_ed25519_zzz5070"
$sshCfg = Join-Path $sshDir "config"

if (Test-Path $keyPath) {
    Write-Host "[OK]   专用 Ed25519 密钥已就绪: $keyPath" -ForegroundColor Green
} else {
    Write-Host "[INFO] 尚未生成专用密钥，可运行: remote_train\scripts\setup_ssh_client.ps1" -ForegroundColor Yellow
}

$hasAlias = $false
if ((Test-Path $sshCfg) -and ((Get-Content $sshCfg -Raw -Encoding UTF8) -match "(?m)^Host\s+$([regex]::Escape($HostAlias))\b")) {
    $hasAlias = $true
    Write-Host "[OK]   ~/.ssh/config 已配置别名: $HostAlias" -ForegroundColor Green
} else {
    Write-Host "[INFO] ~/.ssh/config 尚未配置 Host $HostAlias" -ForegroundColor Yellow
}

if ($TestSsh -and $hasAlias) {
    Write-Host "[INFO] 正在测试免密 SSH 连通性与 5070 Ti GPU 状态..." -ForegroundColor Cyan
    $sshArgs = @("-n","-o","BatchMode=yes","-o","StrictHostKeyChecking=yes","-o","ConnectTimeout=8")
    if ($tailIP -and $HostAlias -eq "zzz-5070ti" -and !$sshPortOpen) {
        $sshArgs += @("-p","22","-o","HostName=$tailIP","-o","HostKeyAlias=zzz-5070ti")
    }
    $gpuOut = & ssh @sshArgs $HostAlias "nvidia-smi --query-gpu=name,driver_version,memory.used,memory.total --format=csv,noheader" 2>&1
    if ($LASTEXITCODE -eq 0) {
        Write-Host "[OK]   SSH 免密直连成功！远端 GPU: $gpuOut" -ForegroundColor Green
    } else {
        Write-Host "[WARN] SSH 免密测试未通过: $gpuOut" -ForegroundColor Yellow
        Write-Host "       排查: 1) Gullix/Tailscale 通道是否已连接；2) 公钥是否已写入 Ubuntu ~/.ssh/authorized_keys" -ForegroundColor Yellow
    }
}

# 4. 检查 zzz-train 调度层
Write-Host "`n--- [第 3 层] ZZZ 远程训练服务端 (zzz status) ---" -ForegroundColor Cyan
$zzzOut = & zzz status 2>&1 | ForEach-Object { $_.ToString() }
$zzzExit = $LASTEXITCODE
foreach ($line in $zzzOut) {
    Write-Host "  $line"
}
if ($zzzExit -ne 0) {
    Write-Host "`n[提示] 尚未配置或 ZZZ 服务端未启动。部署并打通通道后执行：" -ForegroundColor Yellow
    Write-Host "       Gullix 映射模式: zzz config --url http://127.0.0.1:8765 --token <API_TOKEN>" -ForegroundColor White
    Write-Host "       Tailscale 请运行 open_5070_console.ps1 建立本机 8765 隧道。" -ForegroundColor White
}
