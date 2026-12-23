<#
.SYNOPSIS
    一键体检 + 打开 Ubuntu RTX 5070 (ZZZ) 训练控制台（换 Wi-Fi 断线自动提示重连）
#>
param([switch]$ConnectOnly)
$ErrorActionPreference = "Continue"

. "$PSScriptRoot\bridge_5070.ps1"
$SyncScript = "$PSScriptRoot\sync_check.ps1"
$RecoverScript = "C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1"
$ConsoleUrl = "http://127.0.0.1:8765"

if ($ConnectOnly) {
    $ErrorActionPreference = "Stop"
    Connect-TrainingBridge
    & zzz status
    exit $LASTEXITCODE
}

function Try-CheckAndOpen {
    try { Connect-TrainingBridge }
    catch { Write-Host "[WARN] $($_.Exception.Message)" -ForegroundColor Yellow; return $false }
    & powershell -NoProfile -ExecutionPolicy Bypass -File $SyncScript -TestSsh | Out-Host
    Write-Host ""
    & zzz status *> $null
    if ($LASTEXITCODE -eq 0) {
        Write-Host ">>> Ubuntu RTX 5070 已在线！当前可用 Conda 环境：" -ForegroundColor Green
        & zzz envs | Out-Host
        Write-Host ""
        Write-Host ">>> 正在打开 Web 控制台: $ConsoleUrl" -ForegroundColor Cyan
        Start-Process $ConsoleUrl
        return $true
    }
    return $false
}

if (-not (Try-CheckAndOpen)) {
    Write-Host "============================================================" -ForegroundColor Yellow
    Write-Host "  当前未能连上 ZZZ-RTX5070（检查 Tailscale 登录、Gullix 映射或端口残留）" -ForegroundColor Yellow
    Write-Host "  请选择恢复方式：" -ForegroundColor Yellow
    Write-Host "    [1] 已连接 Tailscale 或恢复 Gullix，立即重试 (直接回车)" -ForegroundColor White
    Write-Host "    [2] 自动清理 Gullix 残留核心占用 (-RestartGullix) 并等待双端口恢复" -ForegroundColor White
    Write-Host "    [3] SSH(2222) 已通但 8765 未开，启用 SSH 备用 8765 转发 (-SshFallback8765)" -ForegroundColor White
    Write-Host "    [n] 退出" -ForegroundColor DarkGray
    Write-Host "============================================================" -ForegroundColor Yellow
    $choice = Read-Host "请输入选项 (1/2/3/n，默认 1)"
    if ($choice -eq "2") {
        & powershell -NoProfile -ExecutionPolicy Bypass -File $RecoverScript -RestartGullix -WaitReady
        Try-CheckAndOpen | Out-Null
    } elseif ($choice -eq "3") {
        & powershell -NoProfile -ExecutionPolicy Bypass -File $RecoverScript -SshFallback8765
        Try-CheckAndOpen | Out-Null
    } elseif ($choice -ne "n" -and $choice -ne "N") {
        Try-CheckAndOpen | Out-Null
    }
}
