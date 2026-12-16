<#
.SYNOPSIS
    一键体检 + 打开 Ubuntu RTX 5070 (ZZZ) 训练控制台（换 Wi-Fi 断线自动提示重连）
#>
$ErrorActionPreference = "Continue"

$SyncScript = "C:\Robotic\remote_train\scripts\sync_check.ps1"
$ConsoleUrl = "http://127.0.0.1:8765"

function Try-CheckAndOpen {
    & powershell -NoProfile -ExecutionPolicy Bypass -File $SyncScript -TestSsh
    Write-Host ""
    & zzz status *> $null
    if ($LASTEXITCODE -eq 0) {
        Write-Host ">>> Ubuntu RTX 5070 已在线！当前可用 Conda 环境：" -ForegroundColor Green
        & zzz envs
        Write-Host ""
        Write-Host ">>> 正在打开 Web 控制台: $ConsoleUrl" -ForegroundColor Cyan
        Start-Process $ConsoleUrl
        return $true
    }
    return $false
}

if (-not (Try-CheckAndOpen)) {
    Write-Host "============================================================" -ForegroundColor Yellow
    Write-Host "  当前未能连上 ZZZ-RTX5070（换 Wi-Fi 或电脑休眠唤醒后常见）" -ForegroundColor Yellow
    Write-Host "  请按下面 2 步恢复：" -ForegroundColor Yellow
    Write-Host "    1. 打开桌面 Gullix 客户端 ->「设备」页点击重连 ZZZ#gullix_zzz" -ForegroundColor White
    Write-Host "    2. 在「服务」页确认 127.0.0.1:2222 和 127.0.0.1:8765 已开启" -ForegroundColor White
    Write-Host "  （若校园网/公共 Wi-Fi 频繁断线，可在两端安装 Tailscale 作为自动重连备选）" -ForegroundColor DarkGray
    Write-Host "============================================================" -ForegroundColor Yellow
    $retry = Read-Host "重连好 Gullix 后直接按回车立即重试（输入 n 退出）"
    if ($retry -ne "n" -and $retry -ne "N") {
        Try-CheckAndOpen | Out-Null
    }
}
