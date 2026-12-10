<#
.SYNOPSIS
    检查本机 zzz CLI、Tailscale 以及远程 Ubuntu 5070 Ti (ZZZ) 联机状态
#>
$ErrorActionPreference = "Continue"

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  Robotic 远程 RTX 5070 Ti (ZZZ) 联机环境体检" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan

# 1. 检查 zzz CLI
$zzzCmd = Get-Command zzz -ErrorAction SilentlyContinue
if ($zzzCmd) {
    Write-Host "[OK] zzz CLI 已全局就绪: $($zzzCmd.Source)" -ForegroundColor Green
} else {
    Write-Host "[ERR] 未找到全局 zzz 命令！请运行：uv tool install -e C:\AGY\zzz-train\cli" -ForegroundColor Red
    exit 1
}

# 2. 检查独立平台目录
if (Test-Path "C:\AGY\zzz-train\server\main.py") {
    Write-Host "[OK] 独立平台源码存在: C:\AGY\zzz-train" -ForegroundColor Green
} else {
    Write-Host "[WARN] 未找到 C:\AGY\zzz-train 目录" -ForegroundColor Yellow
}

# 3. 检查 Tailscale
$tsCmd = Get-Command tailscale -ErrorAction SilentlyContinue
if ($tsCmd) {
    Write-Host "[OK] Tailscale CLI 已安装，正在查看状态..." -ForegroundColor Green
    & tailscale status 2>&1 | Select-Object -First 8
} else {
    Write-Host "[INFO] 本机暂未安装 Tailscale CLI（或未加入 PATH）；跨 Wi-Fi 联机前请按 C:\AGY\zzz-train\USER_GUIDE.md 安装 Tailscale。" -ForegroundColor Yellow
}

# 4. 检查 zzz 登录配置与服务端连通性
Write-Host "`n--- 尝试查询 ZZZ 服务端状态 (zzz status) ---" -ForegroundColor Cyan
& zzz status 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "`n[提示] 尚未配置或 ZZZ 服务端未开机。连接好 Tailscale 后执行：" -ForegroundColor Yellow
    Write-Host "       zzz config --url http://<ZZZ的Tailscale_IP>:8765 --token <API_TOKEN>" -ForegroundColor White
}
