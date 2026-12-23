<#
.SYNOPSIS
    通过 SSH 将独立远程训练平台 C:\AGY\zzz-train 干净部署到 Ubuntu 5070 Ti (~/zzz-train)
.DESCRIPTION
    严格遵守 AGENTS.md 架构边界：不把 zzz-train 源码复制进 C:\Robotic 仓库，而是直接从
    C:\AGY\zzz-train 打包干净源码（自动剔除 .venv / storage / .env / __pycache__ / *.db），
    通过 scp 传输至 Ubuntu（规避 PowerShell 5.1 二进制管道损坏），解压并在远端执行
    deploy/install_ubuntu.sh 完成 systemd 开机自启部署。
.EXAMPLE
    # 先干跑检查打包清单与远端命令（不连网、不改远端）
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1 -DryRun

    # Gullix 服务共享 / SSH 隧道模式（推荐，服务端仅监听 127.0.0.1:8765，零局域网暴露）
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1 -BindLoopback

    # Tailscale / Gullix TUN 虚拟网卡直连模式（监听 0.0.0.0:8765）
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\deploy_zzz_via_ssh.ps1
#>
param(
    [string]$HostAlias = "zzz-5070ti",
    [string]$SourceDir = "C:\AGY\zzz-train",
    [string]$RemoteDir = "~/zzz-train",
    [string]$StorageDir = "",
    [string]$NodeName = "",
    [switch]$BindLoopback,
    [switch]$UserService,
    [switch]$SkipInstall,
    [switch]$DryRun
)

$ErrorActionPreference = "Stop"

# 1. 前置校验与参数白名单防注入
if ($HostAlias -notmatch '^[A-Za-z0-9._-]+$') {
    throw "非法的 HostAlias: $HostAlias（仅允许字母、数字、点、下划线与连字符）"
}
if ($RemoteDir -notmatch '^[~/A-Za-z0-9._-]+$') {
    throw "非法的 RemoteDir: $RemoteDir（必须为纯英文无空格路径，如 ~/zzz-train）"
}
if ($StorageDir -and ($StorageDir -notmatch '^[/A-Za-z0-9._-]+$')) {
    throw "非法的 StorageDir: $StorageDir（必须为纯英文无空格绝对路径，如 /data/zzz-train-storage）"
}
if ($NodeName -and ($NodeName -notmatch '^[A-Za-z0-9._-]+$')) {
    throw "非法的 NodeName: $NodeName"
}
if (-not (Test-Path (Join-Path $SourceDir "server\main.py"))) {
    throw "未找到独立的 zzz-train 服务端源码: $SourceDir\server\main.py"
}
if (-not (Test-Path (Join-Path $SourceDir "deploy\install_ubuntu.sh"))) {
    throw "未找到部署脚本: $SourceDir\deploy\install_ubuntu.sh"
}
foreach ($bin in @("tar", "ssh", "scp")) {
    if (-not (Get-Command $bin -ErrorAction SilentlyContinue)) {
        throw "未找到系统工具 '$bin'，请确认 Windows OpenSSH 与 tar 可用。"
    }
}

$tmpTar = Join-Path $env:TEMP ("zzz-train-deploy-" + [guid]::NewGuid().ToString("N").Substring(0, 8) + ".tar.gz")
$remoteTar = "/tmp/zzz-train-deploy.tar.gz"

$tarExcludes = @(
    "--exclude=.venv",
    "--exclude=storage",
    "--exclude=.env",
    "--exclude=.git",
    "--exclude=__pycache__",
    "--exclude=*.pyc",
    "--exclude=*.pyo",
    "--exclude=*.db",
    "--exclude=*.db-wal",
    "--exclude=*.db-shm",
    "--exclude=*.egg-info",
    "--exclude=.pytest_cache"
)

try {
    Write-Host "[1/4] 正在从 $SourceDir 打包干净源码（自动排除 .venv / storage / .env）..." -ForegroundColor Cyan
    $tarArgs = @() + $tarExcludes + @("-czf", $tmpTar, "-C", $SourceDir, ".")
    & tar @tarArgs
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path $tmpTar)) {
        throw "tar 打包失败 (ExitCode=$LASTEXITCODE)"
    }

    $entries = & tar -tzf $tmpTar
    if ($LASTEXITCODE -ne 0) {
        throw "无法校验归档内容"
    }

    # 安全校验：严禁把本机 .env、.venv 或数据库打进包里
    $forbidden = $entries | Where-Object { $_ -match '(^|/)\.env$' -or $_ -match '(^|/)\.venv(/|$)' -or $_ -match '(^|/)storage(/|$)' }
    if ($forbidden) {
        throw "安全拦截：归档中检测到应被排除的文件: $($forbidden -join ', ')"
    }

    $sizeKB = [math]::Round((Get-Item $tmpTar).Length / 1KB, 1)
    Write-Host "[OK]  已生成干净部署包: $tmpTar ($sizeKB KB, 共 $($entries.Count) 个条目)" -ForegroundColor Green

    $installFlags = @()
    if ($BindLoopback) { $installFlags += "--bind-loopback" }
    if ($StorageDir)   { $installFlags += "--storage-dir $StorageDir" }
    if ($NodeName)     { $installFlags += "--node-name $NodeName" }
    if ($UserService)  { $installFlags += "--user-service" }
    $installFlag = if ($installFlags.Count -gt 0) { " " + ($installFlags -join " ") } else { "" }

    if ($DryRun) {
        Write-Host "`n[DRY-RUN] 打包清单预览（前 25 条）:" -ForegroundColor Yellow
        $entries | Select-Object -First 25 | ForEach-Object { Write-Host "  $_" }
        if ($entries.Count -gt 25) {
            Write-Host "  ... (其余 $($entries.Count - 25) 条已省略)"
        }
        Write-Host "`n[DRY-RUN] 计划执行步骤:" -ForegroundColor Yellow
        Write-Host "  1) scp `"$tmpTar`" `"${HostAlias}:${remoteTar}`""
        Write-Host "  2) ssh $HostAlias 解压到 $RemoteDir（保留远端已有 .env 与 storage）并修复 deploy/*.sh LF 换行"
        if (-not $SkipInstall) {
            Write-Host "  3) ssh -t $HostAlias 运行 bash $RemoteDir/deploy/install_ubuntu.sh$installFlag"
        }
        return
    }

    Write-Host "[2/4] 正在通过 SCP 上传部署包到 ${HostAlias}:${remoteTar} ..." -ForegroundColor Cyan
    & scp $tmpTar "${HostAlias}:${remoteTar}"
    if ($LASTEXITCODE -ne 0) {
        throw "SCP 上传失败，请先确认 `ssh $HostAlias echo ok` 可以连通。"
    }
    Write-Host "[OK]  上传完成。" -ForegroundColor Green

    Write-Host "[3/4] 正在远端解压到 $RemoteDir 并规范化脚本换行符..." -ForegroundColor Cyan
    $unpackCmd = "set -euo pipefail; mkdir -p $RemoteDir; tar -xzf $remoteTar -C $RemoteDir; rm -f $remoteTar; sed -i 's/\r$//' $RemoteDir/deploy/*.sh; chmod +x $RemoteDir/deploy/install_ubuntu.sh; echo 'UNPACK_OK'"
    & ssh -n -o BatchMode=yes -o ConnectTimeout=10 $HostAlias $unpackCmd
    if ($LASTEXITCODE -ne 0) {
        throw "远端解压失败。"
    }
    Write-Host "[OK]  源码已同步至 ${HostAlias}:${RemoteDir}" -ForegroundColor Green

    if ($SkipInstall) {
        Write-Host "[4/4] 已指定 -SkipInstall，跳过运行 install_ubuntu.sh。" -ForegroundColor Yellow
        return
    }

    Write-Host "[4/4] 正在远端执行 install_ubuntu.sh$installFlag ..." -ForegroundColor Cyan
    if ($UserService) {
        & ssh -n -o BatchMode=yes -o ConnectTimeout=10 $HostAlias "cd $RemoteDir && ./deploy/install_ubuntu.sh$installFlag"
    } else {
        & ssh -t $HostAlias "cd $RemoteDir && ./deploy/install_ubuntu.sh$installFlag"
    }
    if ($LASTEXITCODE -ne 0) {
        throw "远端 install_ubuntu.sh 执行失败，请查看上方日志。"
    }

    Write-Host ""
    Write-Host "============================================================" -ForegroundColor Green
    Write-Host "  部署完成！下一步请把上方打印的 API Token 配置到本机 zzz CLI:" -ForegroundColor Green
    if ($BindLoopback) {
        Write-Host "  zzz config --url http://127.0.0.1:8765 --token <上方打印的Token>" -ForegroundColor White
    } else {
        Write-Host "  zzz config --url http://<Ubuntu虚拟IP或127.0.0.1>:8765 --token <上方打印的Token>" -ForegroundColor White
    }
    Write-Host "  powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\sync_check.ps1 -TestSsh" -ForegroundColor White
    Write-Host "============================================================" -ForegroundColor Green
}
finally {
    if (Test-Path $tmpTar) {
        Remove-Item -Path $tmpTar -Force -ErrorAction SilentlyContinue
    }
}
