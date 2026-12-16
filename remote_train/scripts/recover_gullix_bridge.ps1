<#
.SYNOPSIS
    诊断并自动恢复 Gullix 断线后的端口残留占用（假通 / 僵尸监听）与 2222 / 8765 隧道异常
.DESCRIPTION
    根因说明（已从 Gullix-core jetty_nat/Forward.go 源码与 core.log 证实）：
      当与 ZZZ#gullix_zzz 的 QUIC/中继链路意外断开时，Gullix 触发 DisConnect 与 ForwardStop，
      但部分版本中 RunMaster 仍在 f.ln.Accept() 上阻塞，未能及时 Close() 本地 TCP 监听器，导致：
        1) 127.0.0.1:2222 或 127.0.0.1:8765 仍由 gullix-core 占用（“假通”：TCP 可连但立刻重置/超时）；
        2) 重新连接节点并再次开启转发时，因端口残留占用而绑定失败，必须重启 gullix-core 才能释放。
      此外，gullix-core 重启后不会自动恢复历史转发规则（日志显示“恢复了 0 条转发规则”），
      需在 Gullix 界面重连 ZZZ#gullix_zzz 并重新开启 2222 / 8765 转发（或使用 -SshFallback8765）。

    本脚本保持 2222 / 8765 端口不变，提供：
      - 默认安全诊断：区分 HEALTHY / GHOST_GULLIX / FOREIGN_OCCUPIED / NOT_LISTENING；
      - -RestartGullix：安全结束残留的 gullix-core（并按需重启桌面客户端），确认 2222/8765 彻底释放；
      - -SshFallback8765：当 2222 (SSH) 真实健康而 8765 空闲时，自动拉起备用 SSH 本地转发 127.0.0.1:8765；
      - -WaitReady：轮询真实协议握手（SSH-2.0 banner + HTTP 200 /api/health）直至双端口真正可用。
.EXAMPLE
    # 仅诊断（不杀任何进程）
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1

    # 清理 Gullix 断线残留占用并等待双端口恢复真实可用
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady

    # 2222 已通但 8765 未开时，用 SSH 备用隧道立即恢复 8765
    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -SshFallback8765
#>
param(
    [int]$SshPort = 2222,
    [int]$ZzzPort = 8765,
    [int]$ControlPort = 9000,
    [string]$HostAlias = "zzz-5070ti",
    [switch]$RestartGullix,
    [switch]$SshFallback8765,
    [switch]$WaitReady,
    [int]$WaitSeconds = 90
)

$ErrorActionPreference = "Continue"

function Get-ListenerOwner {
    param([int]$Port)
    $conns = @(Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue | Where-Object {
        $_.LocalPort -eq $Port -and ($_.LocalAddress -in @("127.0.0.1", "0.0.0.0", "::1", "::"))
    })
    if ($conns.Count -eq 0) {
        return $null
    }
    $ownerPid = [int]$conns[0].OwningProcess
    $proc = Get-Process -Id $ownerPid -ErrorAction SilentlyContinue
    $cmdLine = ""
    try {
        $cim = Get-CimInstance Win32_Process -Filter "ProcessId=$ownerPid" -ErrorAction SilentlyContinue
        if ($cim) { $cmdLine = [string]$cim.CommandLine }
    } catch {}
    return [PSCustomObject]@{
        Port        = $Port
        LocalAddr   = $conns[0].LocalAddress
        Pid         = $ownerPid
        ProcessName = if ($proc) { $proc.ProcessName } else { "PID-$ownerPid" }
        CommandLine = $cmdLine
    }
}

function Test-SshBanner {
    param([string]$TargetHost = "127.0.0.1", [int]$Port = 2222, [int]$TimeoutMs = 2500)
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $client.BeginConnect($TargetHost, $Port, $null, $null)
        if (-not $iar.AsyncWaitHandle.WaitOne($TimeoutMs, $false) -or -not $client.Connected) {
            return [PSCustomObject]@{ Ok = $false; Detail = "TCP 连接超时" }
        }
        $client.EndConnect($iar)
        $client.ReceiveTimeout = $TimeoutMs
        $stream = $client.GetStream()
        $buf = New-Object byte[] 96
        $n = $stream.Read($buf, 0, $buf.Length)
        if ($n -le 0) {
            return [PSCustomObject]@{ Ok = $false; Detail = "连接立即被远端关闭 (无 SSH Banner，疑似僵尸监听或远端 sshd 未开)" }
        }
        $banner = [System.Text.Encoding]::ASCII.GetString($buf, 0, $n).Trim()
        if ($banner -match '^SSH-2\.0-') {
            return [PSCustomObject]@{ Ok = $true; Detail = $banner }
        }
        return [PSCustomObject]@{ Ok = $false; Detail = "非 SSH Banner: $banner" }
    } catch {
        return [PSCustomObject]@{ Ok = $false; Detail = $_.Exception.Message }
    } finally {
        $client.Close()
    }
}

function Test-ZzzHealth {
    param([int]$Port = 8765, [int]$TimeoutSec = 3)
    try {
        $resp = Invoke-WebRequest -Uri "http://127.0.0.1:$Port/api/health" -TimeoutSec $TimeoutSec -UseBasicParsing -ErrorAction Stop
        if ($resp.StatusCode -eq 200) {
            return [PSCustomObject]@{ Ok = $true; Detail = "HTTP 200 OK" }
        }
        return [PSCustomObject]@{ Ok = $false; Detail = "HTTP $($resp.StatusCode)" }
    } catch {
        return [PSCustomObject]@{ Ok = $false; Detail = $_.Exception.Message }
    }
}

function Get-PortDiagnosis {
    param([int]$Port, [ValidateSet("ssh", "zzz")][string]$Kind)
    $owner = Get-ListenerOwner -Port $Port
    if ($null -eq $owner) {
        return [PSCustomObject]@{
            Port        = $Port
            Kind        = $Kind
            State       = "NOT_LISTENING"
            Owner       = $null
            ProbeDetail = "端口未监听"
        }
    }

    $probe = if ($Kind -eq "ssh") { Test-SshBanner -Port $Port } else { Test-ZzzHealth -Port $Port }
    if ($probe.Ok) {
        $state = "HEALTHY"
    } elseif ($owner.ProcessName -match '^gullix') {
        $state = "GHOST_GULLIX"
    } else {
        $state = "FOREIGN_OCCUPIED"
    }

    return [PSCustomObject]@{
        Port        = $Port
        Kind        = $Kind
        State       = $state
        Owner       = $owner
        ProbeDetail = $probe.Detail
    }
}

function Show-GullixLogSummary {
    $logPath = Join-Path $env:APPDATA "Gullix\Gullix\Gullix\logs\core.log"
    if (-not (Test-Path -LiteralPath $logPath)) {
        return
    }
    Write-Host "`n--- Gullix 最近关键链路事件 (core.log) ---" -ForegroundColor Cyan
    $lines = Get-Content -LiteralPath $logPath -Encoding UTF8 -Tail 300 -ErrorAction SilentlyContinue |
        Where-Object { $_ -match 'ZZZ#gullix_zzz|ForwardStart|ForwardStop|start forward|核心启动|核心引擎已停止|bind|already in use' } |
        Select-Object -Last 8
    foreach ($line in $lines) {
        try {
            $j = $line | ConvertFrom-Json
            Write-Host "  $($j.ts) [$($j.level)] $($j.msg)" -ForegroundColor DarkGray
        } catch {
            Write-Host "  $($line.Substring(0, [Math]::Min(160, $line.Length)))" -ForegroundColor DarkGray
        }
    }
}

function Show-Diagnosis {
    param($SshDiag, $ZzzDiag)
    foreach ($d in @($SshDiag, $ZzzDiag)) {
        $label = if ($d.Kind -eq "ssh") { "SSH ($($d.Port))" } else { "zzz-train ($($d.Port))" }
        $ownerDesc = if ($d.Owner) { "$($d.Owner.ProcessName) (PID=$($d.Owner.Pid))" } else { "无" }
        switch ($d.State) {
            "HEALTHY" {
                Write-Host "[OK]   $label 真实协议可用 | 进程: $ownerDesc | $($d.ProbeDetail)" -ForegroundColor Green
            }
            "GHOST_GULLIX" {
                Write-Host "[WARN] $label 检测到 Gullix 断线残留占用(假通)！| 进程: $ownerDesc | $($d.ProbeDetail)" -ForegroundColor Yellow
            }
            "FOREIGN_OCCUPIED" {
                Write-Host "[ERR]  $label 被第三方进程占用！| 进程: $ownerDesc | $($d.ProbeDetail)" -ForegroundColor Red
                if ($d.Owner.CommandLine) {
                    Write-Host "       命令行: $($d.Owner.CommandLine)" -ForegroundColor DarkGray
                }
            }
            "NOT_LISTENING" {
                Write-Host "[INFO] $label 未监听（端口空闲，可由 Gullix 绑定）" -ForegroundColor DarkGray
            }
        }
    }
}

function Find-GullixDesktopExe {
    $candidates = @()
    $running = Get-Process -Name "gullix_desktop" -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($running) {
        try {
            $cim = Get-CimInstance Win32_Process -Filter "ProcessId=$($running.Id)" -ErrorAction SilentlyContinue
            if ($cim -and $cim.ExecutablePath) { $candidates += $cim.ExecutablePath }
        } catch {}
    }
    $candidates += @(
        "$env:LOCALAPPDATA\Programs\Gullix\gullix_desktop.exe",
        "C:\Program Files\Gullix\gullix_desktop.exe",
        "C:\Program Files (x86)\Gullix\gullix_desktop.exe"
    )
    foreach ($p in $candidates) {
        if ($p -and (Test-Path -LiteralPath $p)) { return $p }
    }
    return ""
}

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  Gullix 断线残留端口诊断与恢复工具 (2222 / 8765)" -ForegroundColor Cyan
Write-Host "============================================================" -ForegroundColor Cyan

$sshDiag = Get-PortDiagnosis -Port $SshPort -Kind "ssh"
$zzzDiag = Get-PortDiagnosis -Port $ZzzPort -Kind "zzz"
$ctrlOwner = Get-ListenerOwner -Port $ControlPort
if ($ctrlOwner) {
    Write-Host "[INFO] Gullix 控制端口 $ControlPort 占用者: $($ctrlOwner.ProcessName) (PID=$($ctrlOwner.Pid))" -ForegroundColor DarkGray
} else {
    Write-Host "[INFO] Gullix 控制端口 $ControlPort 未监听" -ForegroundColor DarkGray
}
Show-Diagnosis -SshDiag $sshDiag -ZzzDiag $zzzDiag
Show-GullixLogSummary

# 1. 若用户指定 -RestartGullix：仅清理 gullix-core 僵尸进程，安全释放残留的 2222/8765 端口
if ($RestartGullix) {
    Write-Host "`n>>> 正在安全重启 Gullix 核心以释放残留端口占用..." -ForegroundColor Cyan
    $desktopExe = Find-GullixDesktopExe
    $coreProcs = @(Get-Process -Name "gullix-core" -ErrorAction SilentlyContinue)
    if ($coreProcs.Count -gt 0) {
        foreach ($cp in $coreProcs) {
            Write-Host "    停止 gullix-core (PID=$($cp.Id))..." -ForegroundColor Yellow
            Stop-Process -Id $cp.Id -Force -ErrorAction SilentlyContinue
        }
    } else {
        Write-Host "    当前无运行中的 gullix-core 进程。" -ForegroundColor DarkGray
    }

    # 等待 2222 / 8765 释放（最多 10 秒）
    $released = $false
    for ($i = 0; $i -lt 20; $i++) {
        Start-Sleep -Milliseconds 500
        $o2222 = Get-ListenerOwner -Port $SshPort
        $o8765 = Get-ListenerOwner -Port $ZzzPort
        $g2222 = ($null -ne $o2222 -and $o2222.ProcessName -match '^gullix')
        $g8765 = ($null -ne $o8765 -and $o8765.ProcessName -match '^gullix')
        if (-not $g2222 -and -not $g8765) {
            $released = $true
            break
        }
    }
    if ($released) {
        Write-Host "[OK]   Gullix 残留端口已彻底释放。" -ForegroundColor Green
    } else {
        Write-Host "[WARN] 仍有端口尚未释放，请检查是否需要重启 Gullix 桌面客户端。" -ForegroundColor Yellow
    }

    # 若桌面客户端未运行且找到了安装路径，则自动拉起桌面客户端
    $deskRunning = Get-Process -Name "gullix_desktop" -ErrorAction SilentlyContinue
    if (-not $deskRunning -and $desktopExe) {
        Write-Host "    正在启动 Gullix 桌面客户端: $desktopExe" -ForegroundColor Cyan
        Start-Process -FilePath $desktopExe
    } elseif ($deskRunning) {
        Write-Host "[提示] Gullix 桌面客户端已在运行：请在其界面点击启动核心/重连 ZZZ#gullix_zzz，并重新开启 2222 与 8765 映射。" -ForegroundColor Yellow
        Write-Host "       （若桌面端未自动拉起新核心，请彻底关闭再重新打开 Gullix 桌面客户端。）" -ForegroundColor DarkGray
    }

    $sshDiag = Get-PortDiagnosis -Port $SshPort -Kind "ssh"
    $zzzDiag = Get-PortDiagnosis -Port $ZzzPort -Kind "zzz"
}

# 2. 若指定 -SshFallback8765 且 2222 已真实健康、8765 空闲：自动通过 SSH 隧道映射 8765
if ($SshFallback8765) {
    $sshDiag = Get-PortDiagnosis -Port $SshPort -Kind "ssh"
    $zzzDiag = Get-PortDiagnosis -Port $ZzzPort -Kind "zzz"
    if ($zzzDiag.State -eq "HEALTHY") {
        Write-Host "`n[OK]   127.0.0.1:$ZzzPort 已经健康可用，无需启动 SSH 备用转发。" -ForegroundColor Green
    } elseif ($sshDiag.State -ne "HEALTHY") {
        Write-Host "`n[WARN] 无法启动 SSH 备用 8765 转发：SSH 端口 $SshPort 当前状态为 $($sshDiag.State)。" -ForegroundColor Yellow
    } elseif ($zzzDiag.State -ne "NOT_LISTENING") {
        Write-Host "`n[WARN] 无法启动 SSH 备用 8765 转发：端口 $ZzzPort 已被 $($zzzDiag.Owner.ProcessName) (PID=$($zzzDiag.Owner.Pid)) 占用 ($($zzzDiag.State))。" -ForegroundColor Yellow
    } else {
        Write-Host "`n>>> 正在通过健康的 SSH ($HostAlias) 拉起备用 127.0.0.1:$ZzzPort 隧道..." -ForegroundColor Cyan
        $sshArgs = @(
            "-N",
            "-o", "BatchMode=yes",
            "-o", "ExitOnForwardFailure=yes",
            "-o", "ServerAliveInterval=30",
            "-o", "ServerAliveCountMax=3",
            "-L", "127.0.0.1:${ZzzPort}:127.0.0.1:${ZzzPort}",
            $HostAlias
        )
        $tunnelProc = Start-Process -FilePath "ssh" -ArgumentList $sshArgs -WindowStyle Hidden -PassThru
        Start-Sleep -Seconds 2
        $zzzDiag = Get-PortDiagnosis -Port $ZzzPort -Kind "zzz"
        if ($zzzDiag.State -eq "HEALTHY") {
            Write-Host "[OK]   SSH 备用 8765 隧道已建立 (PID=$($tunnelProc.Id))！现在可直接运行 zzz status。" -ForegroundColor Green
        } else {
            Write-Host "[WARN] SSH 备用隧道未能通过 /api/health 探针：$($zzzDiag.ProbeDetail)" -ForegroundColor Yellow
            if (-not $tunnelProc.HasExited) { Stop-Process -Id $tunnelProc.Id -Force -ErrorAction SilentlyContinue }
        }
    }
}

# 3. 若指定 -WaitReady：轮询直至双端口真实可用
if ($WaitReady) {
    Write-Host "`n>>> 等待 127.0.0.1:$SshPort (SSH) 与 127.0.0.1:$ZzzPort (zzz-train) 通过真实握手（最多 ${WaitSeconds}s）..." -ForegroundColor Cyan
    $deadline = (Get-Date).AddSeconds($WaitSeconds)
    while ((Get-Date) -lt $deadline) {
        $sshDiag = Get-PortDiagnosis -Port $SshPort -Kind "ssh"
        $zzzDiag = Get-PortDiagnosis -Port $ZzzPort -Kind "zzz"
        if ($sshDiag.State -eq "HEALTHY" -and $zzzDiag.State -eq "HEALTHY") {
            Write-Host ""
            Show-Diagnosis -SshDiag $sshDiag -ZzzDiag $zzzDiag
            Write-Host "[OK]   双端口均已恢复真实可用！" -ForegroundColor Green
            exit 0
        }
        Start-Sleep -Seconds 2
    }
    Write-Host "`n[WARN] 等待超时，当前端口状态：" -ForegroundColor Yellow
    Show-Diagnosis -SshDiag $sshDiag -ZzzDiag $zzzDiag
    exit 1
}

# 默认退出码：双端口均真实健康返回 0，否则给出精准下一步指令并返回 1
if ($sshDiag.State -eq "HEALTHY" -and $zzzDiag.State -eq "HEALTHY") {
    Write-Host "`n[OK]   Gullix 双隧道均处于健康状态，无需恢复。" -ForegroundColor Green
    exit 0
}

Write-Host "`n--- 推荐恢复步骤 ---" -ForegroundColor Yellow
if ($sshDiag.State -eq "GHOST_GULLIX" -or $zzzDiag.State -eq "GHOST_GULLIX") {
    Write-Host "  检测到 Gullix 断线后僵尸监听占用端口！请执行：" -ForegroundColor Yellow
    Write-Host "    powershell -ExecutionPolicy Bypass -File C:\Robotic\remote_train\scripts\recover_gullix_bridge.ps1 -RestartGullix -WaitReady" -ForegroundColor White
    Write-Host "  然后打开 Gullix 客户端重连 ZZZ#gullix_zzz 并重新开启 2222 与 8765 映射。" -ForegroundColor White
} elseif ($sshDiag.State -eq "HEALTHY" -and $zzzDiag.State -eq "NOT_LISTENING") {
    Write-Host "  SSH (2222) 已健康，但 8765 未开。可二选一：" -ForegroundColor Yellow
    Write-Host "    方案 A: 在 Gullix「服务」页重新开启 zzz-train -> 127.0.0.1:8765" -ForegroundColor White
    Write-Host "    方案 B: 运行 recover_gullix_bridge.ps1 -SshFallback8765 立即用 SSH 转发 8765" -ForegroundColor White
} elseif ($sshDiag.State -eq "FOREIGN_OCCUPIED" -or $zzzDiag.State -eq "FOREIGN_OCCUPIED") {
    Write-Host "  请先关闭上方列出的第三方占用进程，再在 Gullix 中开启对应端口映射。" -ForegroundColor Yellow
} else {
    Write-Host "  1. 打开 Gullix 客户端 ->「设备」页重连 ZZZ#gullix_zzz" -ForegroundColor White
    Write-Host "  2. 在「服务」页开启 ssh -> 127.0.0.1:$SshPort 与 zzz-train -> 127.0.0.1:$ZzzPort" -ForegroundColor White
    Write-Host "  3. 若开启时仍提示端口被占用，运行本脚本加 -RestartGullix 清理残留核心" -ForegroundColor White
}
exit 1
